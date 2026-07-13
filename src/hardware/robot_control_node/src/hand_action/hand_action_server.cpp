#include "hand_action/hand_action_server.hpp"
#include "hand_action/hand_motion_queue.hpp"
#include "hand_action/hand_motion_types.hpp"
#include "robot_unit.hpp"
#include "nlohmann/json.hpp"
#include <chrono>
#include <algorithm>
#include <cstring>
#include <memory>
#include <optional>
#include <thread>

// static constexpr uint16_t POS_OPEN = 0;
// static constexpr uint16_t POS_CLOSED = 4096;
// static constexpr uint16_t POS_MID = 2048;

namespace {
    using json = nlohmann::json;
    constexpr size_t HAND_CONTROL_DOF = 8;
    constexpr uint16_t ROTATE_WRIST_FALLBACK = 2150;

    struct JointOpenClose {
        uint16_t open;
        uint16_t close;
    };

    struct HandJointLimits {
        JointOpenClose little;
        JointOpenClose ring;
        JointOpenClose middle;
        JointOpenClose point;
        JointOpenClose thumb;
        JointOpenClose circle;
        // JointOpenClose up_wrist;
        // JointOpenClose down_wrist;
        // JointOpenClose rotate_wrist;
        std::array<uint16_t, 6> max_speed; 
    };

    struct WristLimits {
        JointOpenClose up;
        JointOpenClose down;
        JointOpenClose rotate;
        std::array<uint16_t, 3> max_speed;
    };
     
    static constexpr HandJointLimits RIGHT_HAND_LIMITS {
        {3400, 2400},
        {700, 2800},
        {700, 3400},
        {3400, 1100},
        {3400, 1900},
        {700, 1500},
        // {1600, 2400},
        // {1600, 2400},
        // {60, 940},
        {3000, 3000, 3000, 3000, 3000, 3000}
    };

    static constexpr HandJointLimits LEFT_HAND_LIMITS {
        {700, 2000},
        {700, 2800},
        {700, 3400},
        {700, 3000},
        {700, 2200},
        {700, 1500},

        {3000, 3000, 3000, 3000, 3000, 3000}
    };

    static constexpr WristLimits WRIST_LIMITS {
        {1600, 2400},
        {1600, 2400},
        {500, 3800},
        {3000, 3000, 3000}
    };

    //统一clamp
    static inline uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi) {
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    }
    //将open/close转成lo/hi 方便clamp (顺序有意义)
    static inline void to_range(const JointOpenClose& oc, uint16_t& lo, uint16_t& hi) {
        lo = std::min<uint16_t>(oc.open, oc.close);
        hi = std::max<uint16_t>(oc.open, oc.close);
    }

    static inline const HandJointLimits& hand_limits(int hand_side) {
        return (hand_side == unit::LEFT_HAND) ? LEFT_HAND_LIMITS : RIGHT_HAND_LIMITS;
    }

    static inline std::string json_error(std::string code, std::string message) {
        json j;
        j["success"] = false;
        j["code"] = std::move(code);
        j["message"] = std::move(message);
        return j.dump();
    }

    static inline void fill_u16_array_8(const json& j, const char* key, std::array<uint16_t, 9>& out, bool& ok, std::string& err) {
        if (!j.contains(key)) return;
        if (!j.at(key).is_array()) {
            ok = false;
            err = std::string(key) + " must be array";
            return;
        }
        const auto& a = j.at(key);
        if (a.size() != HAND_CONTROL_DOF) {
            ok = false;
            err = std::string(key) + " size must be 8";
            return;
        }
        for (size_t i = 0; i < HAND_CONTROL_DOF; ++i) {
            if (!a[i].is_number_integer()) {
                ok = false;
                err = std::string(key) + "[" + std::to_string(i) + "] must be int";
                return;
            }
            out[i] = static_cast<uint16_t>(a[i].get<int>());
        }
    }

    static inline bool parse_goal_json(
        const std::string& payload,
        HandActionServer::HandAction::Goal& out_goal,
        bool& out_cancel,
        std::optional<int>& out_cancel_hand_side,
        std::string& err) {

        out_cancel = false;
        out_cancel_hand_side.reset();

        json j;
        try {
            j = json::parse(payload);
        } catch (const std::exception& e) {
            err = std::string("invalid JSON: ") + e.what();
            return false;
        }

        if (j.contains("cancel") && j.at("cancel").is_boolean() && j.at("cancel").get<bool>()) {
            out_cancel = true;
            if (j.contains("hand_side") && j.at("hand_side").is_number_integer()) {
                out_cancel_hand_side = j.at("hand_side").get<int>();
            }
            return true;
        }

        if (!j.contains("name") || !j.at("name").is_string()) {
            err = "missing string field: name";
            return false;
        }

        out_goal.hand_side = static_cast<int8_t>(j.value("hand_side", 0));
        out_goal.name = j.at("name").get<std::string>();
        out_goal.speed = static_cast<uint16_t>(j.value("speed", 3500));

        out_goal.wave_axis = j.value("wave_axis", std::string{});
        out_goal.wave_position = static_cast<uint16_t>(j.value("wave_position", 200));
        out_goal.period_sec = static_cast<float>(j.value("period_sec", 0.8));
        out_goal.cycles = static_cast<uint8_t>(j.value("cycles", 2));

        out_goal.duration_sec = static_cast<float>(j.value("duration_sec", 0.7));

        bool ok = true;
        fill_u16_array_8(j, "pose_positions", out_goal.pose_positions, ok, err);
        if (!ok) return false;
        fill_u16_array_8(j, "pose_speeds", out_goal.pose_speeds, ok, err);
        if (!ok) return false;

        if (j.contains("seq_positions")) {
            if (!j.at("seq_positions").is_array()) {
                err = "seq_positions must be array";
                return false;
            }
            out_goal.seq_positions.clear();
            for (const auto& v : j.at("seq_positions")) {
                if (!v.is_number_integer()) {
                    err = "seq_positions must be int array";
                    return false;
                }
                out_goal.seq_positions.push_back(static_cast<uint16_t>(v.get<int>()));
            }
        }
        if (j.contains("seq_speeds")) {
            if (!j.at("seq_speeds").is_array()) {
                err = "seq_speeds must be array";
                return false;
            }
            out_goal.seq_speeds.clear();
            for (const auto& v : j.at("seq_speeds")) {
                if (!v.is_number_integer()) {
                    err = "seq_speeds must be int array";
                    return false;
                }
                out_goal.seq_speeds.push_back(static_cast<uint16_t>(v.get<int>()));
            }
        }
        if (j.contains("seq_durations")) {
            if (!j.at("seq_durations").is_array()) {
                err = "seq_durations must be array";
                return false;
            }
            out_goal.seq_durations.clear();
            for (const auto& v : j.at("seq_durations")) {
                if (!v.is_number()) {
                    err = "seq_durations must be number array";
                    return false;
                }
                out_goal.seq_durations.push_back(static_cast<float>(v.get<double>()));
            }
        }

        return true;
    }
}

HandActionServer::HandActionServer(rclcpp::Node& node, 
                                   std::shared_ptr<unit::RobotHand> hand) 
    : node_(node), hand_(std::move(hand)){
    
}

HandActionServer::~HandActionServer() {
    left_q_.stop();
    right_q_.stop();
}

void HandActionServer::start() {
    //启动两只手的队列(50Hz 输出)
    left_q_.start(
        [this](const hand_motion::HandPose& p) {output_pose(unit::LEFT_HAND, p);}
    );
    right_q_.start(
        [this](const hand_motion::HandPose& p) {output_pose(unit::RIGHT_HAND, p);}
    );

    server_ = rclcpp_action::create_server<HandAction>(
        node_.get_node_base_interface(),
        node_.get_node_clock_interface(),
        node_.get_node_logging_interface(),
        node_.get_node_waitables_interface(),
        "hand_action",
        std::bind(&HandActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&HandActionServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&HandActionServer::handle_accepted, this, std::placeholders::_1)
    );

    setup_cmd_topics();
}

void HandActionServer::setup_joint_state_publishers() {
    left_js_pub_ = node_.create_publisher<sensor_msgs::msg::JointState>("left_hand/joint_states", 10);
    right_js_pub_ = node_.create_publisher<sensor_msgs::msg::JointState>("right_hand/joint_states", 10);

    left_names_ = {"left_little", "left_ring", "left_middle", "left_point", "left_thumb", "left_circle", "left_up_palm", "left_down_palm"};
    right_names_ = {"right_little", "right_ring", "right_middle", "right_point", "right_thumb", "right_circle", "right_up_palm", "right_down_palm"};

    //绑定RobotHand的状态回调（set_hand_state_callback + on_modbus_read）
    hand_->set_hand_state_callback([this](int hand_side, const unit::RobotHand::HandState& st) {
        this->on_hand_state(hand_side, st);
    });
}

rclcpp_action::GoalResponse HandActionServer::handle_goal(
    const rclcpp_action::GoalUUID&,
    std::shared_ptr<const HandAction::Goal> goal) {
    RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] handle_goal: hand=%d, name=%s, speed=%u", 
                goal->hand_side, goal->name.c_str(), goal->speed);
    
    if (goal->hand_side != unit::LEFT_HAND && goal->hand_side != unit::RIGHT_HAND) {
        RCLCPP_WARN(node_.get_logger(), "hand_action: reject invalid hand_side=%d", goal->hand_side);
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->name.empty()) {
        RCLCPP_WARN(node_.get_logger(), "hand_action: reject empty name");
        return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] goal accepted: hand=%d, name=%s", 
                goal->hand_side, goal->name.c_str());
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse HandActionServer::handle_cancel(
    const std::shared_ptr<GoalHandle> goal_handle) {
    const auto& g = *(goal_handle->get_goal());
    queue_for(g.hand_side == 0 ? unit::LEFT_HAND : unit::RIGHT_HAND).cancel_all();
    return rclcpp_action::CancelResponse::ACCEPT;
}

void HandActionServer::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle) {
    //每个goal都是抢占式
    auto goal = goal_handle->get_goal();
    RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] handle_accepted: hand=%d, name=%s", 
                goal->hand_side, goal->name.c_str());

    hand_motion::Motion motion;
    std::string err;
    if (!build_motion_from_goal(*goal, motion, err)) {
        RCLCPP_ERROR(node_.get_logger(), "[HAND_ACTION] build_motion failed: %s", err.c_str());
        auto result = std::make_shared<HandAction::Result>();
        result->success = false;
        result->message = err;
        goal_handle->abort(result);
        return;
    }

    RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] motion built, segments=%zu, preempting queue", motion.segments.size());
    
    //反馈：由队列progress回调推送到action feedback
    auto& q = queue_for(goal->hand_side == 0 ? unit::LEFT_HAND : unit::RIGHT_HAND);

    q.preempt(std::move(motion));
    RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] motion preempted to queue, hand=%d", goal->hand_side);

    std::thread([goal_handle, goal](){
        auto feedback = std::make_shared<HandAction::Feedback>();
        //粗略估计
        // float est_total = 0.f;
        auto m = goal_handle->get_goal();
        (void)m;

        auto timeout = std::chrono::milliseconds(1000);
        {
            // avoid capturing `this` in detached thread
            float sum = 0.f;
            if (goal->name == "wave") {
                sum = goal->period_sec * goal->cycles;
            } else if (goal->name == "pose") {
                sum = goal->duration_sec;
            } else if (goal->name == "sequence") {
                for (auto d : goal->seq_durations) sum += d;
            } else {
                sum = 0.8f;
            }
            sum += 0.5f;
            timeout = std::chrono::milliseconds(int(sum * 1000));
        }
        auto start = std::chrono::steady_clock::now();
        while (rclcpp::ok()) {
            if (goal_handle->is_canceling()) {
                auto result = std::make_shared<HandAction::Result>();
                result->success = false;
                result->message = "canceled";
                goal_handle->canceled(result);
                return;
            }

            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - start);
            float p = std::min(1.0f, float(elapsed.count()) / float(timeout.count()));

            feedback->progress = p;
            feedback->segment_index = 0;
            feedback->segment_total = 0;
            goal_handle->publish_feedback(feedback);

            if (elapsed >= timeout) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        auto result = std::make_shared<HandAction::Result>();
        result->success = true;
        result->message = "ok";
        goal_handle->succeed(result);
    }).detach();
}

hand_motion::HandMotionQueue& HandActionServer::queue_for(int hand_side) {
    return (hand_side == unit::LEFT_HAND) ? left_q_ : right_q_;
}

void HandActionServer::output_pose(int hand_side, const hand_motion::HandPose& pose) {
    std::vector<uint16_t> pos(pose.pos.begin(), pose.pos.end());
    std::vector<uint16_t> spd(pose.spd.begin(), pose.spd.end());
    std::array<uint16_t, unit::HAND_JOINTS_COUNT> cached{};
    pos[unit::RobotHand::ROTATE_WRIST] = hand_->get_cached_positions(hand_side, cached)
        ? cached[unit::RobotHand::ROTATE_WRIST]
        : ROTATE_WRIST_FALLBACK;
    spd[unit::RobotHand::ROTATE_WRIST] = 0;
    {
        hand_motion::HandPose sent = pose;
        std::copy(pos.begin(), pos.end(), sent.pos.begin());
        std::copy(spd.begin(), spd.end(), sent.spd.begin());
        std::lock_guard<std::mutex> lock(last_pose_mutex_);
        last_pose_for(hand_side) = sent;
    }
    
    // 使用 THROTTLE 限制日志频率，避免刷屏
    RCLCPP_INFO_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000, 
                "[HAND_ACTION] output_pose: hand=%d, pos=[%u,%u,%u,%u,%u,%u,%u,%u,%u], spd=[%u,%u,%u,%u,%u,%u,%u,%u,%u]",
                hand_side,
                pose.pos[0], pose.pos[1], pose.pos[2], pose.pos[3], pose.pos[4], 
                pose.pos[5], pose.pos[6], pose.pos[7], pose.pos[8],
                pose.spd[0], pose.spd[1], pose.spd[2], pose.spd[3], pose.spd[4],
                pose.spd[5], pose.spd[6], pose.spd[7], pose.spd[8]);
    
    hand_->set_joint_targets(hand_side, pos, spd);
}

bool HandActionServer::build_motion_from_goal(const HandAction::Goal& goal,
                                              hand_motion::Motion& out_motion,
                                              std::string& err){
    // 如果 speed 为 0 或未设置，使用默认值 3500
    const uint16_t speed = (goal.speed == 0) ? 2500 : goal.speed;
    const int hand_side = (goal.hand_side == 0) ? unit::LEFT_HAND : unit::RIGHT_HAND; 

    if (goal.name == "open") { 
        RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] build_motion: creating 'open' motion for hand=%d, speed=%u", hand_side, speed);
        hand_motion::Motion m;
        m.name = "open";
        hand_motion::Segment s;
        s.goal = make_open_pose(hand_side, speed);
        s.start = make_current_pose(hand_side, s.goal, speed);
        s.duration_sec = 0.6f;
        m.segments.push_back(s);
        out_motion = std::move(m);
        RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] build_motion: 'open' motion created, duration=%.2fs", s.duration_sec);
        return true; 
    }

    if (goal.name == "fist") { 
        hand_motion::Motion m;
        m.name = "fist";
        hand_motion::Segment s;
        s.goal = make_fist_pose(hand_side, speed);
        s.start = make_current_pose(hand_side, s.goal, speed);
        s.duration_sec = 0.7f;
        m.segments.push_back(s);
        out_motion = std::move(m);
        RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] build_motion: 'fist' motion created, duration=%.2fs", s.duration_sec);
        return true; 
    }

    if (goal.name == "ok")   { 
        hand_motion::Motion m;
        m.name = "ok";
        hand_motion::Segment s;
        s.goal = make_ok_pose(hand_side, speed);
        s.start = make_current_pose(hand_side, s.goal, speed);
        s.duration_sec = 0.7f;
        m.segments.push_back(s);
        out_motion = std::move(m);
        RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] build_motion: 'ok' motion created, duration=%.2fs", s.duration_sec);
        return true; 
    }

    if (goal.name == "pose") {
        if (goal.duration_sec <= 0.0) {
            err = "pose duration_sec <= 0";
            return false;
        }
        hand_motion::Motion m;
        m.name = "pose";
        hand_motion::Segment s;
        //
        s.start = make_current_pose(hand_side, make_open_pose(hand_side, speed), speed);
        hand_motion::HandPose tgt{};
        for (size_t i = 0; i < HAND_CONTROL_DOF; i ++) {
            tgt.pos[i] = goal.pose_positions[i];
            tgt.spd[i] = goal.pose_speeds[i];
        }
        s.goal = sanitize_pose(hand_side, tgt, speed);
        s.duration_sec = goal.duration_sec;
        m.segments.push_back(s);
        out_motion = std::move(m);
        RCLCPP_INFO(node_.get_logger(), "[HAND_ACTION] build_motion: 'pose' motion created, duration=%.2fs", s.duration_sec);
        return true;
    }

    if (goal.name == "sequence") {
        const auto& P = goal.seq_positions;
        const auto& S = goal.seq_speeds;
        const auto& D = goal.seq_durations;

        if (D.empty()) { err = "sequence empty durations"; return false; }
        if (P.size() != D.size() * HAND_CONTROL_DOF) { err = "seq_positions size must be N*8"; return false; }
        if (!S.empty() && S.size() != D.size() * HAND_CONTROL_DOF) { err = "seq_speeds size must be N*8"; return false; }

        hand_motion::Motion m;
        m.name = "sequence";

        // 第一段start：默认中位（建议后续用最新状态替代）
        hand_motion::HandPose cur = make_current_pose(hand_side, make_open_pose(hand_side, speed), speed);
        for (size_t k = 0; k < D.size(); ++k) {
            hand_motion::Segment seg;
            seg.start = cur;
            seg.duration_sec = D[k];

            for (size_t i = 0; i < HAND_CONTROL_DOF; ++i) {
                seg.goal.pos[i] = P[k*HAND_CONTROL_DOF + i];
                seg.goal.spd[i] = (S.empty() ? 0 : S[k*HAND_CONTROL_DOF + i]);
            }
            seg.goal = sanitize_pose(hand_side, seg.goal, speed);
            m.segments.push_back(seg);
            cur = seg.goal; // 下一段接续
        }
        out_motion = std::move(m);
        return true;
    }

    if (goal.name == "wave") {
        int axis_idx = 7; //default down_wrist
        JointOpenClose axis_lim = WRIST_LIMITS.down; 
        int axis_speed_idx = 1;

        std::string axis = goal.wave_axis;
        if (axis.empty()) axis = "down";
        if (axis == "up") {
            axis_idx = 6; 
            axis_lim = WRIST_LIMITS.up;
            axis_speed_idx = 0;
        } else if (axis == "down") {
            axis_idx = 7; 
            axis_lim = WRIST_LIMITS.down;
            axis_speed_idx = 1;
        } else {
            err = "invalid wave_axis";
            return false;
        }

        uint16_t lo, hi;
        to_range(axis_lim, lo, hi);
        uint16_t mid = uint16_t((uint32_t(lo) + uint32_t(hi)) / 2);

        auto clamp_axis = [&](int v)->uint16_t {
            return clamp_u16(uint16_t(std::max(0, std::min(4095, v))), lo, hi);
        };
        uint16_t left = clamp_axis(int(mid) - int(goal.wave_position));
        uint16_t right = clamp_axis(int(mid) + int(goal.wave_position));
        uint16_t axis_spd = std::min<uint16_t>(goal.speed, WRIST_LIMITS.max_speed[axis_speed_idx]);

        hand_motion::Motion m;
        m.name = "wave";
        // wave：每个cycle 两段（left -> right），每段 duration = period/2
        const float half = std::max(0.05f, goal.period_sec * 0.5f);

        // start pose：张开
        hand_motion::HandPose cur = make_current_pose(hand_side, make_open_pose(hand_side, speed), speed);
        // 首段先摆向left
        {
            hand_motion::Segment seg;
            seg.start = cur;
            seg.goal  = cur;
            seg.goal.pos[axis_idx] = left;
            seg.goal.spd[axis_idx] = axis_spd;
            seg.goal = sanitize_pose(hand_side, seg.goal, speed);
            seg.duration_sec = half;
            m.segments.push_back(seg);
            cur = seg.goal;
        }

        for (uint8_t i = 0; i < goal.cycles; ++i) {
            // left -> right
            {
                hand_motion::Segment seg;
                seg.start = cur;
                seg.goal  = cur;
                seg.goal.pos[axis_idx] = right;
                seg.goal.spd[axis_idx] = axis_spd;
                seg.goal = sanitize_pose(hand_side, seg.goal, speed);
                seg.duration_sec = half;
                m.segments.push_back(seg);
                cur = seg.goal;
            }

            // end -> mid
            {
                hand_motion::Segment seg;
                seg.start = cur;
                seg.goal  = cur;
                seg.goal.pos[axis_idx] = mid;
                seg.goal.spd[axis_idx] = axis_spd;
                seg.goal = sanitize_pose(hand_side, seg.goal, speed);
                seg.duration_sec = half;
                m.segments.push_back(seg);
                cur = seg.goal;
            }
        }
            
        out_motion = std::move(m);
        return true;
    }

    err = "unknown action name: " + goal.name;
    return false;
}

void HandActionServer::setup_cmd_topics() {
    cmd_feedback_pub_ = node_.create_publisher<std_msgs::msg::String>("hand_action_cmd/feedback", 10);
    cmd_result_pub_ = node_.create_publisher<std_msgs::msg::String>("hand_action_cmd/result", 10);
    cmd_sub_ = node_.create_subscription<std_msgs::msg::String>(
        "hand_action_cmd/goal", 10, std::bind(&HandActionServer::on_cmd, this, std::placeholders::_1));
    cmd_timer_ = node_.create_wall_timer(std::chrono::milliseconds(100), std::bind(&HandActionServer::on_cmd_timer, this));
}

std::chrono::milliseconds HandActionServer::estimate_timeout(const HandAction::Goal& goal) const {
    float sum = 0.f;
    if (goal.name == "wave") {
        sum = goal.period_sec * goal.cycles;
    } else if (goal.name == "pose") {
        sum = goal.duration_sec;
    } else if (goal.name == "sequence") {
        for (auto d : goal.seq_durations) sum += d;
    } else {
        sum = 0.8f;
    }
    sum += 0.5f;
    return std::chrono::milliseconds(int(sum * 1000));
}

void HandActionServer::on_cmd(const std_msgs::msg::String::SharedPtr msg) {
    uint64_t seq = 0;
    {
        std::lock_guard<std::mutex> lk(cmd_mutex_);
        seq = ++cmd_seq_;
    }

    HandAction::Goal goal;
    bool cancel = false;
    std::optional<int> cancel_hand_side;
    std::string err;
    if (!parse_goal_json(msg->data, goal, cancel, cancel_hand_side, err)) {
        std_msgs::msg::String out;
        out.data = json_error("bad_request", err);
        cmd_result_pub_->publish(out);
        return;
    }

    if (cancel) {
        if (cancel_hand_side.has_value()) {
            queue_for((*cancel_hand_side == 0) ? unit::LEFT_HAND : unit::RIGHT_HAND).cancel_all();
        } else {
            left_q_.cancel_all();
            right_q_.cancel_all();
        }
        {
            std::lock_guard<std::mutex> lk(cmd_mutex_);
            cmd_active_ = false;
        }
        std_msgs::msg::String out;
        json j;
        j["success"] = true;
        j["seq"] = seq;
        j["message"] = "canceled";
        out.data = j.dump();
        cmd_result_pub_->publish(out);
        return;
    }

    hand_motion::Motion motion;
    if (!build_motion_from_goal(goal, motion, err)) {
        std_msgs::msg::String out;
        out.data = json_error("invalid_goal", err);
        cmd_result_pub_->publish(out);
        return;
    }

    auto& q = queue_for(goal.hand_side == 0 ? unit::LEFT_HAND : unit::RIGHT_HAND);
    q.preempt(std::move(motion));

    {
        std::lock_guard<std::mutex> lk(cmd_mutex_);
        cmd_active_ = true;
        cmd_start_ = std::chrono::steady_clock::now();
        cmd_timeout_ = estimate_timeout(goal);
        cmd_goal_ = goal;
    }
}

void HandActionServer::on_cmd_timer() {
    uint64_t seq = 0;
    bool active = false;
    std::chrono::steady_clock::time_point start;
    std::chrono::milliseconds timeout{0};
    HandAction::Goal goal;
    {
        std::lock_guard<std::mutex> lk(cmd_mutex_);
        active = cmd_active_;
        if (!active) return;
        seq = cmd_seq_;
        start = cmd_start_;
        timeout = cmd_timeout_;
        goal = cmd_goal_;
    }

    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - start);
    const float p = std::min(1.0f, float(elapsed.count()) / float(std::max<int64_t>(1, timeout.count())));

    std_msgs::msg::String fb_msg;
    json fb;
    fb["seq"] = seq;
    fb["hand_side"] = goal.hand_side;
    fb["name"] = goal.name;
    fb["progress"] = p;
    fb_msg.data = fb.dump();
    cmd_feedback_pub_->publish(fb_msg);

    if (elapsed < timeout) return;

    {
        std::lock_guard<std::mutex> lk(cmd_mutex_);
        if (!cmd_active_ || cmd_seq_ != seq) return;
        cmd_active_ = false;
    }

    std_msgs::msg::String out;
    json j;
    j["success"] = true;
    j["seq"] = seq;
    j["message"] = "ok";
    out.data = j.dump();
    cmd_result_pub_->publish(out);
}

hand_motion::HandPose HandActionServer::sanitize_pose(int hand_side, 
                                                      const hand_motion::HandPose& in, 
                                                      uint16_t default_speed) const {
    hand_motion::HandPose out = in;
    const auto& lim = hand_limits(hand_side);

    auto clamp_joint = [&](int idx, const JointOpenClose& oc) {
        uint16_t lo, hi;
        to_range(oc, lo, hi);
        out.pos[idx] = clamp_u16(out.pos[idx], lo, hi);
    };

    clamp_joint(unit::RobotHand::LITTLE_FINGER, lim.little);
    clamp_joint(unit::RobotHand::RING_FINGER, lim.ring);
    clamp_joint(unit::RobotHand::MIDDLE_FINGER, lim.middle);
    clamp_joint(unit::RobotHand::INDEX_FINGER, lim.point);
    clamp_joint(unit::RobotHand::THUMB, lim.thumb);
    clamp_joint(unit::RobotHand::PALM, lim.circle);
    clamp_joint(unit::RobotHand::UP_WRIST, WRIST_LIMITS.up);
    clamp_joint(unit::RobotHand::DOWN_WRIST, WRIST_LIMITS.down);

    auto fix_speed = [&](int idx) {
        uint16_t s = out.spd[idx];
        if (s == 0) s = default_speed;
        if ( idx > 5) {
            if (s > WRIST_LIMITS.max_speed[idx - 6]) s = WRIST_LIMITS.max_speed[idx - 6];
        } else
        {
            if (s > lim.max_speed[idx]) s = lim.max_speed[idx];
        }
        out.spd[idx] = s;
    };
    fix_speed(unit::RobotHand::LITTLE_FINGER);
    fix_speed(unit::RobotHand::RING_FINGER);
    fix_speed(unit::RobotHand::MIDDLE_FINGER);
    fix_speed(unit::RobotHand::INDEX_FINGER);
    fix_speed(unit::RobotHand::THUMB);
    fix_speed(unit::RobotHand::PALM);
    fix_speed(unit::RobotHand::UP_WRIST);
    fix_speed(unit::RobotHand::DOWN_WRIST);

    return out;
}

hand_motion::HandPose HandActionServer::make_current_pose(
    int hand_side, const hand_motion::HandPose& fallback, uint16_t speed) const {
    {
        std::lock_guard<std::mutex> lock(last_pose_mutex_);
        const auto& last = last_pose_for(hand_side);
        if (last.has_value()) {
            hand_motion::HandPose p = *last;
            p.spd.fill(speed);
            return sanitize_pose(hand_side, p, speed);
        }
    }
    std::array<uint16_t, unit::HAND_JOINTS_COUNT> cached{};
    if (!hand_->get_cached_positions(hand_side, cached)) return fallback;

    hand_motion::HandPose p = fallback;
    p.pos = cached;
    p.spd.fill(speed);
    return sanitize_pose(hand_side, p, speed);
}

std::optional<hand_motion::HandPose>& HandActionServer::last_pose_for(int hand_side) {
    return (hand_side == unit::LEFT_HAND) ? left_last_pose_ : right_last_pose_;
}

const std::optional<hand_motion::HandPose>& HandActionServer::last_pose_for(int hand_side) const {
    return (hand_side == unit::LEFT_HAND) ? left_last_pose_ : right_last_pose_;
}

hand_motion::HandPose HandActionServer::make_open_pose(int hand_side, uint16_t speed) const {
    const auto& lim = hand_limits(hand_side);
    hand_motion::HandPose p{};
    p.pos = {lim.little.open, lim.ring.open, lim.middle.open, lim.point.open, lim.thumb.open, 
            lim.circle.open, 
            (WRIST_LIMITS.up.open + WRIST_LIMITS.up.close) / 2,  
            (WRIST_LIMITS.down.open + WRIST_LIMITS.down.close) / 2, 
            (WRIST_LIMITS.rotate.open + WRIST_LIMITS.rotate.close) / 2};
    p.spd = {speed, speed, speed, speed, speed, speed, speed, speed, speed};
    return sanitize_pose(hand_side, p, speed);
}

hand_motion::HandPose HandActionServer::make_fist_pose(int hand_side, uint16_t speed) const {
    const auto& lim = hand_limits(hand_side);
    hand_motion::HandPose p{};
    p.pos = {lim.little.close, lim.ring.close, lim.middle.close, lim.point.close, lim.thumb.close, 
            lim.circle.close, 
            (WRIST_LIMITS.up.open + WRIST_LIMITS.up.close) / 2,  
            (WRIST_LIMITS.down.open + WRIST_LIMITS.down.close) / 2, 
            (WRIST_LIMITS.rotate.open + WRIST_LIMITS.rotate.close) / 2};
    p.spd = {speed, speed, speed, speed, speed, speed, speed, speed, speed};
    return sanitize_pose(hand_side, p, speed);
}

hand_motion::HandPose HandActionServer::make_ok_pose(int hand_side, uint16_t speed) const {
    const auto& lim = hand_limits(hand_side);
    hand_motion::HandPose p{};
    p.pos = {lim.little.open, lim.ring.open, lim.middle.open, lim.point.close, lim.thumb.close, 
            lim.circle.close, 
            (WRIST_LIMITS.up.open + WRIST_LIMITS.up.close) / 2,  
            (WRIST_LIMITS.down.open + WRIST_LIMITS.down.close) / 2, 
            (WRIST_LIMITS.rotate.open + WRIST_LIMITS.rotate.close) / 2};
    p.spd = {speed, speed, speed, speed, speed, speed, speed, speed, speed};
    return sanitize_pose(hand_side, p, speed);
}

void HandActionServer::on_hand_state(int hand_side, const unit::RobotHand::HandState& st) {
  if (!left_js_pub_ || !right_js_pub_) return;

  sensor_msgs::msg::JointState msg;
  msg.header.stamp = node_.now();

  msg.position.resize(unit::RobotHand::ROTATE_WRIST);
  msg.velocity.resize(unit::RobotHand::ROTATE_WRIST);
  msg.effort.resize(unit::RobotHand::ROTATE_WRIST);

  for (size_t i = 0; i < unit::RobotHand::ROTATE_WRIST; ++i) {
    msg.position[i] = double(st.joints[i].positions);
    msg.velocity[i] = double(st.joints[i].speeds);
    // effort 这里映射load；你也可以改成current
    msg.effort[i]   = double(st.joints[i].loads);
  }

  if (hand_side == unit::LEFT_HAND) {
    msg.name = left_names_;
    left_js_pub_->publish(msg);
  } else {
    msg.name = right_names_;
    right_js_pub_->publish(msg);
  }
}

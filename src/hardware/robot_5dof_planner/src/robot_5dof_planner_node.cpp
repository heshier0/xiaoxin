#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <mutex>
#include <thread>

#include <cmath> // 确保有 M_PI

static const std::string LEFT_ARM_GROUP = "left_arm_group";
static const std::string RIGHT_ARM_GROUP = "right_arm_group";

class TopicPlannerNode : public rclcpp::Node
{
public:
    TopicPlannerNode() : Node("robot_5dof_planner_node")
    {
        // 1. 创建回调组
        // 使用 Reentrant 回调组，允许在 MultiThreadedExecutor 中并发处理回调
        callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        auto sub_opt = rclcpp::SubscriptionOptions();
        sub_opt.callback_group = callback_group_;

        // 2. 创建左臂目标位姿订阅者
        left_arm_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            "/robot_5dof/left_arm/target_pose",
            10,
            std::bind(&TopicPlannerNode::left_arm_callback, this, std::placeholders::_1),
            sub_opt);

        // 3. 创建右臂目标位姿订阅者
        right_arm_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            "/robot_5dof/right_arm/target_pose",
            10,
            std::bind(&TopicPlannerNode::right_arm_callback, this, std::placeholders::_1),
            sub_opt);

        // 4. 创建目标关节值发布者（用于通知 robot_controller 使用目标值代替反馈）
        target_joints_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "/robot_controller/planner_target_joints",
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        RCLCPP_INFO(this->get_logger(), "Planner started. Listening for target poses...");
        RCLCPP_INFO(this->get_logger(), "Left arm topic:  /robot_5dof/left_arm/target_pose");
        RCLCPP_INFO(this->get_logger(), "Right arm topic: /robot_5dof/right_arm/target_pose");
    }

private:
    // 延迟初始化，在第一次使用时创建
    std::unique_ptr<moveit::planning_interface::MoveGroupInterface> left_move_group_;
    std::unique_ptr<moveit::planning_interface::MoveGroupInterface> right_move_group_;
    bool left_move_group_initialized_ = false;
    bool right_move_group_initialized_ = false;

    // 目标关节值发布者
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr target_joints_pub_;


    void init_left_move_group()
    {
        if (left_move_group_initialized_) return;
        try {
            RCLCPP_INFO(this->get_logger(), "Initializing left MoveGroupInterface...");
            left_move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
                shared_from_this(), LEFT_ARM_GROUP);
            left_move_group_initialized_ = true;
            RCLCPP_INFO(this->get_logger(), "Left MoveGroupInterface created successfully");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create left MoveGroupInterface: %s", e.what());
            throw;
        }
    }

    void init_right_move_group()
    {
        if (right_move_group_initialized_) return;
        try {
            RCLCPP_INFO(this->get_logger(), "Initializing right MoveGroupInterface...");
            right_move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
                shared_from_this(), RIGHT_ARM_GROUP);
            right_move_group_initialized_ = true;
            RCLCPP_INFO(this->get_logger(), "Right MoveGroupInterface created successfully");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create right MoveGroupInterface: %s", e.what());
            throw;
        }
    }
    void left_arm_callback(const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "=> Received Left arm target pose.");
        init_left_move_group();
        execute_move(LEFT_ARM_GROUP, *msg);
    }

    // 右臂回调函数
    void right_arm_callback(const geometry_msgs::msg::Pose::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "=> Received Right arm target pose.");
        init_right_move_group();
        execute_move(RIGHT_ARM_GROUP, *msg);
    }

    // 发布目标关节值给 robot_controller（用于替代单片机反馈）
    // 只发布第5个关节（l5/r5 手腕旋转），其他关节使用单片机反馈
    void publish_target_joints(const std::string& group_name, const std::vector<double>& joint_values)
    {
        if (joint_values.size() < 5) {
            RCLCPP_WARN(this->get_logger(), "joint_values size %zu < 5, skipping publish", joint_values.size());
            return;
        }
        
        auto msg = std::make_shared<sensor_msgs::msg::JointState>();
        msg->header.stamp = this->get_clock()->now();
        
        // 只发布第5个关节（手腕旋转）
        if (group_name == LEFT_ARM_GROUP) {
            msg->name = {"l5_joint"};
        } else {
            msg->name = {"r5_joint"};
        }
        msg->position = {joint_values[4]};  // 第5个关节（索引4）
        
        // 发布到 robot_controller
        target_joints_pub_->publish(*msg);
        RCLCPP_INFO(this->get_logger(), "Published target joint %s: %.4f rad", 
                    msg->name[0].c_str(), joint_values[4]);
    }

    void execute_move(const std::string group_name, const geometry_msgs::msg::Pose &target_pose)
    {
        std::lock_guard<std::mutex> lock(move_mutex_);
        RCLCPP_INFO(this->get_logger(), ">>> Start Request [%s] <<<", group_name.c_str());
        RCLCPP_INFO(this->get_logger(), "Target: [x=%.2f, y=%.2f, z=%.2f]",
            target_pose.position.x, target_pose.position.y, target_pose.position.z);
        
        auto& move_group = (group_name == LEFT_ARM_GROUP) ? left_move_group_ : right_move_group_;


        // Getting Basic Information
        RCLCPP_INFO(this->get_logger(), "Planning frame: %s", move_group->getPlanningFrame().c_str());
        RCLCPP_INFO(this->get_logger(), "End effector link: %s", move_group->getEndEffectorLink().c_str());
        RCLCPP_INFO(this->get_logger(), "Available Planning Groups:");
        std::copy(move_group->getJointModelGroupNames().begin(), move_group->getJointModelGroupNames().end(),
                    std::ostream_iterator<std::string>(std::cout, ", "));



        // ================= 阶段 1: 逆向运动学 (IK) 求解 =================
        bool ik_success = move_group->setApproximateJointValueTarget(target_pose);
        if (!ik_success) {
            RCLCPP_ERROR(this->get_logger(), "Failed to compute IK for [%s]", group_name.c_str());
            RCLCPP_ERROR(this->get_logger(), "-------------------------------");
            return;
        }
        // 2. 正向运动学误差校验
        const moveit::core::RobotState& target_state = move_group->getJointValueTarget();
        std::vector<double> target_joint_values;
        target_state.copyJointGroupPositions(
            move_group->getCurrentState()->getJointModelGroup(move_group->getName()), 
            target_joint_values
        );
        
        // 打印 IK 计算出的目标关节值
        RCLCPP_INFO(this->get_logger(), "[%s] IK target joint positions:", group_name.c_str());
        for (size_t i = 0; i < target_joint_values.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "  joint[%zu] = %.4f rad (%.2f deg)", 
                        i, target_joint_values[i], target_joint_values[i] * 180.0 / M_PI);
        }
        
        // 发布目标关节值给 robot_controller（用于替代单片机反馈）
        publish_target_joints(group_name, target_joint_values);

        // 获取当前机器人的运动学状态模型
        moveit::core::RobotStatePtr kinematic_state = move_group->getCurrentState();
        
        // 打印当前关节状态
        std::vector<double> current_joint_values;
        kinematic_state->copyJointGroupPositions(
            move_group->getCurrentState()->getJointModelGroup(group_name),
            current_joint_values
        );
        RCLCPP_INFO(this->get_logger(), "[%s] Current joint positions:", group_name.c_str());
        for (size_t i = 0; i < current_joint_values.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "  joint[%zu] = %.4f rad (%.2f deg)", 
                        i, current_joint_values[i], current_joint_values[i] * 180.0 / M_PI);
        }
        
        // 将刚才算出的关节值强行塞入模型中
        kinematic_state->setJointGroupPositions(group_name, target_joint_values);

        /* Check whether any joint is outside its joint limits */
        RCLCPP_INFO_STREAM(this->get_logger(), "Current state is " << (kinematic_state->satisfiesBounds() ? "valid" : "not valid"));

        /* Enforce the joint limits for this state and check again*/
        //kinematic_state->enforceBounds();
        //RCLCPP_INFO_STREAM(this->get_logger(), "Current state is " << (kinematic_state->satisfiesBounds() ? "valid" : "not valid"));

        kinematic_state->update(); // 刷新整车各个 Link 的空间位置

        // 获取末端执行器(End-effector)的名称
        std::string eef_link = move_group->getEndEffectorLink();
        if (eef_link.empty()) {
            RCLCPP_ERROR(this->get_logger(), "End effector link not found for [%s]! Check your SDRF.", group_name.c_str());
            RCLCPP_ERROR(this->get_logger(), "-------------------------------");
            return;
        }

        // 获取末端执行器在这个假设的关节状态下的实际 3D 坐标
        const Eigen::Isometry3d& actual_target_transform = kinematic_state->getGlobalLinkTransform(eef_link);

        /* Print end-effector pose. Remember that this is in the model frame */
        RCLCPP_INFO_STREAM(this->get_logger(), "Translation: \n" << actual_target_transform.translation() << "\n");
        RCLCPP_INFO_STREAM(this->get_logger(), "Rotation: \n" << actual_target_transform.rotation() << "\n");

        // 计算欧式距离误差
        double dx = actual_target_transform.translation().x() - target_pose.position.x;
        double dy = actual_target_transform.translation().y() - target_pose.position.y;
        double dz = actual_target_transform.translation().z() - target_pose.position.z;
        double distance_error = std::sqrt(dx*dx + dy*dy + dz*dz);

        // 打印目标位置和实际位置对比
        RCLCPP_INFO(this->get_logger(), "[%s] Target Pose:   [%.4f, %.4f, %.4f]", 
                    group_name.c_str(), 
                    target_pose.position.x, target_pose.position.y, target_pose.position.z);
        RCLCPP_INFO(this->get_logger(), "[%s] Actual Pose:   [%.4f, %.4f, %.4f]", 
                    group_name.c_str(), 
                    actual_target_transform.translation().x(), 
                    actual_target_transform.translation().y(), 
                    actual_target_transform.translation().z());
        RCLCPP_INFO(this->get_logger(), "[%s] Position Diff: [%.4f, %.4f, %.4f] m", 
                    group_name.c_str(), dx, dy, dz);

        // 【严格拦截】：如果近似解的位置你要求的位置相差超过 2 厘米，拒绝规划！
        if (distance_error > 0.02) {
            RCLCPP_ERROR(this->get_logger(), "[%s] ABORT: Target OUT OF REACH!", group_name.c_str());
            RCLCPP_ERROR(this->get_logger(), "IK solution for [%s] is too far from target pose! Distance error: %.3f m", group_name.c_str(), distance_error);
            RCLCPP_ERROR(this->get_logger(), "-------------------------------");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "IK solution for [%s] is valid. Distance error: %.3f m", group_name.c_str(), distance_error);
        RCLCPP_INFO(this->get_logger(), "Procceeding to motion planning...");
        // 3. 碰撞检测与路径规划
        move_group->setPlanningTime(10.0); // 开始是5
        move_group->setGoalTolerance(0.01); 
        move_group->setGoalOrientationTolerance(0.15); 

        // 在调用 MoveIt 规划前设置
        move_group->setMaxVelocityScalingFactor(0.5);   // 速度降到50%
        move_group->setMaxAccelerationScalingFactor(0.5); // 加速度降到50%
        RCLCPP_INFO(this->get_logger(), "Max velocity and accel set to 0.5");

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool paln_success = (move_group->plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
        if (!paln_success) {
            RCLCPP_ERROR(this->get_logger(), "Motion planning failed for [%s]!", group_name.c_str());
            RCLCPP_ERROR(this->get_logger(), "-------------------------------");
            return;
        }

        // 在 plan() 成功后，execute() 之前添加
        RCLCPP_INFO(this->get_logger(), "Trajectory has %zu points", 
            plan.trajectory_.joint_trajectory.points.size());

        for (size_t i = 0; i < plan.trajectory_.joint_trajectory.points.size(); ++i) {
            const auto& point = plan.trajectory_.joint_trajectory.points[i];
            RCLCPP_INFO(this->get_logger(), "Point %zu: time=%.3f", 
                i, point.time_from_start.sec + point.time_from_start.nanosec * 1e-9);
        }

        // 4. 执行规划
        move_group->execute(plan);
        RCLCPP_INFO(this->get_logger(), ">>> Request [%s] Completed <<<", group_name.c_str());
        RCLCPP_INFO(this->get_logger(), "-------------------------------");
    }
private:
    rclcpp::CallbackGroup::SharedPtr callback_group_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr left_arm_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr right_arm_sub_;
    std::mutex move_mutex_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<TopicPlannerNode>();
        rclcpp::executors::MultiThreadedExecutor executor;
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "Node crashed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
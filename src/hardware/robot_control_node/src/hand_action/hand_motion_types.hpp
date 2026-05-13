#pragma once

#include <array>
#include <string>
#include <vector>

namespace hand_motion {
constexpr int DOF = 9;

struct HandPose {
    std::array<uint16_t, DOF> pos{};
    std::array<uint16_t, DOF> spd{};
};

struct Segment {
    HandPose start;
    HandPose goal;
    float duration_sec{0.5f};

    enum class Interp { Quintic /*, BezierCubic*/ };
    Interp interp{Interp::Quintic};
};

struct Motion {
    std::string name;
    std::vector<Segment> segments;
};

}  // namespace hand_motion

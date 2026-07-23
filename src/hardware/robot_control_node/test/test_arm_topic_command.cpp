#include "arm_action/arm_topic_command.hpp"

#include <cassert>
#include <string>

int main() {
    ArmTopicCommand command;
    std::string error;

    assert(parse_arm_topic_command(
        R"({"mode":"pose","arm_side":0,"angles":[-44,89,-89,-89]})",
        command, error));
    assert(command.mode == ArmCommandMode::POSE);
    assert(command.angles[0] == -44 && command.angles[3] == -89);

    assert(parse_arm_topic_command(
        R"({"mode":"pose","arm_side":1,"angles":[-134,-89,89,89,0]})",
        command, error));
    assert(command.arm_side == 1);
    assert(command.has_rotate_wrist);
    assert(command.rotate_wrist == 2150);

    assert(parse_arm_topic_command(
        R"({"mode":"pose","arm_side":0,"angles":[0,0,0,0],"rotate_wrist":90})",
        command, error));
    assert(command.has_rotate_wrist);
    assert(command.rotate_wrist == 3800);

    assert(parse_arm_topic_command(
        R"({"mode":"pose","arm_side":0,"angles":[0,0,0,0],"rotate_wrist":-90})",
        command, error));
    assert(command.rotate_wrist == 500);

    assert(parse_arm_topic_command(
        R"({"mode":"wave","arm_side":0,"lift_angle":10,"extend_angle":20,"roll_angle":-10,"elbow_angle":-20,"rotate_wrist":90,"cycles":2,"period_sec":0.8})",
        command, error));
    assert(command.rotate_wrist == 3800);

    assert(parse_arm_topic_command(
        R"({"mode":"wave","arm_side":0,"lift_angle":10,"extend_angle":20,"roll_angle":-10,"elbow_angle":-20,"cycles":2,"period_sec":0.8})",
        command, error));
    assert(command.mode == ArmCommandMode::WAVE);
    assert(command.cycles == 2 && command.period_sec == 0.8f);

    assert(parse_arm_topic_command(
        R"({"mode":"cancel","arm_side":1})", command, error));
    assert(command.mode == ArmCommandMode::CANCEL);

    assert(!parse_arm_topic_command("not json", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"pose","arm_side":2,"angles":[0,0,0,0]})", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"dance","arm_side":0})", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"pose","arm_side":0,"angles":[135,0,0,0]})", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"pose","arm_side":1,"angles":[0,1,0,0]})", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"pose","arm_side":0,"angles":[0,0,0]})", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"pose","arm_side":0,"angles":[0,0,0,0,91]})", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"pose","arm_side":0,"angles":[0,0,0,0,-91]})", command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"wave","arm_side":0,"lift_angle":0,"extend_angle":0,"roll_angle":0,"elbow_angle":0,"cycles":0,"period_sec":1})",
        command, error));
    assert(!parse_arm_topic_command(
        R"({"mode":"wave","arm_side":0,"lift_angle":0,"extend_angle":0,"roll_angle":0,"elbow_angle":0,"cycles":1,"period_sec":0})",
        command, error));
}

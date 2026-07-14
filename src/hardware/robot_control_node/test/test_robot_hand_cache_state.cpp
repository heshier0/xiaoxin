#include "robot_unit/robot_hand.hpp"

#include <cassert>

int main() {
    unit::RobotHand::HandState state;
    assert(!state.has_cached_positions());

    state.positions_valid = true;
    state.update_flags[0] = 0x03;
    state.reset();

    assert(state.has_cached_positions());
}

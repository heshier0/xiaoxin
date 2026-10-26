#include "mcu_upgrade.hpp"

#include <cassert>

int main() {
    const auto targets = mcu_upgrade::targets_for_file("Y25_cp.bin");
    assert(targets.size() == 1);
    assert(targets[0].device_type == 25);
    assert(targets[0].port == 2);
    assert((targets[0].device_ids == std::vector<uint16_t>{4, 5}));
    assert(mcu_upgrade::targets_for_file("unknown.bin").empty());

    const auto frame = mcu_upgrade::build_upgrade_frame(
        {25, 2, {3, 4, 5}}, 0xfaea, 26472, "192.168.0.201", 8000, "Y25_cp.bin");
    assert(frame.size() == 111);
    assert(frame[0] == 0xfe && frame[1] == 0x00 && frame[2] == 0x01);
    assert(frame[3] == 0x01 && frame[4] == 0x10);
    assert(frame[5] == 0x03 && frame[6] == 0x00);
    assert(frame[7] == 0x00 && frame[8] == 0x30 && frame[9] == 0x60);
    assert(frame[108] == 0x95 && frame[109] == 0xdc && frame[110] == 0x32);

    mcu_upgrade::Progress progress{};
    assert(mcu_upgrade::parse_progress({1, 0x021a, 25, -1302, 0, 26472, 2}, progress));
    assert(progress.command == 1 && progress.stage == 2 && progress.percent == 26);
    assert(progress.device_type == 25);
    assert(!mcu_upgrade::parse_progress({1, 0x0265, 25}, progress));
}

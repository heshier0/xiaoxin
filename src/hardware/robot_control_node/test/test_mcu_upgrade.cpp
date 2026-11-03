#include "mcu_upgrade.hpp"

#include <cassert>

int main() {
    const auto targets = mcu_upgrade::targets_for_file("Y25_CP.BIN");
    assert(targets.size() == 1);
    assert(targets[0].device_type == 25);
    assert(targets[0].port == 2);
    assert((targets[0].device_ids == std::vector<uint16_t>{3, 4, 5}));
    assert((mcu_upgrade::targets_for_file("Y17_l_cp.bin")[0].device_ids ==
            std::vector<uint16_t>{101, 102}));
    assert(mcu_upgrade::targets_for_file("Y17_l_cp.bin")[0].port == 1);
    assert(mcu_upgrade::targets_for_file("Y17_r_v2.bin")[0].port == 3);
    assert((mcu_upgrade::targets_for_file("Y15_release.bin")[0].device_ids ==
            std::vector<uint16_t>{1, 2}));
    assert(mcu_upgrade::targets_for_file("Y19_cp.bin")[0].port == 0);
    assert(mcu_upgrade::targets_for_file("unknown.bin").empty());
    assert(mcu_upgrade::targets_for_file("Y17_cp.bin").empty());
    assert(mcu_upgrade::targets_for_file("Y17_left_cp.bin").empty());
    assert(mcu_upgrade::targets_for_file("Y23_cp.bin").empty());
    assert(mcu_upgrade::targets_for_file("Y17_l_.bin").empty());

    const auto frame = mcu_upgrade::build_upgrade_frame(
        {25, 2, {3, 4, 5}}, 0xfaea, 26472, "192.168.0.201", 8000, "Y25_cp.bin");
    assert(frame.size() == 111);
    assert(frame[0] == 0xfe && frame[1] == 0x00 && frame[2] == 0x01);
    assert(frame[3] == 0x01 && frame[4] == 0x10);
    assert(frame[5] == 0x03 && frame[6] == 0x00);
    assert(frame[7] == 0x00 && frame[8] == 0x30 && frame[9] == 0x60);
    assert(frame[108] == 0x95 && frame[109] == 0xdc && frame[110] == 0x32);

    const std::vector<uint8_t> progress_frame = {
        0xfd, 0x03, 0x00, 0x01, 0x03, 0x0c, 0x01, 0x01, 0x02, 0x64, 0x00,
        0x0f, 0x79, 0xd1, 0x00, 0x01, 0x1c, 0x80, 0x01, 0x5c, 0xcb};
    mcu_upgrade::Progress progress{};
    assert(mcu_upgrade::parse_progress_frame(progress_frame, progress));
    assert(progress.status == 1 && progress.device_address == 1);
    assert(progress.stage == 2 && progress.percent == 100 && progress.device_type == 15);
    assert(progress.checksum == 0x79d1 && progress.file_size == 0x00011c80);
    auto corrupt_progress = progress_frame;
    corrupt_progress[9] = 99;
    assert(!mcu_upgrade::parse_progress_frame(corrupt_progress, progress));

    const std::vector<uint8_t> ack_frame = {
        0xfe, 0x03, 0x00, 0x01, 0x10, 0x03, 0x00, 0x00, 0x30, 0xc0, 0x59, 0x5e};
    assert(mcu_upgrade::is_upgrade_ack_frame(ack_frame));
    auto corrupt_ack = ack_frame;
    corrupt_ack.back() ^= 1;
    assert(!mcu_upgrade::is_upgrade_ack_frame(corrupt_ack));

    assert(!mcu_upgrade::http_download_complete(97));
    assert(mcu_upgrade::http_download_complete(98));
    assert(mcu_upgrade::http_download_complete(100));
}

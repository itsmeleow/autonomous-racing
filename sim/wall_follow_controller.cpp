#include "wall_follow.h"
#include "lidar_sectors.h"
#include "crc_check.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {
constexpr uint32_t ArmingMs = 3000;
constexpr uint32_t ScanTimeoutMs = 150;
constexpr uint32_t ActuatorPeriodMs = 20;
constexpr int NeutralUs = 1500;
constexpr float EscDeadband = 0.05f;
constexpr float InitialCruiseThrottle = 0.15f;

WallFollower follower;
LiDAR decoder;
LidarSectors sectors;
ControlCommand command{};
float cruiseThrottle = InitialCruiseThrottle;
uint32_t latestScanMs = 0;
uint32_t firstScanMs = 0;
bool haveScan = false;
bool stopped = false;
const char *stopReason = nullptr;

void writeWord(uint8_t *out, uint16_t value) {
    out[0] = static_cast<uint8_t>(value);
    out[1] = static_cast<uint8_t>(value >> 8);
}

}

extern "C" {
unsigned actuator_period_ms() { return ActuatorPeriodMs; }

void reset_controller() {
    follower.reset();
    decoder.reset();
    sectors.reset();
    command = {};
    cruiseThrottle = InitialCruiseThrottle;
    haveScan = false;
    stopped = false;
    stopReason = nullptr;
}

void submit_lidar_bytes(const uint8_t *bytes, size_t count, uint32_t now) {
    if (stopped) return;
    bool decoded = false;
    LiDARFrame frame;
    for (size_t index = 0; index < count; ++index) {
        decoder.ingestByte(bytes[index]);
        if (decoder.readFrame(frame)) {
            sectors.add(frame);
            decoded = true;
        }
    }
    if (!decoded) return;
    if (!haveScan) firstScanMs = now;
    const float elapsedSeconds = haveScan ? (now - latestScanMs) / 1000.0f : 0.0f;
    latestScanMs = now;
    haveScan = true;
    sectors.finalize();
#if defined(WALL_FOLLOW_HAS_FULLSCAN) || defined(WALL_FOLLOW_HAS_WALLSCAN)
    command = follower.update(sectors.scan, elapsedSeconds);
#else
    command = follower.update(sectors.leftM, sectors.frontM, sectors.rightM, elapsedSeconds);
#endif
    sectors.reset();
}

void submit_scan(const float *ranges, uint32_t now, uint32_t period) {
    constexpr unsigned bins = 360;
    static_assert(bins % POINT_PER_PACK == 0);
    std::array<uint8_t, bins / POINT_PER_PACK * PACKET_LENGTH> bytes{};
    for (unsigned start = 0; start < bins; start += POINT_PER_PACK) {
        uint8_t *packet = bytes.data() + start / POINT_PER_PACK * PACKET_LENGTH;
        packet[0] = HEADER;
        packet[1] = VER_LEN;
        const unsigned end = start + POINT_PER_PACK - 1;
        writeWord(packet + 2, static_cast<uint16_t>(360000 / std::max(period, 1u)));
        writeWord(packet + 4, start * 100);
        for (unsigned index = 0; index < POINT_PER_PACK; ++index) {
            const float range = ranges[start + index];
            if (!std::isfinite(range) || range < 0.05f || range > 12.0f) continue;
            writeWord(packet + 6 + index * 3, static_cast<uint16_t>(std::lround(range * 1000)));
            packet[8 + index * 3] = 100;
        }
        writeWord(packet + 42, end * 100);
        writeWord(packet + 44, (now - period + (end + 1) * period / bins) % 30000);
        packet[46] = calCRC8(packet, PACKET_LENGTH - 1);
    }
    submit_lidar_bytes(bytes.data(), bytes.size(), now);
}

const char *actuate(uint32_t now, bool stop, double *steering, bool *drive, int *throttle) {
    *steering = 0;
    *drive = false;
    *throttle = NeutralUs;
    if (!stopped) {
        if (stop) stopReason = "operator stop";
        else if (haveScan && now - latestScanMs > ScanTimeoutMs) stopReason = "stale scan";
        else if (!std::isfinite(command.steer_cmd) || std::abs(command.steer_cmd) > 1 ||
                 !std::isfinite(command.throttle_cmd) || command.throttle_cmd < 0 ||
                 command.throttle_cmd > 1) stopReason = "invalid command";
        stopped = stopReason != nullptr;
    }
    if (stopped) return stopReason;
    if (!haveScan) return "waiting for scans";
    if (now - firstScanMs < ArmingMs) return "arming";
    if (command.throttle_cmd == 0) return "controller requests neutral";

    cruiseThrottle = std::max(cruiseThrottle, std::clamp(command.throttle_cmd, 0.0f, 0.20f));
    *steering = command.steer_cmd;
    *drive = true;
    *throttle = NeutralUs + static_cast<int>(std::lround(std::clamp(command.throttle_cmd, 0.0f, 0.20f) * 500.0f));
    return "driving";
}

double speed_scale() {
    if (stopped || !haveScan || command.throttle_cmd <= 0.0f) return 0.0;
    const float span = std::max(cruiseThrottle - EscDeadband, 0.01f);
    return std::clamp((command.throttle_cmd - EscDeadband) / span, 0.3f, 1.0f);
}
}

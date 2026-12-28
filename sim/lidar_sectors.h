#pragma once

#include <lidar.h>
#include <wall_follow.h>
#include <algorithm>
#include <cmath>

#ifdef WALL_FOLLOW_HAS_FULLSCAN

struct LidarSectors {
    FullScan scan{};

    LidarSectors() { reset(); }

    void reset() {
        scan.front_m = F1TENTH_MAX_RANGE_M;
        scan.right_m = F1TENTH_MAX_RANGE_M;
        scan.left_m = F1TENTH_MAX_RANGE_M;
        for (float &b : scan.bins) b = F1TENTH_MAX_RANGE_M;
    }

    void finalize() {}

    void add(const LiDARFrame &frame) {
        const unsigned span = (frame.end_angle - frame.start_angle + 36000) % 36000;
        const float step = span / 11.0f;
        for (int index = 0; index < POINT_PER_PACK; ++index) {
            const auto &point = frame.point[index];
            if (point.distance < 50 || point.intensity < 15) continue;
            const float distance = std::max(0.05f, std::min(point.distance / 1000.0f, F1TENTH_MAX_RANGE_M));
            float angle = (frame.start_angle + index * step) * 0.01f;
            if (angle >= 360.0f) angle -= 360.0f;

            if (angle >= 345.0f || angle <= 15.0f) scan.front_m = std::min(scan.front_m, distance);
            else if (angle >= 20.0f && angle <= 90.0f) scan.right_m = std::min(scan.right_m, distance);
            else if (angle >= 270.0f && angle <= 340.0f) scan.left_m = std::min(scan.left_m, distance);

            const float rel_deg = (angle > 180.0f) ? (angle - 360.0f) : angle;
            if (rel_deg >= -F1TENTH_FOV_HALF_DEG && rel_deg <= F1TENTH_FOV_HALF_DEG) {
                const int bin = std::clamp(
                    static_cast<int>(std::lround((rel_deg + F1TENTH_FOV_HALF_DEG) / F1TENTH_BIN_DEG)),
                    0, F1TENTH_SCAN_BINS - 1);
                scan.bins[bin] = std::min(scan.bins[bin], distance);
            }
        }
    }
};

#elif defined(WALL_FOLLOW_HAS_WALLSCAN)

struct LidarSectors {
    WallScan scan{};
    float r90Sum = 0.0f, r50Sum = 0.0f, l90Sum = 0.0f, l50Sum = 0.0f;
    int r90Cnt = 0, r50Cnt = 0, l90Cnt = 0, l50Cnt = 0;

    LidarSectors() { reset(); }

    void reset() {
        scan.front_m = FTG_MAX_RANGE_M;
        scan.right_90_m = FTG_MAX_RANGE_M;
        scan.right_50_m = FTG_MAX_RANGE_M;
        scan.left_90_m = FTG_MAX_RANGE_M;
        scan.left_50_m = FTG_MAX_RANGE_M;
        scan.right_min_m = FTG_MAX_RANGE_M;
        scan.left_min_m = FTG_MAX_RANGE_M;
        for (float &b : scan.front_bins) b = FTG_MAX_RANGE_M;
        r90Sum = r50Sum = l90Sum = l50Sum = 0.0f;
        r90Cnt = r50Cnt = l90Cnt = l50Cnt = 0;
    }

    void finalize() {
        scan.right_90_m = (r90Cnt > 0) ? (r90Sum / r90Cnt) : FTG_MAX_RANGE_M;
        scan.right_50_m = (r50Cnt > 0) ? (r50Sum / r50Cnt) : FTG_MAX_RANGE_M;
        scan.left_90_m  = (l90Cnt > 0) ? (l90Sum / l90Cnt) : FTG_MAX_RANGE_M;
        scan.left_50_m  = (l50Cnt > 0) ? (l50Sum / l50Cnt) : FTG_MAX_RANGE_M;
    }

    void add(const LiDARFrame &frame) {
        const unsigned span = (frame.end_angle - frame.start_angle + 36000) % 36000;
        const float step = span / 11.0f;
        for (int index = 0; index < POINT_PER_PACK; ++index) {
            const auto &point = frame.point[index];
            if (point.distance < 50 || point.intensity < 15) continue;
            const float distance = std::max(0.05f, std::min(point.distance / 1000.0f, FTG_MAX_RANGE_M));
            float angle = (frame.start_angle + index * step) * 0.01f;
            if (angle >= 360.0f) angle -= 360.0f;

            if (angle >= 345.0f || angle <= 15.0f) scan.front_m = std::min(scan.front_m, distance);
            if (angle >= 15.0f && angle <= 95.0f) scan.right_min_m = std::min(scan.right_min_m, distance);
            if (angle >= 265.0f && angle <= 345.0f) scan.left_min_m = std::min(scan.left_min_m, distance);
            if (angle >= 87.0f && angle <= 93.0f) { r90Sum += distance; ++r90Cnt; }
            if (angle >= 47.0f && angle <= 53.0f) { r50Sum += distance; ++r50Cnt; }
            if (angle >= 267.0f && angle <= 273.0f) { l90Sum += distance; ++l90Cnt; }
            if (angle >= 307.0f && angle <= 313.0f) { l50Sum += distance; ++l50Cnt; }

            const float rel_deg = (angle > 180.0f) ? (angle - 360.0f) : angle;
            if (rel_deg >= -FTG_FOV_HALF_DEG && rel_deg <= FTG_FOV_HALF_DEG) {
                const int bin = std::clamp(
                    static_cast<int>(std::lround((rel_deg + FTG_FOV_HALF_DEG) / FTG_BIN_DEG)),
                    0, FTG_NUM_BINS - 1);
                scan.front_bins[bin] = std::min(scan.front_bins[bin], distance);
            }
        }
    }
};

#else

struct LidarSectors {
    float leftM = 4.0f;
    float frontM = 4.0f;
    float rightM = 4.0f;

    void reset() {
        leftM = 4.0f;
        frontM = 4.0f;
        rightM = 4.0f;
    }

    void finalize() {}

    void add(const LiDARFrame &frame) {
        const unsigned span = (frame.end_angle - frame.start_angle + 36000) % 36000;
        const float step = span / 11.0f;
        for (int index = 0; index < POINT_PER_PACK; ++index) {
            const auto &point = frame.point[index];
            if (point.distance < 50 || point.intensity < 15) continue;
            const float distance = std::max(0.05f, std::min(point.distance / 1000.0f, 4.0f));
            float angle = (frame.start_angle + index * step) * 0.01f;
            if (angle >= 360.0f) angle -= 360.0f;

            if (angle >= 345.0f || angle <= 15.0f) frontM = std::min(frontM, distance);
            else if (angle >= 30.0f && angle <= 60.0f) rightM = std::min(rightM, distance);
            else if (angle >= 300.0f && angle <= 330.0f) leftM = std::min(leftM, distance);
        }
    }
};

#endif

#include <algorithm>
#include <cmath>
#include "wall_follow.h"

namespace {
    // pid (these were tuned on the actual car through extensive trials)
    constexpr float KP = 0.25f;
    constexpr float KD = 0.20f;

    constexpr float STOP_DIST_M      = 0.30f; // stop if wall is this close
    constexpr float TURN_DIST_M      = 1.10f; // start sharp cornering below this
    constexpr float BASE_THROTTLE    = 0.17f;
    constexpr float CORNER_THROTTLE  = 0.14f; // slow speed during sharp turns
}

void WallFollower::reset() {
    prev_error_ = 0.0f;
}


/* calculates steering & throttle commands based on newest data from sensor
 * Attempts to center the car
 * -- more space on left = error (+) -> steer left
 * -- more space on right = error (-) -> steer right
 * Handle turns on corners
 * -- if front distance is below threshold, that means theres a wall
 * -- turn towards the side that is more open and slow throttle
 * Emergency stopping
 * -- if front distance is below stop distance, full stop
 */
ControlCommand WallFollower::update(float left_m, float front_m, float right_m, float diff_time) {
    // emergency stop
    if (front_m < STOP_DIST_M) {
        prev_error_ = 0.0f;
        return {0.0f, 0.0f};
    }

    // sharp corner override (wall ahead)
    if (front_m < TURN_DIST_M) {
        float turn_dir = (left_m >= right_m) ? 1.0f : -1.0f;
        prev_error_ = 0.0f;
        return {turn_dir, CORNER_THROTTLE};
    }

    // centerline PD control
    float error = left_m - right_m;
    if (std::abs(error) < 0.12f) error = 0.0f;
    float derivative = (diff_time > 0.0f) ? (error - prev_error_) / diff_time : 0.0f;
    prev_error_ = error;

    float steer = std::clamp(KP * error + KD * derivative, -0.5f, 0.5f);

    // slow down when steering hard
    float throttle = BASE_THROTTLE * (1.0f - 0.4f * std::abs(steer));
    throttle = std::clamp(throttle, CORNER_THROTTLE, BASE_THROTTLE);

    return {steer, throttle};
}

#include "wall_follow.h"

void WallFollower::reset() {
    prev_error_ = 0.0f;
}

ControlCommand WallFollower::update(float, float, float, float) {
    // temp.
    return {0.0f, 0.0f};
}

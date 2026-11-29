#pragma once

struct ControlCommand {
    float steer_cmd;
    float throttle_cmd;
};

class WallFollower {
public:
    void reset();
    ControlCommand update(float left_m, float front_m, float right_m, float diff_time);

private:
    float prev_error_ = 0.0f;
};

#include <algorithm>
#include <ESP32Servo.h>

#include "pins.h"
#include "control.h"
#include "status.h"

Servo steerServo;
Servo escMotor;


// convert steering and throttle commands to microsecond pulse for PWM
static int steeringToMicros(float cmd) {
    cmd = std::clamp(cmd, -1.0f, 1.0f);
    return static_cast<int>(1500.0f + cmd * 500.0f);
}
static int throttleToMicros(float cmd) {
    // hard capping throttle to 20%, this car is so fast wth
    cmd = std::clamp(cmd, 0.0f, 0.20f);
    return static_cast<int>(1500.0f + cmd * 500.0f);
}

// Control task will handle calling wall follow algorithm and control over motors
void ControlTask(void *) {
    WallFollower follower;
    SensorData sensorData;
    StatusData statusData;
    ControlCommand cmd = {0.0f, 0.0f};
    static TickType_t lastSensorTime = 0;

    // setup the servo and esc
    steerServo.setPeriodHertz(50);
    escMotor.setPeriodHertz(50);
    steerServo.attach(STEER_PIN, 1000, 2000);
    escMotor.attach(ESC_PIN, 1000, 2000);

    // at neutral, allow esc to arm (waiting for 2s)
    steerServo.writeMicroseconds(1500);
    escMotor.writeMicroseconds(1500);
    vTaskDelay(pdMS_TO_TICKS(2000));

    TickType_t previousTick = xTaskGetTickCount();
    
    while (true) {
        bool receivedData = (xQueuePeek(sensorQueue, &sensorData, 0) == pdTRUE);
        
        // prevent stale sensor data, stop motor control since it could be dangerous
        TickType_t now = xTaskGetTickCount();
        bool isFreshData = receivedData && ((now - sensorData.timestamp) < pdMS_TO_TICKS(300));

        bool failsafe_en = !isFreshData;
        if (isFreshData) {
            if (sensorData.timestamp != lastSensorTime) {
                cmd = follower.update(sensorData.left_m, sensorData.front_m, sensorData.right_m, 0.10f);
                lastSensorTime = sensorData.timestamp;
            }
        } else {
            cmd = {0.0f, 0.0f};
            follower.reset();
        }
        
        // write PWM to servo & esc
        steerServo.writeMicroseconds(steeringToMicros(cmd.steer_cmd));
        escMotor.writeMicroseconds(throttleToMicros(cmd.throttle_cmd));

        // publish to the status task
        statusData = {sensorData, cmd, failsafe_en};
        xQueueOverwrite(statusQueue, &statusData);

        // our RC car servo has a refresh rate of 50 Hz so we wait for 20 ms
        // rather than wasting CPU cycles
        vTaskDelayUntil(&previousTick, pdMS_TO_TICKS(20));
    }
}

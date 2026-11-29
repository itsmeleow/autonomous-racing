#pragma once

#include "sensor_task.h"
#include "wall_follow.h"

struct StatusData {
    SensorData sensor;
    ControlCommand cmd;
    bool failsafe_en;
};

// will be instantiated in main.cpp
extern QueueHandle_t statusQueue;

void StatusTask(void *pvParameters);

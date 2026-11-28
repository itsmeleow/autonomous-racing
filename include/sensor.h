#pragma once
#include "freertos/FreeRTOS.h"

struct SensorData {
    float front_m;
    float right_m;
    float left_m; 
    TickType_t timestamp;
};

void SensorTask(void *pvParameters);

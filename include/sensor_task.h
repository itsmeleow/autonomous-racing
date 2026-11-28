#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

struct SensorData {
    float front_m;
    float right_m;
    float left_m; 
    TickType_t timestamp;
};

// will be instantiated in main.cpp
extern QueueHandle_t sensorQueue;

void SensorTask(void *pvParameters);

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include "freertos/task.h"
#include <freertos/queue.h>
#include "status.h"


void StatusTask(void *pvParameters) {
    StatusData status;
    while (true) {
        if (xQueuePeek(statusQueue, &status, 0) == pdTRUE) {
            Serial.printf("L: %.2fm | F: %.2fm | R: %.2fm | Steer: %.2f | Throttle: %.2f",
                          status.sensor.left_m,
                          status.sensor.front_m,
                          status.sensor.right_m,
                          status.cmd.steer_cmd,
                          status.cmd.throttle_cmd);
            Serial.println();
        } else {
            Serial.println("Waiting for status data...");
        }
        vTaskDelay(pdMS_TO_TICKS(200)); // 5 Hz print rate
    }
}

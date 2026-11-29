#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include "freertos/task.h"
#include <freertos/queue.h>

#include "pins.h"
#include "lidar.h"
#include "control.h"
#include "sensor_task.h"
#include "status.h"

LiDAR lidar;
QueueHandle_t sensorQueue = nullptr;
QueueHandle_t statusQueue = nullptr;


void setup() {
  Serial1.begin(230400, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);

  // initialize lidar
  lidar.begin(Serial1);

  // create queues
  sensorQueue = xQueueCreate(1, sizeof(SensorData));
  statusQueue = xQueueCreate(1, sizeof(StatusData));

  // create tasks
  xTaskCreate(ControlTask, "Control", 4096, nullptr, 3, nullptr);
  xTaskCreate(SensorTask,  "Sensor",  4096, nullptr, 2, nullptr);
  xTaskCreate(StatusTask,  "Status",  4096, nullptr, 1, nullptr);

  vTaskDelete(nullptr);
}

void loop() {

}

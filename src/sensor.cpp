/* we will check sensor readings at front, right and left for minimum distance (meters)
 * Angle range in degrees that we will check:
 * FRONT: (345, 15)
 * RIGHT: (30, 60)
 * LEFT: (300, 330)
 */

#include <Arduino.h>
#include <algorithm>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "lidar.h"

#define MINIMUM_INTENSITY 12

constexpr float SIDE_MAX_M  = 3.0f;
constexpr float FRONT_MAX_M = 4.0f;

/* we will check sensor readings at front, right and left for minimum distance (meters)
 * Angle range in degrees that we will check:
 * FRONT: (345, 15)
 * RIGHT: (30, 60)
 * LEFT: (300, 330)
 */

 #include <Arduino.h>
#include <algorithm>
#include <freertos/FreeRTOS.h>
#include "freertos/task.h"
#include <freertos/queue.h>
#include "lidar.h"
#include "sensor_task.h"

#define MINIMUM_INTENSITY 12

constexpr float SIDE_MAX_M  = 3.0f;
constexpr float FRONT_MAX_M = 4.0f;

// will be instantiated in main.cpp
extern LiDAR lidar;


// Checks if our angle is between startAngle and endAngle
static bool checkAngleInRange(float angle, float startAngle, float endAngle) {
    // for angles like (15 to 45) degrees
    if (startAngle <= endAngle) {
        return angle >= startAngle && angle <= endAngle;
    }
    // for angles like (345 to 15) degrees
    return angle >= startAngle || angle <= endAngle;
}


// Sensor task to check minimum distance at front, left and right (meters)
void SensorTask(void *pvParameters) {
    float frontMinDist = FRONT_MAX_M, leftMinDist = SIDE_MAX_M, rightMinDist = SIDE_MAX_M;
    TickType_t prevDataTime = xTaskGetTickCount();

    while (true) {
        lidar.update();
        while(lidar.available()) {
            LiDARFrame frame;
            if (lidar.readFrame(frame)) {

                /* every lidar frame contains 12 points of data
                 * - we need to figure out the difference in angle between the frames
                 *   in order to know the step between each we increment since
                 *   the LD19 only provides us with start and end angles
                 * - then, we check every point of data
                 */
                uint16_t diff = (frame.end_angle - frame.start_angle + 36000) % 36000;
                float step = diff / 11.0f;

                for (int i = 0; i < POINT_PER_PACK; i++) {
                    // retrieve distance at point from lidar in mm
                    uint16_t dist_mm = frame.point[i].distance;
                    if (dist_mm < 50 || frame.point[i].intensity < MINIMUM_INTENSITY) continue;
                    
                    // convert distance to meters (m) capped to FRONT_MAX_M and calculate current angle
                    float dist_m = std::max(0.05f, std::min(dist_mm / 1000.0f, FRONT_MAX_M));
                    float angle = (frame.start_angle + i * step) * 0.01f;
                    if (angle >= 360.0f) {
                        angle -= 360.0f;
                    }
                    
                    // check front, right, left
                    if (checkAngleInRange(angle, 345.0f, 15.0f)) frontMinDist = std::min(frontMinDist, dist_m);
                    else if (checkAngleInRange(angle, 30.0f, 60.0f)) rightMinDist = std::min(rightMinDist, dist_m);
                    else if (checkAngleInRange(angle, 300.0f, 330.0f)) leftMinDist = std::min(leftMinDist, dist_m);
                }  
            }

            // send lidar sensor data every full rotation
            // our ld19 has a default 10 Hz rotation = 100 ms
            TickType_t now = xTaskGetTickCount();
            if ((now - prevDataTime) >= pdMS_TO_TICKS(100)) {
                SensorData out = {frontMinDist, rightMinDist, leftMinDist, now};
                xQueueOverwrite(sensorQueue, &out);

                // reset variables for next rotation
                frontMinDist = leftMinDist = rightMinDist = 4.0f;
                prevDataTime = now;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }
}

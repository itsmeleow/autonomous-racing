#pragma once

// defines pins used throughout project

// Raw ESP32-S3 GPIO pins
constexpr int STEER_PIN = 8;   // Board label: D5
constexpr int ESC_PIN   = 9;   // Board label: D6

// LiDAR UART pins
constexpr int LIDAR_RX_PIN = 44;
constexpr int LIDAR_TX_PIN = -1; // not used, the ld19 only sends data

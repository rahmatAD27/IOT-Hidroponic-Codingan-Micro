#pragma once
#include <Arduino.h>

// ===== Board pin mapping: EDIT to match your ESP32 board and wiring =====
constexpr uint8_t PH_PIN = 34;       // ADC1 pin recommended on classic ESP32
constexpr uint8_t EC_PIN = 35;       // ADC1 pin recommended on classic ESP32
constexpr uint8_t TEMP_PIN = 4;
constexpr uint8_t WATER_LOW_PIN = 32;
constexpr uint8_t WATER_HIGH_PIN = 33;

constexpr uint8_t LCD_SDA = 21;
constexpr uint8_t LCD_SCL = 22;
constexpr uint8_t LCD_ADDRESS = 0x27;

constexpr uint8_t BTN_UP = 13;
constexpr uint8_t BTN_DOWN = 12;
constexpr uint8_t BTN_RIGHT = 14;
constexpr uint8_t BTN_MIDDLE = 27;
constexpr uint8_t BTN_BACK = 26;

// Fill the actual eight relay GPIOs. These are placeholders and may conflict with your board.
constexpr uint8_t RELAY_PIN[8] = {16, 17, 18, 19, 23, 25, (load?)};

// ===== Calibration and behavior =====
constexpr float PH_VOLTAGE_AT_7 = 2.50f; // Replace with measured/calibrated value
constexpr float PH_VOLTAGE_AT_4 = 3.00f; // Replace with measured/calibrated value
constexpr float EC_CALIBRATION_FACTOR = 1.0f;

// Compile-time safety flags below. Keep actuators disabled until verified.
constexpr unsigned long SENSOR_INTERVAL = 2000;
constexpr unsigned long MQTT_INTERVAL = 5000;
constexpr unsigned long RELAY_MAX_ON_TIME = 10000UL;

#define WATER_ACTIVE_LOW true
#define RELAY_ACTIVE_LOW true
#define ACTUATORS_ENABLED false

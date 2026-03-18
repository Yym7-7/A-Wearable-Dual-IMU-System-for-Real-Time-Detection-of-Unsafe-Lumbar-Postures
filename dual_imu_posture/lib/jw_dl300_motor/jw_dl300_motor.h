#pragma once

#include <Arduino.h>

// JW-DL300 UART driver (ASCII command mode)
// All command APIs return true on success and false on timeout/protocol error.

bool motor_init(HardwareSerial &uart = Serial1, uint32_t baud = 115200, bool debug_log = true);

bool motor_send_command(const char *cmd);
size_t motor_read_response(char *out, size_t out_len, uint32_t timeout_ms = 150);

bool motor_set_freq(uint16_t freq_hz);  // 20..300
bool motor_set_amp(uint8_t amp);        // 1..127 (applies to AMP1 and AMP2)
bool motor_set_cycle(uint16_t cyc);     // 1..225

bool motor_go();
bool motor_sleep();
bool motor_wake_up();

bool motor_query_version(char *out, size_t out_len, uint32_t timeout_ms = 300);


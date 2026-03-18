#include "jw_dl300_motor.h"

#include <stdio.h>
#include <string.h>

static HardwareSerial *g_motor_uart = nullptr;
static bool g_motor_debug_log = true;

static bool response_has_ok(const char *s) {
  return (s != nullptr) && (strstr(s, "OK") != nullptr);
}

static bool response_has_error(const char *s) {
  return (s != nullptr) && (strstr(s, "ERROR") != nullptr);
}

static void log_cmd(const char *cmd) {
  if (g_motor_debug_log) {
    Serial.print("[MOTOR TX] ");
    Serial.println(cmd ? cmd : "");
  }
}

static void log_rsp(const char *rsp) {
  if (g_motor_debug_log) {
    Serial.print("[MOTOR RX] ");
    Serial.println((rsp && rsp[0]) ? rsp : "(empty/timeout)");
  }
}

bool motor_init(HardwareSerial &uart, uint32_t baud, bool debug_log) {
  g_motor_uart = &uart;
  g_motor_debug_log = debug_log;
  g_motor_uart->begin(baud);
  delay(20);
  return true;
}

bool motor_send_command(const char *cmd) {
  if (!g_motor_uart || !cmd || !cmd[0]) {
    return false;
  }
  log_cmd(cmd);
  g_motor_uart->print(cmd);
  // Some JW-DL300 firmware variants expect a trailing space before CRLF, e.g. "GO \r\n".
  const size_t n = strlen(cmd);
  if (n == 0 || cmd[n - 1] != ' ') {
    g_motor_uart->print(' ');
  }
  g_motor_uart->print("\r\n");
  return true;
}

size_t motor_read_response(char *out, size_t out_len, uint32_t timeout_ms) {
  if (!g_motor_uart || !out || out_len == 0) {
    return 0;
  }

  out[0] = '\0';
  size_t idx = 0;
  const unsigned long t_start = millis();
  bool got_any = false;

  while ((millis() - t_start) < timeout_ms) {
    while (g_motor_uart->available() > 0) {
      const char c = (char)g_motor_uart->read();
      got_any = true;
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        out[idx] = '\0';
        log_rsp(out);
        return idx;
      }
      if (idx + 1 < out_len) {
        out[idx++] = c;
      }
    }
    delay(1);
  }

  out[idx] = '\0';
  if (!got_any) {
    log_rsp("");
  } else {
    log_rsp(out);
  }
  return idx;
}

static bool send_and_expect_ok(const char *cmd, uint32_t timeout_ms = 200) {
  if (!motor_send_command(cmd)) {
    return false;
  }
  char rsp[96];
  motor_read_response(rsp, sizeof(rsp), timeout_ms);
  if (response_has_error(rsp)) {
    return false;
  }
  return response_has_ok(rsp);
}

bool motor_set_freq(uint16_t freq_hz) {
  if (freq_hz < 20 || freq_hz > 300) {
    Serial.println("[MOTOR] invalid freq, expected 20..300");
    return false;
  }
  char cmd[24];
  snprintf(cmd, sizeof(cmd), "SET_FREQ %u", (unsigned)freq_hz);
  return send_and_expect_ok(cmd);
}

bool motor_set_amp(uint8_t amp) {
  if (amp < 1 || amp > 127) {
    Serial.println("[MOTOR] invalid amp, expected 1..127");
    return false;
  }
  // Apply same amplitude to both channels.
  char cmd1[24];
  char cmd2[24];
  snprintf(cmd1, sizeof(cmd1), "SET_AMP1 %u", (unsigned)amp);
  snprintf(cmd2, sizeof(cmd2), "SET_AMP2 %u", (unsigned)amp);
  return send_and_expect_ok(cmd1) && send_and_expect_ok(cmd2);
}

bool motor_set_cycle(uint16_t cyc) {
  if (cyc < 1 || cyc > 225) {
    Serial.println("[MOTOR] invalid cyc, expected 1..225");
    return false;
  }
  char cmd[24];
  snprintf(cmd, sizeof(cmd), "SET_CYC %u", (unsigned)cyc);
  return send_and_expect_ok(cmd);
}

bool motor_go() {
  return send_and_expect_ok("GO");
}

bool motor_sleep() {
  return send_and_expect_ok("SLEEP");
}

bool motor_wake_up() {
  return send_and_expect_ok("WAKE_UP");
}

bool motor_query_version(char *out, size_t out_len, uint32_t timeout_ms) {
  if (!out || out_len == 0) {
    return false;
  }
  out[0] = '\0';
  if (!motor_send_command("VERSION")) {
    return false;
  }
  const size_t n = motor_read_response(out, out_len, timeout_ms);
  return n > 0 && !response_has_error(out);
}

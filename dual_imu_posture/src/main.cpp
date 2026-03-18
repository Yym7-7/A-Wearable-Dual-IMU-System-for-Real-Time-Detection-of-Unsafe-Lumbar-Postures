#include <Arduino.h>
#include <Wire.h>
#include <ArduinoBLE.h>

#include "imu_port_arduino.h"
#include "ahrs_mahony.h"

static constexpr uint8_t ADDR_A = 0x69;
static constexpr uint8_t ADDR_B = 0x68;

static constexpr float DEG2RAD = 0.0174532925199f;

#define PRINT_INTERVAL_MS   50
#define CSV_INTERVAL_MS     100
#define BIAS_SAMPLES        2000
#define STARTUP_SETTLE_MS   2000
#define ZERO_CAPTURE_MS     2000
#define FLEX_LPF_ALPHA_BASE         0.20f   // [ADDED] normal smoothing
#define FLEX_LPF_ALPHA_TURN         0.05f   // [ADDED] stronger smoothing when turning
#define TURN_COMMON_DPS_THRESH      25.0f   // [ADDED] common-mode rotation threshold
#define TURN_REL_DPS_THRESH         18.0f   // [ADDED] relative rotation must stay small
#define ACC_TRUST_TOL_G             0.15f   // [ADDED] trust accel when |a|-1g <= tol

static ImuPortDevice imuA, imuB;
static Mahony6D stA, stB;

typedef struct { float bx, by, bz; } GyroBiasDps;
static GyroBiasDps biasA{0,0,0}, biasB{0,0,0};

static unsigned long lastMicros = 0;
static unsigned long lastCsvPrintMs = 0;

// [ADDED] Per-IMU runtime state used for motion gating (AHRS core unchanged)
typedef struct {
  float gx_dps, gy_dps, gz_dps;     // bias-removed gyro
  float ax_hold, ay_hold, az_hold;  // last trusted accel (g)
  bool acc_hold_valid;
} ImuRuntimeState;
static ImuRuntimeState rtA{0,0,0, 0,0,1, false};
static ImuRuntimeState rtB{0,0,0, 0,0,1, false};

// BLE UUIDs (custom)
static BLEService imuService("19B10010-E8F2-537E-4F6C-D104768A1214");
static BLECharacteristic pitchCharacteristic(
  "19B10011-E8F2-537E-4F6C-D104768A1214",
  BLERead | BLENotify,
  20
);
// [ADDED] BLE control channel: write 'z' to recapture zero reference
static BLECharacteristic ctrlCharacteristic(
  "19B10012-E8F2-537E-4F6C-D104768A1214",
  BLEWrite | BLEWriteWithoutResponse,
  20
);

static void waitSerialTimeout(unsigned long timeoutMs = 1500) {
  unsigned long t0 = millis();
  while (!Serial && (millis() - t0 < timeoutMs)) {
    delay(10);
  }
}

static bool calibrate_bias(ImuPortDevice *imu, GyroBiasDps *bias, int samples)
{
  double sx=0, sy=0, sz=0;
  int ok=0;
  for (int i=0;i<samples;i++){
    float a[3], g[3], t;
    if (imu_port_get_scaled(imu, a, g, &t) == 0) {
      sx += g[0]; sy += g[1]; sz += g[2];
      ok++;
    }
    delay(3);
  }
  if (ok < samples * 0.8f) return false;
  bias->bx = (float)(sx/ok);
  bias->by = (float)(sy/ok);
  bias->bz = (float)(sz/ok);
  return true;
}

// ---------------- Quaternion helpers ----------------
struct Quaternion { float w,x,y,z; };

// [ADDED] Required quaternion ops for zero-reference capture
static inline Quaternion quat_conj(const Quaternion &q) {
  return {q.w, -q.x, -q.y, -q.z};
}

static inline Quaternion quat_mul(const Quaternion &a, const Quaternion &b) {
  return {
    a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
    a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
    a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
    a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
  };
}

static inline void quat_normalize(Quaternion &q) {
  float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
  if (n < 1e-9f) return;
  q.w/=n; q.x/=n; q.y/=n; q.z/=n;
}

static inline Quaternion st_to_quat(const Mahony6D &s) {
  return {s.q0, s.q1, s.q2, s.q3};
}

static inline Quaternion quat_relative(const Quaternion &q_ref, const Quaternion &q_current) {
  Quaternion qr = quat_mul(quat_conj(q_ref), q_current);
  quat_normalize(qr);
  return qr;
}

// [ADDED] Gravity direction estimate in body frame from quaternion.
// Formula is consistent with Mahony update (vx, vy, vz).
static inline void quat_gravity_body(const Quaternion &q, float &gx, float &gy, float &gz) {
  gx = 2.0f * (q.x*q.z - q.w*q.y);
  gy = 2.0f * (q.w*q.x + q.y*q.z);
  gz = q.w*q.w - q.x*q.x - q.y*q.y + q.z*q.z;
}

// quaternion -> yaw/pitch/roll (deg)
static inline void quat_to_ypr_deg(const Quaternion &q, float &yaw, float &pitch, float &roll) {
  const float RAD2DEG = 57.2957795131f;
  float q0=q.w, q1=q.x, q2=q.y, q3=q.z;
  yaw   = -atan2f(2.0f*(q1*q2 + q0*q3), -2.0f*(q2*q2 + q3*q3) + 1.0f) * RAD2DEG;
  pitch = -asinf(-2.0f*(q1*q3 - q0*q2)) * RAD2DEG;
  roll  =  atan2f(2.0f*(q2*q3 + q0*q1), -2.0f*(q1*q1 + q2*q2) + 1.0f) * RAD2DEG;
}

// [ADDED] Optional wrap to [-180, 180]
static inline float wrap_deg_180(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

// [ADDED]
static inline float norm3(float x, float y, float z) {
  return sqrtf(x*x + y*y + z*z);
}

// ---------------- Zero reference state ----------------
// [ADDED] Required state variables
static bool ref_set = false;
static Quaternion q_ref{1,0,0,0};
static bool flex_lpf_init = false;   // [ADDED]
static float flex_lpf_deg = 0.0f;    // [ADDED]

// [ADDED] Trigger controls: auto (Option A) + serial 'z' (Option B)
static bool ref_capture_requested = false;
static unsigned long auto_capture_at_ms = 0;

// JW-DL300 UART motor control
static constexpr unsigned long MOTOR_CMD_DELAY_MS = 400;
static constexpr unsigned long MOTOR_GO_DELAY_MS = 800;
static constexpr unsigned long MOTOR_LIGHT_DURATION_MS = 2000;
static constexpr unsigned long MOTOR_STRONG_DURATION_MS = 3000;
static constexpr float MOTOR_LIGHT_THRESH_DEG = 30.0f;
static constexpr float MOTOR_STRONG_THRESH_DEG = 40.0f;
static constexpr int MOTOR_LIGHT_AMP = 50;
static constexpr int MOTOR_LIGHT_CYC = 15;
static constexpr int MOTOR_STRONG_AMP = 100;
static constexpr int MOTOR_STRONG_CYC = 25;

static unsigned long motorCooldownUntilMs = 0;

void setAmp(int amp)
{
  Serial1.println("SET_AMP1");
  delay(MOTOR_CMD_DELAY_MS);
  Serial1.println(amp);
  delay(MOTOR_CMD_DELAY_MS);
}

void setCyc(int cyc)
{
  Serial1.println("SET_CYC");
  delay(MOTOR_CMD_DELAY_MS);
  Serial1.println(cyc);
  delay(MOTOR_CMD_DELAY_MS);
}

void motorGo()
{
  Serial1.println("GO");
  delay(MOTOR_GO_DELAY_MS);
}

static void update_one(ImuPortDevice &imu, Mahony6D &st, const GyroBiasDps &bias, ImuRuntimeState &rt, float dt)
{
  float a_mg[3], g_dps[3], t;
  if (imu_port_get_scaled(&imu, a_mg, g_dps, &t) != 0) return;

  // bias remove
  g_dps[0] -= bias.bx; g_dps[1] -= bias.by; g_dps[2] -= bias.bz;
  rt.gx_dps = g_dps[0];
  rt.gy_dps = g_dps[1];
  rt.gz_dps = g_dps[2];

  // mg->g, dps->rad/s
  float ax = a_mg[0] / 1000.0f;
  float ay = a_mg[1] / 1000.0f;
  float az = a_mg[2] / 1000.0f;
  float acc_norm = norm3(ax, ay, az);

  // [ADDED] Trust accel only near 1g; otherwise hold last trusted gravity-like sample.
  if (fabsf(acc_norm - 1.0f) <= ACC_TRUST_TOL_G) {
    rt.ax_hold = ax; rt.ay_hold = ay; rt.az_hold = az;
    rt.acc_hold_valid = true;
  } else if (rt.acc_hold_valid) {
    ax = rt.ax_hold; ay = rt.ay_hold; az = rt.az_hold;
  }

  float gx = g_dps[0] * DEG2RAD;
  float gy = g_dps[1] * DEG2RAD;
  float gz = g_dps[2] * DEG2RAD;

  mahony_update(&st, gx, gy, gz, ax, ay, az, dt);
}

void setup()
{
  Serial.begin(115200);
  Serial1.begin(9600);
  waitSerialTimeout(1500);

  // BLE init
  if (!BLE.begin()) {
    Serial.println("ERROR: BLE.begin() failed");
    while (1) { delay(1000); }
  }
  Serial.println("BLE Advertising started. Device name = IMU_REL");

  BLE.setDeviceName("IMU_REL");
  BLE.setLocalName("IMU_REL");
  BLE.setAdvertisedService(imuService);

  imuService.addCharacteristic(pitchCharacteristic);
  imuService.addCharacteristic(ctrlCharacteristic);
  BLE.addService(imuService);

  const char *initValue = "0.00";
  pitchCharacteristic.writeValue((const uint8_t*)initValue, strlen(initValue));
  const char *ctrlInit = "";
  ctrlCharacteristic.writeValue((const uint8_t*)ctrlInit, strlen(ctrlInit));

  BLE.advertise();

  Wire.begin();
  Wire.setClock(400000);

  Serial.println("Dual IMU: relative orientation output");

  if (imu_port_begin(&imuA, ADDR_A) != 0) { Serial.println("init A fail"); while(1) delay(1000); }
  if (imu_port_begin(&imuB, ADDR_B) != 0) { Serial.println("init B fail"); while(1) delay(1000); }

  mahony_init(&stA, 2.0f, 0.005f);
  mahony_init(&stB, 2.0f, 0.005f);

  delay(STARTUP_SETTLE_MS);

  Serial.println("Calibrating bias... keep BOTH still.");
  calibrate_bias(&imuA, &biasA, BIAS_SAMPLES);
  calibrate_bias(&imuB, &biasB, BIAS_SAMPLES);

  Serial.print("BiasA dps: "); Serial.print(biasA.bx,3); Serial.print(","); Serial.print(biasA.by,3); Serial.print(","); Serial.println(biasA.bz,3);
  Serial.print("BiasB dps: "); Serial.print(biasB.bx,3); Serial.print(","); Serial.print(biasB.by,3); Serial.print(","); Serial.println(biasB.bz,3);

  // [ADDED] Option A: auto capture after post-calibration settle time.
  // Keep loop running so AHRS can settle before snapshotting q_ref.
  auto_capture_at_ms = millis() + ZERO_CAPTURE_MS;
  Serial.println("Hold still: auto-zero after settle. Send 'z' to capture/re-capture zero any time.");

  lastMicros = micros();

  // CSV header (printed once at startup)
  Serial.println("time_ms,relative_angle_deg");
  lastCsvPrintMs = millis();
}

void loop()
{
  BLE.poll();

  // [ADDED] Option B: manual capture command
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == 'z' || c == 'Z') {
      ref_capture_requested = true;
    }
  }

  // [ADDED] BLE manual capture command: write "z" / "Z" from app
  if (ctrlCharacteristic.written()) {
    uint8_t cmdBuf[20];
    int n = ctrlCharacteristic.valueLength();
    if (n > (int)sizeof(cmdBuf)) n = sizeof(cmdBuf);
    if (n > 0) {
      ctrlCharacteristic.readValue(cmdBuf, n);
      if (cmdBuf[0] == 'z' || cmdBuf[0] == 'Z') {
        ref_capture_requested = true;
      }
    }
  }

  unsigned long now = micros();
  float dt = (now - lastMicros) / 1000000.0f;
  lastMicros = now;
  if (dt <= 0.0f || dt > 0.05f) return;

  // update both
  update_one(imuA, stA, biasA, rtA, dt);
  update_one(imuB, stB, biasB, rtB, dt);

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < PRINT_INTERVAL_MS) return;
  lastPrint = millis();

  Quaternion qA = st_to_quat(stA);
  Quaternion qB = st_to_quat(stB);
  quat_normalize(qA);
  quat_normalize(qB);

  // Current orientation for output: A relative to B.
  Quaternion q_current = quat_mul(quat_conj(qB), qA);
  quat_normalize(q_current);

  // [ADDED] Option A trigger
  if (!ref_set && millis() >= auto_capture_at_ms) {
    ref_capture_requested = true;
  }

  // [ADDED] Reference capture / recapture
  if (ref_capture_requested) {
    q_ref = q_current;
    quat_normalize(q_ref);
    ref_set = true;
    ref_capture_requested = false;
    flex_lpf_init = false; // [ADDED] reset filter after (re)zero
  }

  if (!ref_set) return;

  // [ADDED] Relative orientation: q_rel = conj(q_ref) * q_current
  Quaternion q_rel = quat_relative(q_ref, q_current);

  // [ADDED] Yaw-robust sagittal flexion:
  // use gravity projection of q_rel onto sagittal plane (X-Z), then low-pass filter.
  float gx_rel, gy_rel, gz_rel;
  quat_gravity_body(q_rel, gx_rel, gy_rel, gz_rel);
  (void)gy_rel;
  float p_sag_deg = atan2f(gx_rel, gz_rel) * 57.2957795131f;
  p_sag_deg = wrap_deg_180(p_sag_deg);

  if (!flex_lpf_init) {
    flex_lpf_deg = p_sag_deg;
    flex_lpf_init = true;
  } else {
    // [ADDED] Turning detector: high common-mode rotation, low relative rotation.
    const float common_w_dps = 0.5f * norm3(
      rtA.gx_dps + rtB.gx_dps,
      rtA.gy_dps + rtB.gy_dps,
      rtA.gz_dps + rtB.gz_dps
    );
    const float rel_w_dps = 0.5f * norm3(
      rtA.gx_dps - rtB.gx_dps,
      rtA.gy_dps - rtB.gy_dps,
      rtA.gz_dps - rtB.gz_dps
    );
    const bool turning_mode = (common_w_dps > TURN_COMMON_DPS_THRESH) && (rel_w_dps < TURN_REL_DPS_THRESH);
    const float alpha = turning_mode ? FLEX_LPF_ALPHA_TURN : FLEX_LPF_ALPHA_BASE;
    flex_lpf_deg += alpha * (p_sag_deg - flex_lpf_deg);
  }

  // Motor feedback with cooldown to avoid continuous retriggering.
  const float postureAngleDeg = fabsf(flex_lpf_deg);
  const unsigned long nowMs = millis();

  // CSV stream at ~10 Hz for direct copy into a file.
  if (nowMs - lastCsvPrintMs >= CSV_INTERVAL_MS) {
    lastCsvPrintMs = nowMs;
    Serial.print(nowMs);
    Serial.print(",");
    Serial.println(flex_lpf_deg, 2);
  }
  if (nowMs >= motorCooldownUntilMs) {
    if (postureAngleDeg > MOTOR_STRONG_THRESH_DEG) {
      setAmp(MOTOR_STRONG_AMP);
      setCyc(MOTOR_STRONG_CYC);
      motorGo();
      motorCooldownUntilMs = millis() + MOTOR_STRONG_DURATION_MS;
    } else if (postureAngleDeg > MOTOR_LIGHT_THRESH_DEG) {
      setAmp(MOTOR_LIGHT_AMP);
      setCyc(MOTOR_LIGHT_CYC);
      motorGo();
      motorCooldownUntilMs = millis() + MOTOR_LIGHT_DURATION_MS;
    }
  }

  // Notify pitch as UTF-8 string (ASCII)
  char buf[20];
  int n = snprintf(buf, sizeof(buf), "%.2f", flex_lpf_deg);
  if (n < 0) {
    return;
  }
  if (n > (int)sizeof(buf)) {
    n = sizeof(buf);
  }

  pitchCharacteristic.writeValue((const uint8_t*)buf, n);
}



#pragma once
#include <math.h>

typedef struct {
  float q0, q1, q2, q3;
  float exInt, eyInt, ezInt;
  float Kp, Ki;
} Mahony6D;

static inline void mahony_init(Mahony6D *s, float kp, float ki)
{
  s->q0 = 1.0f; s->q1 = s->q2 = s->q3 = 0.0f;
  s->exInt = s->eyInt = s->ezInt = 0.0f;
  s->Kp = kp; s->Ki = ki;
}

static inline void mahony_update(Mahony6D *s,
                                 float gx, float gy, float gz,   // rad/s
                                 float ax, float ay, float az,   // g
                                 float dt)
{
  float norm = sqrtf(ax*ax + ay*ay + az*az);
  if (norm < 1e-6f) return;
  ax /= norm; ay /= norm; az /= norm;

  float q0=s->q0, q1=s->q1, q2=s->q2, q3=s->q3;

  float vx = 2.0f*(q1*q3 - q0*q2);
  float vy = 2.0f*(q0*q1 + q2*q3);
  float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

  float ex = (ay*vz - az*vy);
  float ey = (az*vx - ax*vz);
  float ez = (ax*vy - ay*vx);

  s->exInt += s->Ki * ex * dt;
  s->eyInt += s->Ki * ey * dt;
  s->ezInt += s->Ki * ez * dt;

  gx += s->Kp*ex + s->exInt;
  gy += s->Kp*ey + s->eyInt;
  gz += s->Kp*ez + s->ezInt;

  gx *= 0.5f*dt; gy *= 0.5f*dt; gz *= 0.5f*dt;

  float qa=q0, qb=q1, qc=q2, qd=q3;
  q0 += (-qb*gx - qc*gy - qd*gz);
  q1 += ( qa*gx + qc*gz - qd*gy);
  q2 += ( qa*gy - qb*gz + qd*gx);
  q3 += ( qa*gz + qb*gy - qc*gx);

  norm = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
  if (norm < 1e-6f) return;
  s->q0 = q0/norm; s->q1 = q1/norm; s->q2 = q2/norm; s->q3 = q3/norm;
}

static inline void mahony_get_ypr_deg(const Mahony6D *s, float *yaw, float *pitch, float *roll)
{
  float q0=s->q0, q1=s->q1, q2=s->q2, q3=s->q3;
  const float RAD2DEG = 57.2957795131f;

  // 与你之前公式一致
  *yaw   = -atan2f(2.0f*(q1*q2 + q0*q3), -2.0f*(q2*q2 + q3*q3) + 1.0f) * RAD2DEG;
  *pitch = -asinf(-2.0f*(q1*q3 - q0*q2)) * RAD2DEG;
  *roll  =  atan2f(2.0f*(q2*q3 + q0*q1), -2.0f*(q1*q1 + q2*q2) + 1.0f) * RAD2DEG;
}


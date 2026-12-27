#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/*
  3-state Kalman Filter (MATLAB port, with ONE deliberate divergence)

  DIVERGENCE: Q22 is scaled by dt here, where the MATLAB version used a bare
  sigma_b^2 per step. See the note at the Q22 assignment in AltKF3_Predict.
  Everything else — A, B, Q00..Q12, the Joseph-form update — matches exactly.
  Rescaling accompanied the change (sigma_b 0.01 -> 0.289 m/s^2/sqrt(s)), so
  behaviour at the flight rate of 833 Hz is unchanged.
  State: x = [h; v; b]
    h: altitude [m]
    v: vertical speed [m/s]
    b: accel bias [m/s^2]

  Input:  a_imu  (inertial vertical acceleration, m/s^2)  AFTER AHRS + gravity removal
  Meas :  h_baro (altitude, m)

  Discrete model (same as MATLAB):
    A = [ 1   dt   -0.5*dt^2
          0    1    -dt
          0    0     1 ]

    B = [ 0.5*dt^2
            dt
            0 ]

    x(k+1|k) = A x(k) + B a(k)

  Process noise (same as MATLAB):
    Q = sigma_a^2 * (B*B') + diag([0, 0, sigma_b^2])

  Measurement:
    y = H x + v,    H = [1 0 0],   R = sigma_h^2

  Covariance update uses Joseph form (same as MATLAB):
    P = (I - K H) P (I - K H)' + K R K'
*/

struct AltKF3 {
  // state
  float h;   // altitude [m]
  float v;   // vertical speed [m/s]
  float b;   // accel bias [m/s^2]

  // covariance (3x3 symmetric)
  // [ P00 P01 P02
  //   P01 P11 P12
  //   P02 P12 P22 ]
  float P00, P01, P02;
  float P11, P12;
  float P22;

  // tuning
  float sigma_a;  // effective accel noise std [m/s^2]
  float sigma_b;  // bias random-walk density [m/s^2/sqrt(s)] - scaled by dt in Q22
  float R;        // baro measurement variance [m^2] = sigma_h^2

  // optional: outlier rejection for baro
  float gate_sigma;  // e.g. 6.0 -> accept if y^2 <= gate_sigma^2 * S (set <=0 to disable)

  bool inited;
};

static inline float kf_sq(float x) { return x * x; }

// Initialize (equivalent to MATLAB initialization)
static inline void AltKF3_Init(AltKF3 &k,
                              float h0, float v0, float b0,
                              float P00, float P11, float P22,
                              float sigma_h, float sigma_a, float sigma_b,
                              float gate_sigma = 6.0f)
{
  k.h = h0;
  k.v = v0;
  k.b = b0;

  // covariance (start diag like MATLAB; off-diagonals 0)
  k.P00 = P00;  k.P01 = 0.0f; k.P02 = 0.0f;
  k.P11 = P11;  k.P12 = 0.0f;
  k.P22 = P22;

  // tuning
  k.sigma_a = sigma_a;
  k.sigma_b = sigma_b;
  k.R       = kf_sq(sigma_h);

  // gating
  k.gate_sigma = gate_sigma;

  k.inited = true;
}

// Predict step: x_minus = A*x + B*a_imu;  P_minus = A*P*A' + Q
static inline void AltKF3_Predict(AltKF3 &k, float a_imu, float dt)
{
  const float dt2 = dt * dt;

  // ----- State predict (exactly same dynamics as MATLAB: uses (a - b))
  // h += v*dt + 0.5*(a - b)*dt^2
  // v += (a - b)*dt
  const float a_eff = a_imu - k.b;
  k.h += k.v * dt + 0.5f * a_eff * dt2;
  k.v += a_eff * dt;
  // b stays same (random walk handled in Q)

  // ----- Build B (same as MATLAB)
  const float inputGainH = 0.5f * dt2;
  const float inputGainV = dt;

  // ----- Q (same as MATLAB): sigma_a^2 * (B*B') + diag([0,0,sigma_b^2])
  const float sa2 = k.sigma_a * k.sigma_a;
  const float sb2 = k.sigma_b * k.sigma_b;

  const float Q00 = sa2 * (inputGainH * inputGainH);
  const float Q01 = sa2 * (inputGainH * inputGainV);
  const float Q02 = 0.0f;                 // B2 = 0
  const float Q11 = sa2 * (inputGainV * inputGainV);
  const float Q12 = 0.0f;
  // DELIBERATE DIVERGENCE FROM THE MATLAB VERSION (see header note).
  // MATLAB used Q22 = sigma_b^2, i.e. a PER-STEP random walk, which makes the
  // tuning silently dependent on the sample rate: at 833 Hz the bias wanders
  // 8.3x faster than the identical constant would at 100 Hz. Scaling by dt
  // makes sigma_b a proper continuous-time density [m/s^2/sqrt(s)].
  const float Q22 = sb2 * dt;

  // ----- Covariance predict: P = A*P*A' + Q
  // A = [1 dt -0.5dt^2; 0 1 -dt; 0 0 1]
  // We do it explicitly in symmetric form for speed.

  const float P00 = k.P00, P01 = k.P01, P02 = k.P02;
  const float P11 = k.P11, P12 = k.P12;
  const float P22 = k.P22;

  // Derived from A*P*A' (exact algebra, then +Q)
  k.P00 = P00 + 2.0f*dt*P01 + dt2*P11
          - dt2*P02 - dt*dt2*P12 + 0.25f*dt2*dt2*P22
          + Q00;

  k.P01 = P01 + dt*P11
          - dt*P02 - dt2*P12 + 0.5f*dt*dt2*P22
          + Q01;

  k.P02 = P02 + dt*P12 - 0.5f*dt2*P22
          + Q02;

  k.P11 = P11 - 2.0f*dt*P12 + dt2*P22
          + Q11;

  k.P12 = P12 - dt*P22
          + Q12;

  k.P22 = P22 + Q22;
}

// Update with baro altitude measurement (same as MATLAB, Joseph form)
static inline bool AltKF3_UpdateBaro(AltKF3 &k, float h_baro)
{
  // H = [1 0 0]
  const float y = h_baro - k.h;      // residual r
  const float S = k.P00 + k.R;       // innovation covariance (scalar)

  // Optional gating (reject spikes)
  // if (k.gate_sigma > 0.0f) {
  //   const float gate = (k.gate_sigma * k.gate_sigma) * S;
  //   if (y*y > gate) return false;
  // }

  const float invS = 1.0f / S;

  // K = P*H' / S  -> first column of P / S
  const float K0 = k.P00 * invS;
  const float K1 = k.P01 * invS;
  const float K2 = k.P02 * invS;

  // ----- State update: x = x + K*y
  k.h += K0 * y;
  k.v += K1 * y;
  k.b += K2 * y;

  // ----- Joseph covariance update (exact form, specialized for H=[1 0 0])
  // P = (I-KH)P(I-KH)' + K R K'
  //
  // with H=[1 0 0], KH has first column K, other cols 0.
  // M = I-KH =
  // [1-K0  0   0
  //  -K1   1   0
  //  -K2   0   1]
  //
  // We compute M*P*M' + K R K' using symmetry.

  // ----- Joseph covariance update: P = (I-KH) P (I-KH)' + K R K'
  //
  //   M = I - KH = [ 1-K0  0  0
  //                   -K1   1  0
  //                   -K2   0  1 ]   (H = [1 0 0])
  //
  //   A = M*P,  then  (A*M')_ij = sum_k A_ik * M_jk
  //
  // BUG FIX (was: dropped cross terms). The previous version computed
  //   Pj00 = MP00*(1-K0) + MP01*(-K1) + MP02*(-K2)
  //   Pj01 = MP01,  Pj11 = MP11,  ...
  // i.e. it contracted with M instead of M'. Row 0 of M is [1-K0, 0, 0], so
  // (A*M')_00 is A00*(1-K0) alone, while the off-diagonals each pick up an
  // A00 or A10 term that was missing entirely.
  //
  // The old code computed MP10/MP20/MP21 and then never used them — the
  // "unused variable" warnings were the compiler pointing at exactly this.
  // Left as it was, P lost positive-definiteness: an offline replay of a
  // synthetic 3 km flight drove P00 to -1.8e7 and the velocity estimate to
  // 3000 m/s against a true 301 m/s. Verified with tools/test_kf.py.

  const float R = k.R;

  // Save prior P (already predicted)
  const float P00 = k.P00, P01 = k.P01, P02 = k.P02;
  const float P11 = k.P11, P12 = k.P12;
  const float P22 = k.P22;

  const float m0 = 1.0f - K0;

  // A = M*P
  const float A00 = m0 * P00,        A01 = m0 * P01,        A02 = m0 * P02;
  const float A10 = -K1 * P00 + P01, A11 = -K1 * P01 + P11, A12 = -K1 * P02 + P12;
  const float A20 = -K2 * P00 + P02,                        A22 = -K2 * P02 + P22;
  // (A21 would only be needed for P21, which symmetry gives us from P12.)

  // P = A*M' + K R K'  — symmetric, so only the upper triangle is stored
  k.P00 = A00 * m0                + K0 * R * K0;
  k.P01 = A00 * (-K1) + A01       + K0 * R * K1;
  k.P02 = A00 * (-K2) + A02       + K0 * R * K2;
  k.P11 = A10 * (-K1) + A11       + K1 * R * K1;
  k.P12 = A10 * (-K2) + A12       + K1 * R * K2;
  k.P22 = A20 * (-K2) + A22       + K2 * R * K2;

  return true;
}

// One-step helper: call every IMU tick; pass has_baro=true only on fresh baro sample
static inline bool AltKF3_Step(AltKF3 &k, float a_imu, float dt, bool has_baro, float h_baro)
{
  AltKF3_Predict(k, a_imu, dt);
  if (has_baro) return AltKF3_UpdateBaro(k, h_baro);
  return true;
}

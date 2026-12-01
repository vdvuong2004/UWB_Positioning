/**
 * @file stm32_uwb_imu_ekf.hpp
 * @brief Lightweight C++ header-only UWB + MPU6050 Sensor Fusion EKF (STM32F103 / Arduino).
 *
 * Matches the Python UwbImuEKF architecture so it can optionally run directly on
 * the STM32 tag (single-precision float, zero dynamic memory allocation):
 *   1. Complementary Tilt Filter (Roll / Pitch) + Gravity removal
 *   2. 6-state EKF: x = [px, py, vx, vy, yaw, b_gz]
 *   3. Tightly-coupled UWB range update with Asymmetric NLOS R-inflation
 *   4. Zero-Velocity Update (ZUPT) when stationary
 */

#ifndef STM32_UWB_IMU_EKF_HPP
#define STM32_UWB_IMU_EKF_HPP

#include <math.h>
#include <string.h>

class UwbImuEmbeddedFilter {
public:
    static constexpr float GRAVITY = 9.80665f;
    static constexpr float DEG2RAD = 0.0174532925f;

    // Attitude (Body -> Level frame)
    float roll = 0.0f;
    float pitch = 0.0f;
    bool att_init = false;

    // 6-state EKF: [px, py, vx, vy, yaw, b_gz]
    float x[6] = {0};
    float P[6][6] = {{0}};
    bool ekf_init = false;

    // Tuning parameters
    float r_var;
    float q_acc;
    float q_gz;
    float q_bgz;
    float comp_alpha_still = 0.960f;
    float comp_alpha_moving = 0.9995f;

    // ZUPT state
    float still_sec = 0.0f;
    bool stationary = false;
    uint8_t neg_streak[16] = {0};

    UwbImuEmbeddedFilter(
        float range_sigma_m = 0.12f,
        float accel_sigma_mps2 = 0.45f,
        float gyro_z_sigma_radps = 0.015f,
        float gyro_bias_rw = 0.0005f
    ) {
        r_var = range_sigma_m * range_sigma_m;
        q_acc = accel_sigma_mps2 * accel_sigma_mps2;
        q_gz = gyro_z_sigma_radps * gyro_z_sigma_radps;
        q_bgz = gyro_bias_rw * gyro_bias_rw;
    }

    static float wrap_pi(float a) {
        while (a > 3.14159265f) a -= 6.28318530f;
        while (a < -3.14159265f) a += 6.28318530f;
        return a;
    }

    void init(float x0, float y0, float yaw0 = 0.0f) {
        memset(x, 0, sizeof(x));
        memset(P, 0, sizeof(P));
        x[0] = x0;
        x[1] = y0;
        x[4] = wrap_pi(yaw0);
        P[0][0] = 0.30f * 0.30f;
        P[1][1] = 0.30f * 0.30f;
        P[2][2] = 0.50f * 0.50f;
        P[3][3] = 0.50f * 0.50f;
        P[4][4] = 0.50f * 0.50f;
        P[5][5] = 0.02f * 0.02f;
        ekf_init = true;
    }

    /**
     * @brief 100 Hz IMU Prediction step.
     * @param ax_g, ay_g, az_g   Calibrated accel in [g] (from uwb_tag v3.3)
     * @param gx_dps, gy_dps, gz_dps  Calibrated gyro in [deg/s]
     * @param dt                 Elapsed time in seconds
     */
    void predict_imu(float ax_g, float ay_g, float az_g,
                     float gx_dps, float gy_dps, float gz_dps, float dt) {
        if (dt <= 0.0f || dt > 0.5f) return;

        float a_norm = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
        float g_norm = sqrtf(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps);

        if (fabsf(a_norm - 1.0f) < 0.04f && g_norm < 2.5f) {
            still_sec += dt;
        } else {
            still_sec = 0.0f;
        }
        stationary = (still_sec >= 0.35f);

        float wx = gx_dps * DEG2RAD;
        float wy = gy_dps * DEG2RAD;
        float wz = gz_dps * DEG2RAD;

        // 1. Complementary Filter for Roll & Pitch
        float roll_acc = atan2f(ay_g, az_g);
        float pitch_acc = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g));

        if (!att_init) {
            roll = roll_acc;
            pitch = pitch_acc;
            att_init = true;
        } else {
            float alpha = 1.0f;
            if (fabsf(a_norm - 1.0f) < 0.15f) {
                alpha = stationary ? comp_alpha_still : comp_alpha_moving;
            }
            roll = alpha * (roll + wx * dt) + (1.0f - alpha) * roll_acc;
            pitch = alpha * (pitch + wy * dt) + (1.0f - alpha) * pitch_acc;
        }

        if (!ekf_init) return;

        // 2. Body -> Tilt-compensated horizontal frame + Gravity removal
        float cr = cosf(roll), sr = sinf(roll);
        float cp = cosf(pitch), sp = sinf(pitch);

        float ax_m = ax_g * GRAVITY, ay_m = ay_g * GRAVITY, az_m = az_g * GRAVITY;
        // R_y(pitch) * R_x(roll) * a_body
        float a_lvl_x = cp * ax_m + sp * sr * ay_m + sp * cr * az_m;
        float a_lvl_y = cr * ay_m - sr * az_m;
        // Vertical world yaw rate from body gyro
        float wz_lvl = -sp * wx + cp * sr * wy + cp * cr * wz;

        // 3. Rotate horizontal accel into UWB Map frame via yaw = x[4]
        float cy = cosf(x[4]), sy = sinf(x[4]);
        float awx = cy * a_lvl_x - sy * a_lvl_y;
        float awy = sy * a_lvl_x + cy * a_lvl_y;

        float dt2 = dt * dt;
        float dt3 = dt2 * dt;
        float dt4 = dt2 * dt2;

        // State update
        x[0] += x[2] * dt + 0.5f * awx * dt2;
        x[1] += x[3] * dt + 0.5f * awy * dt2;
        x[2] += awx * dt;
        x[3] += awy * dt;
        x[4] = wrap_pi(x[4] + (wz_lvl - x[5]) * dt);

        // Jacobian F (6x6)
        float F[6][6] = {{0}};
        for (int i = 0; i < 6; i++) F[i][i] = 1.0f;
        F[0][2] = dt;
        F[1][3] = dt;
        F[0][4] = -0.5f * awy * dt2;
        F[1][4] =  0.5f * awx * dt2;
        F[2][4] = -awy * dt;
        F[3][4] =  awx * dt;
        F[4][5] = -dt;

        // P = F * P * F^T + Q
        float FP[6][6] = {{0}};
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++)
                for (int k = 0; k < 6; k++)
                    FP[i][j] += F[i][k] * P[k][j];

        float P_new[6][6] = {{0}};
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++)
                for (int k = 0; k < 6; k++)
                    P_new[i][j] += FP[i][k] * F[j][k];

        for (int i = 0; i < 2; i++) {
            P_new[i][i]         += q_acc * dt4 * 0.25f;
            P_new[i][i + 2]     += q_acc * dt3 * 0.5f;
            P_new[i + 2][i]     += q_acc * dt3 * 0.5f;
            P_new[i + 2][i + 2] += q_acc * dt2;
        }
        P_new[4][4] += q_gz * dt;
        P_new[5][5] += q_bgz * dt;

        memcpy(P, P_new, sizeof(P));

        if (stationary) {
            apply_zupt(wz_lvl);
        }
    }

    /**
     * @brief Tightly-coupled UWB range update with NLOS R-inflation.
     */
    bool update_range(float ax, float ay, float r_m, uint8_t anchor_idx = 0) {
        if (!ekf_init) return false;

        float dx = x[0] - ax;
        float dy = x[1] - ay;
        float pred = sqrtf(dx * dx + dy * dy);
        if (pred < 1e-4f) return false;

        float H0 = dx / pred;
        float H1 = dy / pred;
        float y = r_m - pred;

        float PH0 = P[0][0] * H0 + P[0][1] * H1;
        float PH1 = P[1][0] * H0 + P[1][1] * H1;
        float S0 = H0 * PH0 + H1 * PH1 + r_var;
        float sigma = sqrtf(S0 > 1e-9f ? S0 : 1e-9f);

        uint8_t idx = anchor_idx & 0x0F;
        float cur_r_var = r_var;
        if (y < -3.0f * sigma) {
            if (neg_streak[idx] < 255) neg_streak[idx]++;
            if (neg_streak[idx] < 3 || y < -2.5f) return false;
            cur_r_var = r_var * 4.0f;
        } else {
            neg_streak[idx] = 0;
            if (y > 3.2f * sigma || y > 0.55f) {
                return false;  // Clear NLOS blockage: hard-reject so 40 Hz stream doesn't accumulate bias
            } else if (y > 2.0f * sigma) {
                float ratio = y / (2.0f * sigma);
                float inf = ratio * ratio * 4.0f;
                if (inf > 100.0f) inf = 100.0f;
                cur_r_var = r_var * inf;
            }
        }

        float PH[6];
        for (int i = 0; i < 6; i++) PH[i] = P[i][0] * H0 + P[i][1] * H1;
        float S = H0 * PH[0] + H1 * PH[1] + cur_r_var;
        float K[6];
        for (int i = 0; i < 6; i++) {
            K[i] = PH[i] / S;
            x[i] += K[i] * y;
        }
        x[4] = wrap_pi(x[4]);

        float P_new[6][6];
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 6; j++) {
                P_new[i][j] = P[i][j] - K[i] * PH[j];
            }
        }
        memcpy(P, P_new, sizeof(P));
        return true;
    }

private:
    void apply_zupt(float wz_lvl) {
        // Zero velocity pseudo-update for vx (idx 2) and vy (idx 3)
        float r_v = 0.025f * 0.025f;
        for (int idx = 2; idx <= 3; idx++) {
            float y = 0.0f - x[idx];
            float S = P[idx][idx] + r_v;
            float K[6], P_row[6];
            for (int i = 0; i < 6; i++) {
                K[i] = P[i][idx] / S;
                P_row[i] = P[idx][i];
            }
            for (int i = 0; i < 6; i++) {
                x[i] += K[i] * y;
                for (int j = 0; j < 6; j++) P[i][j] -= K[i] * P_row[j];
            }
        }
        // Stationary gyro reading directly measures b_gz (idx 5)
        float r_g = 0.015f * 0.015f;
        float y = wz_lvl - x[5];
        float S = P[5][5] + r_g;
        float K[6], P_row[6];
        for (int i = 0; i < 6; i++) {
            K[i] = P[i][5] / S;
            P_row[i] = P[5][i];
        }
        for (int i = 0; i < 6; i++) {
            x[i] += K[i] * y;
            for (int j = 0; j < 6; j++) P[i][j] -= K[i] * P_row[j];
        }
        x[4] = wrap_pi(x[4]);
    }
};

#endif

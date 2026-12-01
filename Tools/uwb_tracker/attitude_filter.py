"""
IMU Attitude & Linear Acceleration Pipeline for UWB_Positioning (MPU6050).

Implements the exact signal-processing chain from raw/calibrated IMU readings:
  1. Unit conversion (g -> m/s^2, deg/s -> rad/s)
  2. Stationary / Zero-Velocity (ZUPT) detection
  3. 3D Quaternion Complementary (Mahony) Filter for Roll & Pitch
     - Uses gyroscope for fast rotation tracking
     - Uses accelerometer gravity vector to prevent Roll/Pitch drift
     - Does NOT pull Yaw around World-Z (no false magnetometer assumptions)
  4. Body-to-Level/World frame rotation R(q)
  5. Gravity removal: a_linear = R(q) * a_body - [0, 0, g]^T
"""

import math
import numpy as np

GRAVITY = 9.80665


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """Multiply two Hamilton quaternions [w, x, y, z]."""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ], dtype=float)


def quat_normalize(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    return q / n


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Convert quaternion [w, x, y, z] (Body -> World0) to 3x3 rotation matrix."""
    w, x, y, z = q
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],
        [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)],
    ], dtype=float)


def euler_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert Z-Y-X Euler angles (rad) to quaternion [w, x, y, z]."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return quat_normalize(np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ], dtype=float))


def quat_to_euler(q: np.ndarray):
    """Extract (roll, pitch, yaw) in radians (Z-Y-X convention) from [w, x, y, z]."""
    w, x, y, z = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class AttitudeFilter:
    """
    3D Quaternion Complementary (Mahony) Attitude Estimator + ZUPT Detector.

    Input from uwb_tag.ino v3.3+:
      IMU <t_ms> <ax> <ay> <az> <gx> <gy> <gz>
      where a is already 6-face calibrated in [g] (Z ~ +1g at rest flat),
      and g is already startup-bias-removed in [deg/s].
    """

    def __init__(self, kp_still: float = 2.0, kp_moving: float = 0.05, ki_still: float = 0.05, accel_gate_g: float = 0.15):
        self.kp_still = kp_still
        self.kp_moving = kp_moving
        self.ki_still = ki_still
        self.accel_gate_g = accel_gate_g
        self.q = None
        self.e_int = np.zeros(3, dtype=float)
        self.last_t_ms = None

        # Stationary (ZUPT) detector state
        self.still_time = 0.0
        self.is_stationary = False
        self.gyro_bias_est = np.zeros(3, dtype=float)  # residual fine bias (rad/s)

    def reset(self):
        self.q = None
        self.e_int[:] = 0.0
        self.last_t_ms = None
        self.still_time = 0.0
        self.is_stationary = False

    def update(self, t_ms: float, accel_g, gyro_dps):
        """
        Process one IMU sample.

        Returns dict:
          dt: elapsed time (s) since previous IMU sample (0.0 on first sample)
          accel_ms2: calibrated body accel in m/s^2
          gyro_rad: gyro rate in rad/s (with fine residual bias removed)
          R: 3x3 Body -> World0 rotation matrix
          a_linear0: gravity-removed linear acceleration in World0 frame (m/s^2)
          roll, pitch, yaw0: Euler angles (rad)
          is_stationary: True if tag has been still for >= 0.35 s
          wz_world: vertical angular velocity around World Z (rad/s)
        """
        a_g = np.asarray(accel_g, dtype=float)
        g_dps = np.asarray(gyro_dps, dtype=float)
        a_ms2 = a_g * GRAVITY
        g_rad_raw = np.deg2rad(g_dps)

        if self.last_t_ms is None:
            self.last_t_ms = t_ms
            dt = 0.0
        else:
            dt = (t_ms - self.last_t_ms) * 1e-3
            if dt < 0.0 or dt > 0.5:
                # Handle MCU reset / timer jump / long pause gracefully
                dt = 0.01
            self.last_t_ms = t_ms

        # 1. Stationary detection (for ZUPT and slow fine gyro bias tracking)
        a_norm_g = float(np.linalg.norm(a_g))
        g_norm_dps = float(np.linalg.norm(g_dps))
        if abs(a_norm_g - 1.0) < 0.04 and g_norm_dps < 2.5:
            self.still_time += dt
        else:
            self.still_time = 0.0
        self.is_stationary = self.still_time >= 0.35

        if self.is_stationary and dt > 0.0:
            # Track slow thermal gyro drift while tag is stationary
            alpha_b = min(0.02, dt * 0.5)
            self.gyro_bias_est = (1.0 - alpha_b) * self.gyro_bias_est + alpha_b * g_rad_raw

        g_rad = g_rad_raw - self.gyro_bias_est

        # 2. Initialize attitude from gravity on the first valid sample
        if self.q is None:
            if a_norm_g > 0.2:
                roll0 = math.atan2(a_g[1], a_g[2])
                pitch0 = math.atan2(-a_g[0], math.hypot(a_g[1], a_g[2]))
            else:
                roll0, pitch0 = 0.0, 0.0
            self.q = euler_to_quat(roll0, pitch0, 0.0)
            R = quat_to_rotmat(self.q)
            a_linear0 = R @ a_ms2 - np.array([0.0, 0.0, GRAVITY])
            roll, pitch, yaw0 = quat_to_euler(self.q)
            return {
                "dt": 0.0,
                "accel_ms2": a_ms2,
                "gyro_rad": g_rad,
                "R": R,
                "a_linear0": a_linear0,
                "roll": roll,
                "pitch": pitch,
                "yaw0": yaw0,
                "is_stationary": self.is_stationary,
                "wz_world": float((R @ g_rad)[2]),
            }

        # 3. Gravity feedback for Roll/Pitch (strong when stationary, ultra-light when moving
        #    so horizontal dynamic acceleration does NOT tilt Roll/Pitch and cancel linear accel!)
        omega = g_rad.copy()
        if 0.2 < a_norm_g and abs(a_norm_g - 1.0) < self.accel_gate_g:
            a_unit = a_g / a_norm_g
            w, x, y, z = self.q
            # Predicted gravity direction (+Z_world) expressed in Body frame: R^T * [0, 0, 1]
            g_pred_body = np.array([
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ], dtype=float)
            # Cross-product error in Body frame (world Z error is identically 0 -> never corrupts yaw)
            err = np.cross(a_unit, g_pred_body)
            weight = max(0.0, 1.0 - abs(a_norm_g - 1.0) / self.accel_gate_g)
            if self.is_stationary:
                self.e_int += err * dt * weight
                omega += (self.kp_still * weight) * err + self.ki_still * self.e_int
            else:
                omega += (self.kp_moving * weight) * err + self.ki_still * self.e_int

        # 4. Integrate quaternion using exact axis-angle delta-q
        if dt > 0.0:
            dtheta = omega * dt
            angle = float(np.linalg.norm(dtheta))
            if angle > 1e-12:
                half = 0.5 * angle
                s = math.sin(half) / angle
                dq = np.array([math.cos(half), dtheta[0] * s, dtheta[1] * s, dtheta[2] * s], dtype=float)
                self.q = quat_normalize(quat_mul(self.q, dq))

        # 5. Rotate acceleration Body -> World0 and remove gravity (+Z up)
        R = quat_to_rotmat(self.q)
        a_world0 = R @ a_ms2
        a_linear0 = a_world0 - np.array([0.0, 0.0, GRAVITY])
        roll, pitch, yaw0 = quat_to_euler(self.q)
        wz_world = float((R @ g_rad)[2])

        return {
            "dt": dt,
            "accel_ms2": a_ms2,
            "gyro_rad": g_rad,
            "R": R,
            "a_linear0": a_linear0,
            "roll": roll,
            "pitch": pitch,
            "yaw0": yaw0,
            "is_stationary": self.is_stationary,
            "wz_world": wz_world,
        }

#pragma once

#include <math.h>
#include <stdint.h>

/**
 * @file mecharm_ik.h
 * @brief Lightweight C++ Forward & Inverse Kinematics for MechArm 270 M5
 *        (runs in < 0.3 ms on ESP32-S3 FPU for real-time XYZ Cartesian jogging).
 */

namespace pendant {

static constexpr float L_BASE_Z  = 138.0f;
static constexpr float L_UPPER   = 100.0f;
static constexpr float L_ELBOW_Z = 5.0f;
static constexpr float L_FORE    = 108.0f;
static constexpr float L_FLANGE  = 65.0f;

static constexpr float J_MIN[6] = {-160.0f, -85.0f, -115.0f, -160.0f, -100.0f, -180.0f};
static constexpr float J_MAX[6] = { 160.0f,  90.0f,   45.0f,  160.0f,  100.0f,  180.0f};

static inline float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/**
 * @brief Compute MechArm 270 flange position (x, y, z in mm) from 6 joint angles (deg).
 */
inline void mecharmFK(const float q_deg[6], float& out_x, float& out_y, float& out_z) {
    constexpr float D2R = 0.01745329252f;
    const float q0 = q_deg[0] * D2R;
    const float q1 = q_deg[1] * D2R;
    const float q2 = q_deg[2] * D2R;
    const float q3 = q_deg[3] * D2R;
    const float q4 = q_deg[4] * D2R;

    // Build 4x4 transform incrementally: Rz(q0) * Tz(L_BASE) * Ry(q1) * Tz(L_UPPER) * Ry(q2)
    // * T(L_FORE, 0, L_ELBOW_Z) * Rx(q3) * Ry(q4) * Tx(L_FLANGE)
    // Using compact 3D point chaining from tip back to base (zero 4x4 matrix overhead!):
    // Tip in J5 frame: (L_FLANGE, 0, 0)
    float x = L_FLANGE, y = 0.0f, z = 0.0f;

    // Ry(q4)
    float c = cosf(q4), s = sinf(q4);
    float nx = c * x + s * z;
    float nz = -s * x + c * z;
    x = nx; z = nz;

    // Rx(q3)
    c = cosf(q3); s = sinf(q3);
    float ny = c * y - s * z;
    nz = s * y + c * z;
    y = ny; z = nz;

    // Translate forearm (L_FORE, 0, L_ELBOW_Z)
    x += L_FORE;
    z += L_ELBOW_Z;

    // Ry(q2)
    c = cosf(q2); s = sinf(q2);
    nx = c * x + s * z;
    nz = -s * x + c * z;
    x = nx; z = nz;

    // Translate upper arm (0, 0, L_UPPER)
    z += L_UPPER;

    // Ry(q1)
    c = cosf(q1); s = sinf(q1);
    nx = c * x + s * z;
    nz = -s * x + c * z;
    x = nx; z = nz;

    // Translate base (0, 0, L_BASE_Z)
    z += L_BASE_Z;

    // Rz(q0)
    c = cosf(q0); s = sinf(q0);
    out_x = c * x - s * y;
    out_y = s * x + c * y;
    out_z = z;
}

/**
 * @brief Fast 3-DOF Damped Least-Squares IK (solves J1, J2, J3, J5 to reach target XYZ).
 * @return true if converged within 2.5 mm.
 */
inline bool mecharmIK_XYZ(float tx, float ty, float tz, const float seed_deg[6], float out_deg[6]) {
    for (int i = 0; i < 6; ++i) out_deg[i] = clampf(seed_deg[i], J_MIN[i], J_MAX[i]);

    // Active joints for smooth XYZ reach: J1(0), J2(1), J3(2), J5(4)
    const int active[4] = {0, 1, 2, 4};
    constexpr float eps = 0.08f;
    constexpr float lam2 = 0.15f * 0.15f;

    for (int iter = 0; iter < 24; ++iter) {
        float cx, cy, cz;
        mecharmFK(out_deg, cx, cy, cz);
        const float ex = tx - cx, ey = ty - cy, ez = tz - cz;
        if (ex * ex + ey * ey + ez * ez < 0.25f) return true;

        // 3x4 Jacobian
        float J[3][4];
        for (int k = 0; k < 4; ++k) {
            float qp[6];
            for (int i = 0; i < 6; ++i) qp[i] = out_deg[i];
            qp[active[k]] += eps;
            float px, py, pz;
            mecharmFK(qp, px, py, pz);
            J[0][k] = (px - cx) / eps;
            J[1][k] = (py - cy) / eps;
            J[2][k] = (pz - cz) / eps;
        }

        // A = J * J^T + lam2 * I (symmetric 3x3)
        float A[3][3] = {{0}};
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                float sum = 0.0f;
                for (int k = 0; k < 4; ++k) sum += J[r][k] * J[c][k];
                A[r][c] = sum + ((r == c) ? lam2 : 0.0f);
            }
        }

        // Solve 3x3 A * u = e via Cramer's rule
        auto det3 = [](float m[3][3]) -> float {
            return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                 - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                 + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        };
        const float D = det3(A);
        if (fabsf(D) < 1e-6f) break;

        float e[3] = {ex, ey, ez};
        float u[3];
        for (int col = 0; col < 3; ++col) {
            float M[3][3];
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    M[r][c] = (c == col) ? e[r] : A[r][c];
            u[col] = det3(M) / D;
        }

        // dq = J^T * u
        float dq[4];
        float max_dq = 0.0f;
        for (int k = 0; k < 4; ++k) {
            dq[k] = J[0][k] * u[0] + J[1][k] * u[1] + J[2][k] * u[2];
            if (fabsf(dq[k]) > max_dq) max_dq = fabsf(dq[k]);
        }
        const float scale = (max_dq > 10.0f) ? (10.0f / max_dq) : 1.0f;
        for (int k = 0; k < 4; ++k) {
            const int ji = active[k];
            out_deg[ji] = clampf(out_deg[ji] + dq[k] * scale, J_MIN[ji], J_MAX[ji]);
        }
    }

    float fx, fy, fz;
    mecharmFK(out_deg, fx, fy, fz);
    const float dx = tx - fx, dy = ty - fy, dz = tz - fz;
    return (dx * dx + dy * dy + dz * dz) < 6.25f;
}

} // namespace pendant

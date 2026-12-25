#pragma once
#include <array>
#include <cmath>
#include <cstdint>

class FootImuOdometry {
public:
    static constexpr double kHipX = 0.1934;
    static constexpr double kHipY = 0.0465;
    static constexpr double kLHip = 0.0955;
    static constexpr double kLThigh = 0.2130;
    static constexpr double kLCalf = 0.2130;

    void reset(double yaw_now = 0.0) {
        x_ = y_ = vx_b_ = vy_b_ = 0.0;
        yaw_origin_ = yaw_now;
        yaw_rel_ = 0.0;
        origin_set_ = true;
    }

    void update(double dt,
                const std::array<float, 4>& quat_wxyz,
                const std::array<float, 3>& gyro_b,
                const std::array<float, 12>& q,
                const std::array<float, 12>& dq,
                const std::array<int16_t, 4>& foot_force,
                bool stationary_lock,
                int16_t contact_thresh = 25) {
        if (dt <= 0.0 || dt > 0.05) return;
        double w = quat_wxyz[0], x = quat_wxyz[1], y = quat_wxyz[2], z = quat_wxyz[3];
        double n = std::sqrt(w*w + x*x + y*y + z*z);
        if (n < 1e-6) return;
        w /= n; x /= n; y /= n; z /= n;

        double yaw_abs = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
        if (!origin_set_) { yaw_origin_ = yaw_abs; origin_set_ = true; }
        yaw_rel_ = std::atan2(std::sin(yaw_abs - yaw_origin_), std::cos(yaw_abs - yaw_origin_));

        if (stationary_lock) {
            vx_b_ *= 0.8;
            vy_b_ *= 0.8;
            return;
        }

        // R_wb (body -> world)
        double r00 = 1.0 - 2.0*(y*y + z*z), r01 = 2.0*(x*y - w*z), r02 = 2.0*(x*z + w*y);
        double r10 = 2.0*(x*y + w*z),       r11 = 1.0 - 2.0*(x*x + z*z), r12 = 2.0*(y*z - w*x);

        static constexpr double kOffX[4] = { kHipX,  kHipX, -kHipX, -kHipX};
        static constexpr double kOffY[4] = {-kHipY,  kHipY, -kHipY,  kHipY};
        static constexpr double kSide[4] = {-1.0,    1.0,   -1.0,    1.0};

        double vbx_sum = 0.0, vby_sum = 0.0, vbz_sum = 0.0;
        int n_stance = 0;
        double max_dq = 0.0;
        for (int i = 0; i < 12; ++i) max_dq = std::max(max_dq, std::abs(static_cast<double>(dq[i])));

        for (int leg = 0; leg < 4; ++leg) {
            if (foot_force[leg] < contact_thresh) continue;
            int idx = leg * 3;
            double q0 = q[idx], q1 = q[idx+1], q2 = q[idx+2];
            double dq0 = dq[idx], dq1 = dq[idx+1], dq2 = dq[idx+2];
            double s = kSide[leg];

            double s0 = std::sin(q0), c0 = std::cos(q0);
            double s1 = std::sin(q1), c1 = std::cos(q1);
            double s12 = std::sin(q1 + q2), c12 = std::cos(q1 + q2);

            double px = kOffX[leg] - kLThigh * s1 - kLCalf * s12;
            double zloc = -kLThigh * c1 - kLCalf * c12;
            double py = kOffY[leg] + s * kLHip * c0 - zloc * s0;
            double pz = s * kLHip * s0 + zloc * c0;

            double dpx = (-kLThigh * c1 - kLCalf * c12) * dq1 + (-kLCalf * c12) * dq2;
            double dzloc = (kLThigh * s1 + kLCalf * s12) * dq1 + (kLCalf * s12) * dq2;
            double dpy = (-s * kLHip * s0 - zloc * c0) * dq0 - s0 * dzloc;
            double dpz = (s * kLHip * c0 - zloc * s0) * dq0 + c0 * dzloc;

            double wx = gyro_b[0], wy = gyro_b[1], wz = gyro_b[2];
            double ox = wy * pz - wz * py;
            double oy = wz * px - wx * pz;
            double oz = wx * py - wy * px;

            vbx_sum += -(dpx + ox);
            vby_sum += -(dpy + oy);
            vbz_sum += -(dpz + oz);
            n_stance++;
        }

        if (n_stance > 0 && !(n_stance == 4 && max_dq < 0.08)) {
            double vbx = vbx_sum / n_stance;
            double vby = vby_sum / n_stance;
            double vbz = vbz_sum / n_stance;
            // 低通滤波抑噪
            vx_b_ = 0.7 * vx_b_ + 0.3 * vbx;
            vy_b_ = 0.7 * vy_b_ + 0.3 * vby;
            double vwx = r00 * vx_b_ + r01 * vy_b_ + r02 * vbz;
            double vwy = r10 * vx_b_ + r11 * vy_b_ + r12 * vbz;
            // 旋转到 yaw_origin 参考系
            double co = std::cos(-yaw_origin_), so = std::sin(-yaw_origin_);
            x_ += (co * vwx - so * vwy) * dt;
            y_ += (so * vwx + co * vwy) * dt;
        } else {
            vx_b_ *= 0.85;
            vy_b_ *= 0.85;
        }
    }

    double x() const { return x_; }
    double y() const { return y_; }
    double yaw() const { return yaw_rel_; }
    double vx_body() const { return vx_b_; }
    double vy_body() const { return vy_b_; }

private:
    double x_ = 0.0, y_ = 0.0, yaw_origin_ = 0.0, yaw_rel_ = 0.0;
    double vx_b_ = 0.0, vy_b_ = 0.0;
    bool origin_set_ = false;
};

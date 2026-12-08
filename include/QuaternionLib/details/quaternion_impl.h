#ifndef QUATLIB_QUATERNION_IMPL_H
#define QUATLIB_QUATERNION_IMPL_H

#include <cmath>
#include <algorithm>
#include "../quaternion.h"

namespace QuatLib {

    namespace details {
        struct OrderMeta {
            int i, j, k;      // Axis indices
            bool is_proper;   // Repeating axes
            bool is_even;     // Parity (Cyclic vs Anticyclic)
        };

        static constexpr OrderMeta META[] = {
            {0, 1, 2, true,  true},  // XYX
            {1, 2, 0, true,  true},  // YZY
            {2, 0, 1, true,  true},  // ZXZ
            {0, 2, 1, true,  false}, // XZX
            {1, 0, 2, true,  false}, // YXY
            {2, 1, 0, true,  false}, // ZYZ
            {0, 1, 2, false, true},  // XYZ
            {1, 2, 0, false, true},  // YZX
            {2, 0, 1, false, true},  // ZXY
            {0, 2, 1, false, false}, // XZY
            {1, 0, 2, false, false}, // YXZ
            {2, 1, 0, false, false}  // ZYX
        };
    }

    template<Scalar T>
    RotationMatrix<T> Quaternion<T>::to_rotation_matrix() const {
        RotationMatrix<T> result;
        result.matrix = m_quat.toRotationMatrix();
        return result;
    }

    template<Scalar T>
    EulerAngles<T> Quaternion<T>::to_eul(std::span<const EulerAngles<T>> history, std::span<const T> dts, T current_dt) const {
        const auto& m = details::META[static_cast<int>(m_order)];
        const auto R = m_quat.toRotationMatrix();
        const int i = m.i, j = m.j, k = m.k;
        const T parity = m.is_even ? T(1) : T(-1);
        EulerAngles<T> result;

        // Regular case: (a, b, c) and its twin (a + pi, b_alt, c + pi) are the same rotation.
        // Keep whichever is closer to the previous frame, unwrapped against it.
        auto pick_closest_twin = [&](T b_alt) {
            if (history.empty()) return;
            const auto& prev = history.back().angles;
            EulerAngles<T> alt;
            alt.angles << result.angles[0] + PI<T>, b_alt, result.angles[2] + PI<T>;
            for (int idx = 0; idx < 3; ++idx) {
                result.angles[idx] = Utils::unwrap(result.angles[idx], prev[idx]);
                alt.angles[idx] = Utils::unwrap(alt.angles[idx], prev[idx]);
            }
            if ((alt.angles - prev).squaredNorm() < (result.angles - prev).squaredNorm()) result = alt;
        };

        // Gimbal lock: only c + s * a is observable (gamma = c + s * alpha). Pick the point on
        // that line closest to the extrapolated (alpha, gamma); with no history, alpha = 0.
        auto solve_locked = [&](T c, T s) {
            if (history.empty()) {
                result.angles[0] = T(0);
                result.angles[2] = c;
                return;
            }
            T a_pred = Utils::extrapolate_axis<T>(history, dts, current_dt, 0);
            T g_pred = Utils::extrapolate_axis<T>(history, dts, current_dt, 2);
            c = Utils::unwrap(c, g_pred - s * a_pred); // c is only known modulo 2pi
            // argmin over alpha of (alpha - a_pred)^2 + (c + s*alpha - g_pred)^2, with s^2 = 1
            T alpha = (a_pred + s * (g_pred - c)) / T(2);
            result.angles[0] = alpha;
            result.angles[2] = c + s * alpha;
            result.angles[1] = Utils::unwrap(result.angles[1], history.back().angles[1]);
        };

        if (!m.is_proper) {
            // Tait-Bryan (e.g. ZYX): singular at beta = +/-90 deg.
            T s_beta = parity * R(i, k);
            T c_beta = std::sqrt(R(i, i) * R(i, i) + R(i, j) * R(i, j));

            if (c_beta > Constants<T>::GimbalLockTolerance) {
                result.angles[0] = std::atan2(parity * -R(j, k), R(k, k));
                result.angles[1] = std::asin(std::clamp<T>(s_beta, -1, 1));
                result.angles[2] = std::atan2(parity * -R(i, j), R(i, i));
                pick_closest_twin(PI<T> - result.angles[1]);
            } else {
                T pole_sign = (s_beta > 0) ? T(1) : T(-1);
                result.angles[1] = pole_sign * (PI<T> / 2);
                solve_locked(std::atan2(parity * R(j, i), R(j, j)), -(parity * pole_sign));
            }
        } else {
            // Proper Euler (e.g. ZXZ): singular at beta = 0 or 180 deg.
            T c_beta = R(i, i);
            T s_beta = std::sqrt(R(j, i) * R(j, i) + R(k, i) * R(k, i));

            if (s_beta > Constants<T>::GimbalLockTolerance) {
                result.angles[0] = std::atan2(R(j, i), parity * -R(k, i));
                result.angles[1] = std::acos(std::clamp<T>(c_beta, -1, 1));
                result.angles[2] = std::atan2(R(i, j), parity * R(i, k));
                pick_closest_twin(-result.angles[1]);
            } else {
                bool is_zero = (c_beta > 0);
                result.angles[1] = is_zero ? T(0) : PI<T>;
                // The locked matrix is a rotation by phi about axis i: phi = alpha + gamma at
                // beta = 0, and phi = alpha - gamma at beta = 180.
                T phi = std::atan2(parity * (is_zero ? -R(j, k) : R(j, k)), R(j, j));
                solve_locked(is_zero ? phi : -phi, is_zero ? T(-1) : T(1)); // gamma = c + s * alpha
            }
        }

        return result;
    }
}

#endif

#ifndef QUATLIB_MATH_UTILS_H
#define QUATLIB_MATH_UTILS_H

#include <cmath>
#include <concepts>
#include <numbers>
#include <span>

namespace QuatLib {

    template<typename T>
    concept Scalar = std::floating_point<T>;

    template<Scalar T>
    constexpr T PI = std::numbers::pi_v<T>;

    template<Scalar T>
    constexpr T TWO_PI = T(2) * PI<T>;

namespace Utils {

    /**
     * @brief Shifts 'val' by a whole number of turns so it lies within pi of 'ref'.
     * Example: ref = 179 deg, val = -179 deg  ->  181 deg (a +2 deg step, not -358).
     */
    template<Scalar T>
    T unwrap(T val, T ref) {
        T wraps = std::round((val - ref) / TWO_PI<T>);
        return val - wraps * TWO_PI<T>;
    }

    /**
     * @brief Predicts one axis of the next frame by linear extrapolation of the last two frames.
     *
     * With matching time steps (dts.back() is the step that produced history.back(), and
     * current_dt > 0) the velocity is scaled by current_dt / dts.back(); otherwise a uniform
     * frame rate is assumed.
     *
     * @param history    Previous Euler angles, oldest first.
     * @param dts        Time step that produced each history frame (may be empty).
     * @param current_dt Time step of the frame being predicted.
     * @param axis_index Which angle (0, 1 or 2) to predict.
     */
    template<Scalar T, typename EulerType>
    T extrapolate_axis(std::span<const EulerType> history,
                       std::span<const T> dts,
                       T current_dt,
                       int axis_index) {
        if (history.empty()) return T(0);
        T y_last = history.back().angles[axis_index];
        if (history.size() == 1) return y_last;

        T y_prev = history[history.size() - 2].angles[axis_index];
        T delta = unwrap(y_last, y_prev) - y_prev;

        if (dts.size() >= history.size() && current_dt > 0 && dts.back() > T(1e-6)) {
            return y_last + delta / dts.back() * current_dt;
        }
        return y_last + delta;
    }

} // namespace Utils
} // namespace QuatLib

#endif // QUATLIB_MATH_UTILS_H

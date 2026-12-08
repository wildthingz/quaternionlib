#ifndef QUATLIB_QUATERNION_H
#define QUATLIB_QUATERNION_H

#include <limits>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <Eigen/Dense>
#include "math_utils.h"

namespace QuatLib {

    template<Scalar T>
    struct Constants {
        static constexpr T GimbalLockTolerance = std::is_same_v<T, float> ? static_cast<T>(1e-4) : static_cast<T>(1e-6);
    };

    enum class RotationOrder {
        XYX, YZY, ZXZ, XZX, YXY, ZYZ, // Proper Euler
        XYZ, YZX, ZXY, XZY, YXZ, ZYX  // Tait-Bryan
    };

    template<Scalar T>
    struct EulerAngles {
        // Intrinsic angles in radians, in the order the axes are named:
        // for ZYX, [0] = Z (yaw), [1] = Y (pitch), [2] = X (roll).
        Eigen::Matrix<T, 3, 1> angles;
    };

    template<Scalar T>
    struct RotationMatrix {
        Eigen::Matrix<T, 3, 3> matrix;
    };

    template<Scalar T>
    class Quaternion {
    public:
        using Quat = Eigen::Quaternion<T>;

        /// @throws std::invalid_argument if q has a NaN/inf coefficient or zero norm.
        Quaternion(const Quat& q, RotationOrder order)
            : m_quat(normalized_or_throw(q)), m_order(order) {}

        /**
         * @brief Continuity-aware conversion to Euler angles.
         * @param history    Previous outputs, oldest first. Empty = plain stateless conversion.
         * @param dts        (Optional) Time step that produced each history frame.
         * @param current_dt (Optional) Time step of this frame.
         */
        EulerAngles<T> to_eul(std::span<const EulerAngles<T>> history,
                              std::span<const T> dts = {},
                              T current_dt = T(0)) const;

        RotationMatrix<T> to_rotation_matrix() const;

    private:
        static Quat normalized_or_throw(const Quat& q) {
            if (!q.coeffs().allFinite())
                throw std::invalid_argument("quaternion contains NaN or infinity");
            if (q.norm() < std::numeric_limits<T>::epsilon())
                throw std::invalid_argument("quaternion has zero length");
            return q.normalized();
        }

        Quat m_quat;
        RotationOrder m_order;
    };

} // namespace QuatLib

#include "details/quaternion_impl.h"

#endif // QUATLIB_QUATERNION_H

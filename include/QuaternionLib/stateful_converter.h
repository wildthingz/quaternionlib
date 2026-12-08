#ifndef QUATLIB_STATEFUL_CONVERTER_H
#define QUATLIB_STATEFUL_CONVERTER_H

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include "quaternion.h"

namespace QuatLib {

    template<Scalar T>
    class StatefulConverter {
    public:
        using Quat = Eigen::Quaternion<T>;
        using Angles = EulerAngles<T>;

        /**
         * @param order        Euler rotation order of the output.
         * @param history_size Frames kept for extrapolation. The predictor is linear and
         *                     uses the last two, so 2 (the minimum) is enough.
         * @throws std::invalid_argument if history_size < 2.
         */
        explicit StatefulConverter(RotationOrder order, size_t history_size = 2)
            : m_order(order), m_max_history(history_size) {
            if (history_size < 2)
                throw std::invalid_argument("history_size must be at least 2");
            m_history_buffer.reserve(m_max_history);
            m_dt_buffer.reserve(m_max_history);
        }

        /**
         * @brief Converts one frame. Call once per frame, in time order.
         * @param q  Orientation; normalized internally.
         * @param dt Time since the previous update (any unit, used consistently). Default 1 = "one frame".
         * @throws std::invalid_argument for a NaN/inf/zero quaternion or a negative/non-finite dt.
         */
        Angles update(const Quat& q, T dt = T(1)) {
            if (!std::isfinite(dt) || dt < 0)
                throw std::invalid_argument("dt must be finite and >= 0");
            Angles result = Quaternion<T>(q, m_order).to_eul(m_history_buffer, m_dt_buffer, dt);
            update_history(result, dt);
            return result;
        }

        void reset() {
            m_history_buffer.clear();
            m_dt_buffer.clear();
        }

        void set_order(RotationOrder new_order) {
            if (m_order != new_order) {
                m_order = new_order;
                reset();
            }
        }

    private:
        RotationOrder m_order;
        size_t m_max_history;

        // Parallel buffers, oldest first: m_dt_buffer[i] is the step that produced m_history_buffer[i].
        std::vector<Angles> m_history_buffer;
        std::vector<T> m_dt_buffer;

        void update_history(const Angles& new_angles, T new_dt) {
            if (m_history_buffer.size() >= m_max_history) {
                // Slide the window in place so the buffers stay contiguous for std::span.
                std::rotate(m_history_buffer.begin(), m_history_buffer.begin() + 1, m_history_buffer.end());
                std::rotate(m_dt_buffer.begin(), m_dt_buffer.begin() + 1, m_dt_buffer.end());
                m_history_buffer.back() = new_angles;
                m_dt_buffer.back() = new_dt;
            } else {
                m_history_buffer.push_back(new_angles);
                m_dt_buffer.push_back(new_dt);
            }
        }
    };

}

#endif // QUATLIB_STATEFUL_CONVERTER_H

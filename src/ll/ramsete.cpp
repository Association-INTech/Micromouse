#include "ratatech/ll/ramsete.hpp"
#include "ratatech/hl/trajectory_state_vector.hpp"
#include "ratatech/ll/matrix.hpp"
#include <numbers>

namespace ratatech::ll {

std::pair<float, float> Ramsete::update(hl::TrajectoryStateVector trajectory_state,
                                        ll::Matrix<4, 1> estimated_state) {
    // estimated state
    auto [x, y, theta, _] = estimated_state.data();
    auto [c, s] = cos_sin(theta).data();

    // desired state
    float x_d{trajectory_state.x};
    float y_d{trajectory_state.y};
    float theta_d{trajectory_state.theta};
    float v_d{trajectory_state.v};
    float omega_d{trajectory_state.omega};

    // errors in the world
    float e_x_world{x_d - x};
    float e_y_world{y_d - y};

    // errors in the robot's referencial
    float e_x = c * e_x_world + s * e_y_world;
    float e_y = -s * e_x_world + c * e_y_world;
    // wraps between [-pi, +pi]
    float e_theta = std::remainder(theta_d - theta, 2.0f * std::numbers::pi_v<float>);

    auto [ce, se] = cos_sin(e_theta).data();
    // in fp32, sinc(x) = 1 when x < 1e-4
    float sinc_e{std::abs(e_theta) < 1e-4f ? 1.0f : se / e_theta};

    float k{2.0f * zeta_ * std::sqrt(omega_d * omega_d + b_ * v_d * v_d)};
    float target_v{v_d * ce + k * e_x};
    float target_omega{omega_d + k * e_theta + (b_ * v_d * e_y * sinc_e)};

    return {target_v, target_omega};
}

} // namespace ratatech::ll

#include "ratatech/ll/ekf.hpp"
#include "ratatech/ll/matrix.hpp"
#include <cmath>

namespace ratatech::ll {

void EKF::predict(float speed, float omega, float dt) {
    Matrix<2, 1> u{speed, omega};

    auto [x, y, theta, bias]{X_.data()};

    float c{std::cos(theta)};
    float s{std::sin(theta)};

    X_ = {
        x + speed * dt * c,
        y + speed * dt * s,
        theta + (omega - bias) * dt,
        bias,
    };

    Matrix<4, 4> F{
        {1, 0, -speed * dt * s, 0},
        {0, 1, speed * dt * c, 0},
        {0, 0, 1, -dt},
        {0, 0, 0, 1},
    };

    Matrix<4, 2> G{
        {dt * c, 0},
        {dt * s, 0},
        {0, dt},
        {0, 0},
    };

    constexpr float std_speed{0.0f}, std_omega{0.0f};
    auto Q = G.matmul(diag({std_speed * std_speed, std_omega * std_omega})).matmul_transposed(G);

    P_ = F.matmul(P_).matmul_transposed(F) + Q;
}

void EKF::update(float sensor_reading, const Matrix<2, 1> &local_sensor_pos, float sensor_angle,
                 const Matrix<2, 1> &wall_A, const Matrix<2, 1> &wall_B) {
    // I know I should use the sensor reading directly
    // but I am not sure of the law to use
    // right now I think z = k cos(alpha) / d²
    // with k a constant and alpha the incidence angle

    // anyways for now we will just use distance directly

    /******* Compute h and H *******/

    auto cross2 = [](const Matrix<2, 1> &A, const Matrix<2, 1> &B) {
        return A[0] * B[1] - A[1] * B[0];
    };

    auto [x, y, theta, _] = X_.data();
    auto [c, s] = cos_sin(theta).data();

    // direction vector of the sensor ray
    auto u{cos_sin(sensor_angle + theta)};
    Matrix<2, 1> robot_pos{x, y};
    Matrix<2, 1> sensor_pos{
        c * local_sensor_pos[0] - s * local_sensor_pos[1],
        s * local_sensor_pos[0] + c * local_sensor_pos[1],
    };
    sensor_pos += robot_pos;

    auto wall{wall_B - wall_A};
    auto sensor_to_A{wall_A - sensor_pos};

    float N{cross2(sensor_to_A, wall)}; // nominator
    float D{cross2(u, wall)};           // denominator

    // theta derivatives
    float dN_dtheta{-cross2(
        {
            -s * local_sensor_pos[0] - c * local_sensor_pos[1],
            c * local_sensor_pos[0] - s * local_sensor_pos[1],
        },
        wall)};
    float dD_dtheta{-u.transposed_matmul(wall).item()};

    if (std::abs(D) < 1e-9)
        return;

    // lerp factor between A and B
    float lambda{cross2(sensor_to_A, u) / D};
    float h{N / D}; // estimated distance

    if (h < 0.0f || lambda < 0.0f || lambda > 1.0f)
        return;

    Matrix<1, 4> H{
        -wall[1] / D,
        wall[0] / D,
        (dN_dtheta * D - N * dD_dtheta) / (D * D),
        0.0f,
    };

    /******* Apply the EKF update *******/

    // variance of the measure
    static constexpr float R{0.1f};
    static constexpr auto I = eye<4>();

    float y_hat{sensor_reading - h};
    auto S = H.matmul(P_).matmul_transposed(H).item() + R;
    auto K = P_.matmul_transposed(H);
    K /= S; // here S is a scalar so its inverse is just 1/S

    X_ += K * y_hat;
    P_ = (I - K.matmul(H)).matmul(P_);
}

} // namespace ratatech::ll

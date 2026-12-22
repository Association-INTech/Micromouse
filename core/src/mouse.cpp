#include "ratatech/mouse.hpp"

namespace ratatech {

void Mouse::update() {
    // pseudocode
    //
    // t = time()
    // ideal_target = trajectory(t)
    // target = ramsete(cur_state, ideal_target)
    // setpoint = kinematics(target)
    //
    // process_variable = kalman(encoders_data, imu_data, lidar_data)
    //
    // pwms = PID(setpoint, process_variable)
    // apply_pwms(pwms)
}

} // namespace ratatech

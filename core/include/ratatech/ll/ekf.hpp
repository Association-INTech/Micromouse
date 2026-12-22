#include "ratatech/ll/matrix.hpp"

namespace ratatech::ll {

class EKF {
    Matrix<4, 4> P_;
    Matrix<4, 1> X_;

  public:
    explicit EKF() : P_{}, X_{} {}

    void predict(float speed, float omega, float dt);

    void update(float sensor_reading, const Matrix<2, 1> &sensor_pos,
                float sensor_angle, const Matrix<2, 1> &wall_A,
                const Matrix<2, 1> &wall_B);
    // prediction
    // F(x, u), f(x, u)
    // Q(?), (maybe G(?))
    //
    // update
    // H(x) (jacobienne de h(x) qui
    // n'est jamais utlisé en vrai)
};

} // namespace ratatech::ll

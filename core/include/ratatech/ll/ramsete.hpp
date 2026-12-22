#include "ratatech/hl/trajectory_state_vector.hpp"
#include "ratatech/ll/matrix.hpp"
namespace ratatech::ll {

class Ramsete {
  public:
    explicit Ramsete(float b, float zeta) : b_{b}, zeta_{zeta} {};

    std::pair<float, float> update(hl::TrajectoryStateVector trajectory_state,
                                   ll::Matrix<4, 1> estimated_state);

  private:
    float b_, zeta_;
};

} // namespace ratatech::ll

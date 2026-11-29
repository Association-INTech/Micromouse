#pragma once

#include "ratatech/hl/graph.hpp"
#include "ratatech/hl/maze.hpp"
#include "ratatech/hl/state_vector.hpp"
#include "ratatech/hl/trajectory.hpp"

namespace ratatech {

class Mouse {
  public:
    explicit Mouse();

    void start();
    void update();

  private:
    static constexpr int rank{1};

    hl::Maze maze_;
    hl::Graph<rank> graph_;
    hl::Trajectory<rank> trajectory_;
};

} // namespace ratatech

add_library(core STATIC
    src/mouse.cpp
    src/ll/motor_pid.cpp
    src/ll/ekf.cpp
    src/ll/ramsete.cpp
    src/hl/maze.cpp
    src/hl/curve_rank1.cpp
)
target_include_directories(core PUBLIC include)
target_compile_features(core PUBLIC cxx_std_23)
target_compile_options(core PRIVATE -Wall -Wextra -Wpedantic)

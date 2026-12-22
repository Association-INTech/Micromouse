# TODO

## High Level

- [x] basic Maze class with add_wall and get_wall functions
- [x] very basic Coord\<Rank\>, Node\<Rank\> and Edge\<Rank\>
- [x] an abstract Graph\<Rank\> with neighbors and shortest_path functions
- [x] Curve<Rank> class that abstracts away a variant of some possible types of curves
- [x] CurveStraight for Rank=1
- [x] Trajectory<Rank> class that merges multiple curves after another
- [ ] add shortcuts for Rank=1
- [ ] CurveCircle and CurveStraight with no stop for Rank=2
- [ ] add shortcuts for Rank=2 straight lines
- [ ] Curve<3>
- [ ] add shortcuts for Rank=3 straight lines
- [ ] add shortcuts for Rank=3 diagonals

## Low Level

- [ ] MCU peripherals configuration for motors, encoders, LEDs etc
- [ ] command line interface to interact with the MCU via USB CDC
- [ ] motor PID controller
- [x] Ramsete controller
- [ ] tune Ramsete
- [ ] IR sensors full hardware implementation
- [ ] wall detection and maze building for the first run
- [ ] add a wall detection counter to avoid noisy wall detection
- [ ] use IR sensors to estimate state error
- [x] EKF to merge IR sensors, encoders and IMU
- [ ] fill EKF variables and default initialization
- [ ] sensors position and angle
- [ ] improve the law of the sensors

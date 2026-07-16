# slam-algorithms

A collection of SLAM implementations, built to understand the algorithms by
implementing and debugging them, not just using them.

## Contents

- [`cartographer_reinvented/`](cartographer_reinvented/) — a from-scratch 2D
  SLAM system (ROS2) combining a Hector-SLAM-style scan-to-map matcher with a
  submap + pose-graph back-end (graph-based SLAM). See
  [`cartographer_reinvented/DEBUGGING_JOURNEY.md`](cartographer_reinvented/DEBUGGING_JOURNEY.md)
  for the full design writeup, the bugs found along the way, and measured
  results (0.30m / 0.39° pose error vs. ground truth, down from 22.5m for raw
  odometry and 1.36m for IMU+encoder fusion alone).

More implementations (visual SLAM, 3D SLAM) will land here as separate
top-level directories as they're built.

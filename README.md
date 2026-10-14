# Intelligent-Robotics

Each robot uses one front-facing Webots Lidar with a 100-degree field of view
and 51 distance samples. The Lidar is mounted just beyond the chassis to avoid
detecting the robot itself. The controller reads the Lidar's ROS `LaserScan`
directly and uses its per-sample angle metadata to steer toward a detected
neighbour. Wide scan clusters, such as the arena wall, are treated as obstacles
rather than neighbours. The robots follow compact returns in range and
gradually slow and steer away when getting too close.
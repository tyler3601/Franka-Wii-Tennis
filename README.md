# ME450 Embedded Systems Homework 3, Part 2 (Group 6)
Author: Eric Yang, Osman Mansurov, Jonathan Wu, Tyler Moran

This package abstracts the lower-level ROS API away and makes motion planning easier.


### YOLO Setup

From the ROS 2 workspace root (`ws/`):

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Install Ultralytics:

```bash
PREFIX=$(ros2 pkg prefix wii)
PYTHONUSERBASE=$PREFIX python3 -m pip install --user --break-system-packages "ultralytics==8.4.216"
```

## Quickstart
1. Use `ros2 launch ${motion_planning} ${pickplace.xml}` to start the simulation
2. Use `ros2 service call /pick std_srvs/srv/Empty "{}"` to place a brick

3. Here is a video of the robot moving an object past an obstacle in simulation. 

   [Screencast From 2026-11-10 03-24-47.webm](https://github.com/user-attachments/assets/55770561-b690-4d5e-ab28-07258e09d328)


4. Here is a video of the robot moving an object past an obstacle in the real world. 

   https://github.com/user-attachments/assets/7379f6b3-fc74-4a3f-a026-75bdca034bf0

   





   

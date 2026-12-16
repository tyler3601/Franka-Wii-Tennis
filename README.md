# Franka Plays Wii Tennis

Our team built a ROS 2 system that uses a camera to watch Wii Tennis and a Franka robotic arm to swing in response to the game.

[![Franka arm swinging in front of the Wii Tennis display](preview.gif)](franka-wii-tennis.mp4?raw=true)

[Watch the full-resolution demo (MP4)](franka-wii-tennis.mp4?raw=true)

## From camera to swing

The camera observes the game display. The vision system interprets the action on screen, the swing logic decides when to respond, and the controller moves the arm. We separated these steps into ROS 2 nodes so we could test perception without running the robot.

## My contribution

I worked on image detection for single-player and two-player games. I used template matching to recognize the win screen and adjusted the detection logic for two-player mode, where the screen layout differs.

## Team

Eric Yang, Osman Mansurov, Jonathan Wu, and Tyler Moran · Northwestern University · ME 450 Embedded Systems in Robotics

This showcase includes the demonstration only. The team’s course repository remains private.

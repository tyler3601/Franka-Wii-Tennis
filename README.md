# ME450 Embedded Systems Final Project: Wii Tennis (Group 6)
Authors: Eric Yang, Osman Mansurov, Jonathan Wu, Tyler Moran

## Project Overview


## Quickstart Guide
Run `ros2 launch wii camera.launch.xml` to launch the camera detection and computer vision subsystem, and
`ros2 launch wii wii.launch.xml` to launch the whole system. `wii.launch.xml` includes `camera.launch.xml` and also runs the sinwg logic and swing controller nodes.
For a two player game, add the parameter `two_player:=true` when launching `wii.launch.xml`

## Video Demos


## Detailed Setup

### Camera Calibration

### Dolphin Setup
This repository assumes that you have the Dolphin emulator set up with your Wii Sports ROM file. 
See installation instructions here: https://wiki.dolphin-emu.org/index.php?title=Installing_Dolphin

### Pipe Setup
- In order to properly configure the pipe system, start by opening Dolphin and navigating to the user folder by clicking File -> Open User Folder (take note of the location of this directory)
- In this directory, create a directory called `Pipes` and run `mkfifo pipe1` in that directory.
- Then, navigate up two levels to Dolphin's `config/dolphin-emu` folder and copy-paste the `WiimoteNew.ini` file into the folder (replacing the previous file)
- Store the file path of your Dolphin user folder in the INSERTHERE.yaml file
- The pipe system should now be properly configured!

### Check Frame Rate
Run `ros2 topic hz /game_state` to see the publishing rate of game state frames.

### Start the Game!


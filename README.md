# ME450 Embedded Systems Final Project: Wii Tennis (Group 6)
Authors: Eric Yang, Osman Mansurov, Jonathan Wu, Tyler Moran

## Project Overview
This project runs 

## Quickstart Guide
Run `ros2 launch wii camera.launch.xml` to launch the camera detection and computer vision subsystem, and
`ros2 launch wii wii.launch.xml` to launch the whole system. `wii.launch.xml` includes `camera.launch.xml` and also runs the swing logic and swing controller nodes.
For a two player game, add the parameter `2_player:=true` when launching `wii.launch.xml`

## Video Demos



## Detailed Setup

### Camera Calibration
When launching `wii.launch.xml` or `camera.launch.xml` you will need to start by calibrating the camera (in this context, registering the screen in the ScreenProjector node) before /game_state starts getting published. To calibrate the camera, view the /debug topic in rqt_image_viewer and try to capture the entire screen in the frame of the camera. Note that the camera more consistently calibrates when the screen is bright relative to its environment (we used https://blankwhitescreen.com/ for calibration). Once the calibration is complete, the new_image and game_state topics will start getting published, and that means you're good to go!

### Dolphin Setup
This repository assumes that you have the Dolphin emulator set up with your Wii Sports ROM file. 
See installation instructions here: https://wiki.dolphin-emu.org/index.php?title=Installing_Dolphin

### Pipe Setup
- In order to properly configure the pipe system, start by opening Dolphin and navigating to the user folder by clicking File -> Open User Folder (take note of the location of this directory)
- In this directory, create a directory called `Pipes` and run `mkfifo pipe1` in that directory.
- Then, navigate up two levels to Dolphin's `config/dolphin-emu` folder and copy-paste the `WiimoteNew.ini` file into the folder (replacing the previous file)
- Store the file path of your Dolphin user folder and pass it in as the dolphin_path argument when launching `wii.launch.xml`
- The pipe system should now be properly configured!

### Check Frame Rate
Run `ros2 topic hz /game_state` to see the publishing rate of game state frames. Ideally, this topic should be running at around 30 hz for optimal response times.

### Start the Game!
That completes the setup!
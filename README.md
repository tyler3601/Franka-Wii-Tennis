# ME450 Embedded Systems Final Project: Wii Tennis (Group 6)
Authors: Eric Yang, Osman Mansurov, Jonathan Wu, Tyler Moran

## Project Overview
This project runs 

## Quickstart Guide
Run `ros2 launch wii camera.launch.xml` to launch the camera detection and computer vision subsystem, and
`ros2 launch wii wii.launch.xml` to launch the whole system. `wii.launch.xml` includes `camera.launch.xml` and also runs the swing logic and swing controller nodes.
For a two player game, add the parameter `2_player:=true` when launching `wii.launch.xml`

## Video Demos
Two Player Clip

https://private-user-images.githubusercontent.com/56943398/739435536-8f4ea7d0-e5a9-4b49-a9c7-ffc839c5b3a0.mov?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3OTcwNTE4NTgsIm5iZiI6MTc5NzA1MTU1OCwicGF0aCI6Ii81Njk0MzM5OC83Mzk0MzU1MzYtOGY0ZWE3ZDAtZTVhOS00YjQ5LWE5YzctZmZjODM5YzViM2EwLm1vdj9YLUFtei1BbGdvcml0aG09QVdTNC1ITUFDLVNIQTI1NiZYLUFtei1DcmVkZW50aWFsPUFLSUFWQ09EWUxTQTUzUFFLNFpBJTJGMjAyNjEyMTIlMkZ1cy1lYXN0LTElMkZzMyUyRmF3czRfcmVxdWVzdCZYLUFtei1EYXRlPTIwMjYxMjEyVDA0NTkxOFomWC1BbXotRXhwaXJlcz0zMDAmWC1BbXotU2lnbmF0dXJlPWI2MjYxMjdjNmRhM2NiYTFhNGM0YzU1NzI1YmQ0MGY4Y2M5MDQwMzVmMTg4NWEzMGM0ZWFkMTg0YzI2ODkzOWYmWC1BbXotU2lnbmVkSGVhZGVycz1ob3N0JnJlc3BvbnNlLWNvbnRlbnQtdHlwZT12aWRlbyUyRnF1aWNrdGltZSJ9.DG55zAynL3AZxvwLXcfDvUv6LzP48456z9DeY4799uw

Single Player Clip

https://private-user-images.githubusercontent.com/56943398/739447283-e5f17714-dec7-4605-9f3a-d28059f6399a.mov?jwt=eyJ0eXAiOiJKV1QiLCJhbGciOiJIUzI1NiJ9.eyJpc3MiOiJnaXRodWIuY29tIiwiYXVkIjoicmF3LmdpdGh1YnVzZXJjb250ZW50LmNvbSIsImtleSI6ImtleTUiLCJleHAiOjE3OTcwNTM0ODksIm5iZiI6MTc5NzA1MzE4OSwicGF0aCI6Ii81Njk0MzM5OC83Mzk0NDcyODMtZTVmMTc3MTQtZGVjNy00NjA1LTlmM2EtZDI4MDU5ZjYzOTlhLm1vdj9YLUFtei1BbGdvcml0aG09QVdTNC1ITUFDLVNIQTI1NiZYLUFtei1DcmVkZW50aWFsPUFLSUFWQ09EWUxTQTUzUFFLNFpBJTJGMjAyNjEyMTIlMkZ1cy1lYXN0LTElMkZzMyUyRmF3czRfcmVxdWVzdCZYLUFtei1EYXRlPTIwMjYxMjEyVDA1MjYyOVomWC1BbXotRXhwaXJlcz0zMDAmWC1BbXotU2lnbmF0dXJlPTQ0MDEwYTU4MzJlOTM0ZTU0ODE2ODVhNDZlMmIxYzdlMjI5OTk1ZWZhMmMzNGU2Mzg4ODJjNzhhODkxMWY2ZTkmWC1BbXotU2lnbmVkSGVhZGVycz1ob3N0JnJlc3BvbnNlLWNvbnRlbnQtdHlwZT12aWRlbyUyRnF1aWNrdGltZSJ9.qxl7K4k8jhQWvA_sxksjuvEwaCwWYvlMbWTNBynMYus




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

## Nodes and System Architecture
- ScreenProjector node: projects the 3D screen capture to a 2D image, published on the /image topic
- ImageDetection node: determines the position of the ball, back player, and detects if a replay of the previous play is currently being displayed (this also means that it can detect when it's time to serve). This information is published on the /game_state topic using the GameState message type
- SwingLogic node: determines when to swing and what type of swing to make based on the information being published to /game_state. These swings are published on the /swing topic using the SwingType message definition
- SwingController node: based on the swing type, send the Franka a plan to execute using our MoveIt interface

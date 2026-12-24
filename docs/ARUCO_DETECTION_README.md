# camera/aruco_detection.py

Checks whether markers 10 and 11 are seen. No robot moves.

## Before you run
Start the camera:
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```

## Command
```bash
python3 camera/aruco_detection.py
```
Stop with **Ctrl+C**. A window shows the camera image with the markers drawn on it.

## Output
For each frame: marker ID and its centre in pixels.

## Things to know
- Use it first when another script cannot find the marker.
- It gives no distances. It needs only the colour image.
- The window says `Waiting for marker 11` if only marker 10 is on the stand. That is fine for the present task.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).

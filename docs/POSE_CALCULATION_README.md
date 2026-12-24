# camera/pose_calculation.py

Measures where markers 10 and 11 are, in the camera frame. No robot moves.

## Before you run
Start the camera:
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```

## Command
```bash
python3 camera/pose_calculation.py
```
Stop with **Ctrl+C**. A window shows the camera image with the markers drawn on it.

## Output
Every 30 frames (`REPORT_FRAMES`): x, y, z in metres, the noise in mm, how often each marker was seen, and the gap between the two when both are visible.

## Things to know
- Positions come from the marker size, so `MARKER_SIZE` at the top (0.060 m, the black square's side) must match your print.
- Only markers 10 (left) and 11 (right), dictionary `DICT_4X4_50`, are used.
- Camera frame: x right, y down, z away from the camera.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).

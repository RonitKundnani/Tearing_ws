# camera/xyz_distance.py

Same as `pose_calculation.py`, plus the X, Y and Z distance from the left marker to the right one. No robot moves.

## Before you run
Start the camera:
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=1280x720x30 depth_module.depth_profile:=848x480x30
```

## Command
```bash
python3 camera/xyz_distance.py
```
Stop with **Ctrl+C**. A window shows the camera image with the markers drawn on it.

## Output
Every 30 frames: the position of each marker, the gap, and the X, Y and Z distances in mm with their direction. The distances need **both** markers in view.

## Things to know
- Positions come from the marker size, so `MARKER_SIZE` at the top (0.060 m, the black square's side) must match your print.
- Only markers 10 (left) and 11 (right), dictionary `DICT_4X4_50`, are used.
- Camera frame: x right, y down, z away from the camera.

---
Run commands from `~/tearing_ws`. All scripts: [README](../README.md).

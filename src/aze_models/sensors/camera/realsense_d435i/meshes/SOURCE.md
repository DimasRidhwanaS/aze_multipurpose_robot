# realsense_d435i.stl

- **Source:** `realsense2_description/meshes/d435.dae` from [IntelRealSense/realsense-ros](https://github.com/IntelRealSense/realsense-ros) (branch `ros2-master`)
- **License:** Apache-2.0 (Intel Corporation)
- **Changes:** converted to STL, units in metres, simplified (vertex clustering, 0.8 mm grid) to keep the repo small. Placed in `camera_link` using Intel's own visual origin from `_d435.urdf.xacro` (xyz 0.0043 -0.0175 0, rpy pi/2 0 pi/2). The D435i body is the same as the D435.
- **Made with:** `tools/sensor_meshes.py` (kept outside this repo).

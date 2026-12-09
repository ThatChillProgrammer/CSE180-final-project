# CSE180 Warehouse Search

This ROS 2 Jazzy workspace contains `search` (C++) and `detector` (Python). The included MRTP packages are from Stefano Carpin's public repository at commit `09aee3e8aa8a173be27c7b4fbefd00c095826f96`. See [MRTP](https://github.com/stefanocarpin/MRTP). You can build this copy or copy the two new package directories into the `src/` of your existing lab workspace. Keep its working ROS and Gazebo setup.

## 1. Build in the same environment as your other CSE180 labs

In the Jazzy class container, go to the directory with `src/`. On macOS, run these commands **inside** the ROS container and use your existing noVNC desktop for Gazebo and RViz.

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix nav2_minimal_tb4_sim
ros2 pkg prefix nav2_bringup
ros2 pkg prefix vision_msgs
ros2 pkg prefix cv_bridge
```

If those packages are missing, install them with your usual container or system package manager. On Ubuntu 24.04 with the ROS Jazzy apt repository configured, the package names are `ros-jazzy-nav2-minimal-tb4-sim`, `ros-jazzy-nav2-bringup`, `ros-jazzy-vision-msgs`, and `ros-jazzy-cv-bridge`. The standard setup also needs `ros-jazzy-ros-gz`, `ros-jazzy-launch-xml`, `ros-jazzy-teleop-twist-keyboard` and `colcon`.

```bash
/usr/bin/python3 -m venv --system-site-packages .warehouse-venv
source .warehouse-venv/bin/activate
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
python -m pip install --upgrade 'numpy<2' 'setuptools>=77.0.3,<80' typing_extensions ultralytics
python -c 'from typing_extensions import Format; from ultralytics import YOLO; print("YOLO import OK")'
python "$(command -v colcon)" build --base-paths src --symlink-install --packages-up-to search gazeboenvs
source install/setup.bash
```

The venv uses the system Python ABI so it can import the distro's ROS packages. The NumPy bound keeps compatibility with Jazzy builds of `cv_bridge` compiled against NumPy 1. Putting the venv first in `PYTHONPATH` lets PyTorch import the newer `typing_extensions`. The `setuptools` range satisfies PyTorch’s minimum and keeps `colcon --symlink-install` working. The detector downloads `yolo11n.pt` on first use if it is missing. To prepare the weights before the demo, run this once while online.

```bash
python -c 'from ultralytics import YOLO; YOLO("yolo11n.pt")'
```

## 2. Start the warehouse and inspect the live topics

Launch this in terminal 1. Use the same ROS domain in each new terminal and source the workspace before using its packages.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True use_sim_time:=true
```

In terminal 2, inspect the running system. Use a free-space/open-door view when checking for an out-of-range pixel. `--no-arr` hides the pixel payload but retains the image headers. Use the final command to observe a payload. A surface such as a far wall still produces a valid depth.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic list -t
ros2 topic echo /rgbd_camera/image --once --no-arr --qos-reliability best_effort
ros2 topic echo /rgbd_camera/depth_image --once --no-arr --qos-reliability best_effort
ros2 topic echo /rgbd_camera/camera_info --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo base_footprint oakd_rgb_camera_optical_frame --ros-args -p use_sim_time:=true
ros2 action list -t
gz model --list
ros2 topic echo /rgbd_camera/depth_image --once --qos-reliability best_effort
```

The source-derived default positions are Standing `(1, -1, 0)` and Walking `(-12, 15, 0)`. Verify them in the Gazebo Entity Tree and Pose component or look them up in `$(ros2 pkg prefix --share nav2_minimal_tb4_sim)/worlds/warehouse.sdf`. AMCL is configured for the default spawn pose `(2.12, -21.30, 1.57 rad)`. If the map transform is missing, use RViz **2D Pose Estimate** at the actual robot position and orientation.

### Load a different Gazebo world or Nav2 map

Stop the current search and Gazebo launches with **Ctrl+C**. If your new file is an SDF world, copy it from your WSL shell into the container. Replace the example filename with your own.

```bash
sudo docker cp ./new_warehouse.sdf cse180-mrtp:/MRTP/new_warehouse.sdf
```

Inside the container, from the workspace where you ran the build, source the environment and launch the new world:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py \
  use_rviz:=True use_sim_time:=true \
  world:=/MRTP/new_warehouse.sdf
```

If the new SDF only moves or adds people in the same warehouse layout, the default Nav2 map and search waypoints still apply. Start the search as usual in terminal 2.

If the building layout changes, copy the matching Nav2 map YAML and the image it references into the container together. For example, if both are in a local folder named `maps`, run this from WSL:

```bash
sudo docker cp ./maps cse180-mrtp:/MRTP/
```

Then use the container path to the YAML with `map:=`. When you only need to change the Nav2 map, omit `world:=`.

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py \
  use_rviz:=True use_sim_time:=true \
  world:=/MRTP/new_warehouse.sdf \
  map:=/MRTP/maps/new_warehouse.yaml
```

For a different layout or robot spawn, check the robot’s localization in RViz and use **2D Pose Estimate** if needed. Update the search waypoints for a different layout.

## 3. Teleop and measure the detector

In terminal 2, keep the simulation running and start the detector and projection with navigation disabled.

```bash
source /opt/ros/jazzy/setup.bash
source .warehouse-venv/bin/activate
source install/setup.bash
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
ros2 launch search warehouse_search.launch.xml navigate:=false
```

In terminal 3, run teleop. Check the type of `/cmd_vel` first. Use `stamped:=true` when the installed setup uses `TwistStamped`. The referenced TB4 bridge uses `Twist` and the default.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic type /cmd_vel
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true
```

Use another terminal for `ros2 topic echo /search/detections --field detections`. Face one person from far away and approach in steps. At each stop, observe 10 messages, including empty arrays. Record the largest horizontal separation with at least 8 detections out of 10 frames. Compute separation in meters from the robot and person Gazebo XY poses using Euclidean distance. Record the model, threshold, model pose and frame counts at each stop. If the measured range is shorter than 5 m, add waypoints to the gaps in `src/search/src/waypoints.hpp` and update the report map using an RViz screenshot of `/search/waypoints`.

## 4. Run the autonomous mission

Stop teleop and the manual-mode launch. Restart the simulation at its default pose for a fresh default-world test. In terminal 2, activate the detector environment and launch the search:

```bash
source /opt/ros/jazzy/setup.bash
source .warehouse-venv/bin/activate
source install/setup.bash
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
ros2 launch search warehouse_search.launch.xml
```

In RViz, use Fixed Frame `map` and add MarkerArray displays for `/search/markers` and `/search/waypoints`. Set their Durability Policy to **Transient Local** if adding the displays after startup. The node counts distinct frames, displays tracks with at least two hits, returns to its captured starting pose and prints the final map estimates and counts in the terminal. It remains running to keep the final markers available. A 36-stop route with full spins takes several minutes in simulation time and can take longer when Gazebo runs below real time.

A warning about alignment means the detection, depth and camera calibration should be checked together. With a class image that uses different topic names, pass `image_topic:=...`, `depth_topic:=...`, and `info_topic:=...` to the launch. If a bridge labels physically aligned RGB-D data using the wrong frame ID, verify alignment, then provide the real TF optical frame with `optical_frame_override:=oakd_rgb_camera_optical_frame`. If inference falls behind the depth/TF buffer, try `max_fps:=2.0` or a faster device. Start both nodes again after resetting the simulation clock.

## 5. Fill in the test results before submitting

1. Pair the two estimates to the two known models and compute XY error as `hypot(x_est - x_true, y_est - y_true)`. Record the number of detections supporting each estimate and check the 0.5 m target.
2. Use Gazebo's resource spawner to add people at fresh positions. Put one partly behind a shelf and one in a weakly viewed pocket. Record one observed failure, such as the person being missed or the median landing on a foreground shelf, and use the RViz/terminal output to check its cause.
3. Edit `Warehouse_Report.tex` with the live values and run `pdflatex Warehouse_Report.tex` from this directory. Submit the completed two-page report and the workspace ZIP. Zip the workspace sources and assets after any fixes. Generated `build/`, `install/`, `log/`, and the Python virtual environment are recreated by the setup steps.

The waypoint figure uses the Nav2 Jazzy warehouse occupancy map. Its connecting lines show a static-map route estimate. Nav2 computes the actual path for each leg using the live costmaps.

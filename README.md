# CSE180 Warehouse Search

A TurtleBot 4 searches a Gazebo warehouse, detects people with YOLO11n, and estimates their positions in the ROS 2 `map` frame. Nav2 handles motion and obstacle avoidance. The project contains a Python detector and a C++ search node. The search has no preset person count or target coordinates.

![Planned warehouse waypoints](warehouse-waypoints.png)

## 1. Start the Docker environment

These commands use Windows WSL and the course’s ROS 2 Jazzy image. Run the Docker commands **in WSL, outside the container**. Start from the extracted `CSE180_Warehouse` folder that contains `src/`.

If you already have `cse180-mrtp` and `cse180-novnc`, reuse them and continue to step 2. Run `sudo docker start cse180-novnc cse180-mrtp` if they are stopped.

For a fresh setup, build the course image locally. This also works if pulling the published MRTP image returned `unauthorized`.

```bash
git clone https://github.com/stefanocarpin/MRTP.git ~/mrtp-course
sudo docker build --target base -t cse180-mrtp:local ~/mrtp-course/docker
```

If the course repository is already cloned, run just the build command with the path to its `docker/` directory. After the build succeeds, start the two containers and copy the project:

```bash
sudo docker run -d --name cse180-novnc --network host \
  ghcr.io/ucmercedrobotics/docker-novnc

sudo docker run -d --name cse180-mrtp --network host \
  --entrypoint /bin/sleep cse180-mrtp:local infinity &&
sudo docker cp "$PWD/." cse180-mrtp:/MRTP/
```

If you already have a working noVNC container, start or reuse it and run only the MRTP commands. Open [noVNC](http://localhost:8080/vnc.html) in your Windows browser to see Gazebo and RViz. The project uses the display and host networking from the [course Docker setup](https://github.com/stefanocarpin/MRTP/blob/main/docker/README.md).

## 2. Install dependencies and build once

Enter the MRTP container from WSL:

```bash
sudo docker exec -it -w /MRTP cse180-mrtp bash
```

Run the rest of this section **inside the container**. First check that these packages are available:

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix nav2_minimal_tb4_sim
ros2 pkg prefix nav2_bringup
ros2 pkg prefix vision_msgs
ros2 pkg prefix cv_bridge
```

If a check reports a missing package, the corresponding apt packages are `ros-jazzy-nav2-minimal-tb4-sim`, `ros-jazzy-nav2-bringup`, `ros-jazzy-vision-msgs`, and `ros-jazzy-cv-bridge`. Install the missing packages inside the container with apt. The course image should also have `colcon`, `ros_gz`, and the ROS launch tools.

```bash
/usr/bin/python3 -m venv --system-site-packages .warehouse-venv
source .warehouse-venv/bin/activate
python -m pip install --upgrade 'numpy<2' typing_extensions ultralytics
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"

python -c 'from ultralytics import YOLO; print("YOLO import OK")'
python "$(command -v colcon)" build --symlink-install --packages-up-to search gazeboenvs
```

The virtual environment can import ROS packages installed with apt. Putting its packages first in `PYTHONPATH` prevents the course image’s older system copy of `typing_extensions` from shadowing the version PyTorch needs. The NumPy bound keeps compatibility with Jazzy builds of `cv_bridge` that use the NumPy 1 ABI.

The detector downloads `yolo11n.pt` on its first launch. To download it ahead of time, run `python -c 'from ultralytics import YOLO; YOLO("yolo11n.pt")'` in `/MRTP` while online.

## 3. Run the project

**Terminal 1 — Gazebo, Nav2, and RViz.** Enter the container from WSL with `sudo docker exec -it -w /MRTP cse180-mrtp bash`, then run:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True use_sim_time:=true
```

Leave this terminal running. Wait for the robot and map to appear in noVNC.

**Terminal 2 — Person detection and autonomous search.** Enter the same container from a second WSL terminal, then run:

```bash
source /opt/ros/jazzy/setup.bash
source .warehouse-venv/bin/activate
source install/setup.bash
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
ros2 launch search warehouse_search.launch.xml
```

Terminal 2 shows detector readiness, waypoint progress, and the final map coordinates and detection counts after the robot returns to its starting pose. The search can take several minutes, especially when Gazebo runs below real time. In RViz, set **Fixed Frame** to `map` and add **MarkerArray** displays for `/search/waypoints` and `/search/markers`. Set their durability to **Transient Local** to see markers published before the displays were added.

If you edit only the C++ search code, copy your changes into the container’s `/MRTP/src/search/` and rebuild with `python "$(command -v colcon)" build --symlink-install --packages-select search` in the activated environment. Source `install/setup.bash` again before launching.

## How the code works

| File | Responsibility |
| --- | --- |
| [tb4_warehouse.launch.py](src/gazeboenvs/launch/tb4_warehouse.launch.py) | Starts the simulated TurtleBot, warehouse map, Nav2, and optional RViz. |
| [warehouse_search.launch.xml](src/search/launch/warehouse_search.launch.xml) | Starts the Python detector and C++ search node with simulation time. Exposes launch arguments such as model, confidence, frame rate, and camera topics. |
| [detector_node.py](src/detector/detector/detector_node.py) | Runs YOLO on RGB images and publishes timestamped 2D person bounding boxes. |
| [search_node.cpp](src/search/src/search_node.cpp) | Runs the route, matches detections to depth, projects points into the map, publishes markers, and prints the final results. |
| [geometry.hpp](src/search/src/geometry.hpp) | Converts raw depth to meters, implements the pinhole projection, and associates and merges person tracks. |
| [waypoints.hpp](src/search/src/waypoints.hpp) | Defines the ordered set of 36 map positions used by the search. |

### Navigation

`Search::wait_for_start()` waits for the Nav2 `navigate_to_pose` and `spin` action servers, camera data, the detector publisher, and a TF transform from the robot base into `map`. It captures the starting pose. `run_mission()` scans at the start, visits each waypoint with MRTP’s `Navigator`, and scans at each successfully reached stop. A scan uses six 60-degree turns with pauses so the camera can observe each direction. Nav2 plans and follows the path between stops using its costmaps. The lines in the waypoint figure show an estimate of the route on the static map.

### RGB detection and depth projection

1. `PersonDetector.detect()` reads `/rgbd_camera/image` and converts each selected image to BGR for YOLO. It keeps class `person` at confidence **0.45** or higher and processes up to **3 frames per second** on the CPU. It publishes `vision_msgs/msg/Detection2DArray` to `/search/detections` with the original image header. Empty arrays indicate that a processed frame contained no accepted detections.
2. `Search::process_pending()` matches each RGB timestamp to the nearest depth image within **40 ms**. It checks that depth and calibration dimensions agree and that the input frames match. `optical_point()` takes the median valid depth in the box’s central half-width and half-height. It handles `32FC1` depth in meters and `16UC1` depth in millimeters. The default maximum accepted median depth is **8 m**. This is a code cutoff. Measure reliable detection range separately for the report.
3. `warehouse::deproject()` uses the camera intrinsics from `/rgbd_camera/camera_info`. For box center `(u, v)` and forward depth `z`, the optical point in meters is `x = (u − cx) × z / fx`, `y = (v − cy) × z / fy`, and `z = z`. The optical frame is right, down, forward. TF2 transforms the point into `map` at the **RGB image timestamp**, which matters when the robot is moving or spinning.

### Tracking and duplicate handling

`merge_observation()` looks for the nearest eligible track within **0.6 m** in map XY and updates its running mean. A track accepts one observation per frame. If a detection has no eligible match, it creates a new track. Two observations from different frames are required for a track to appear as a person marker.

Two tracks can start over 0.6 m apart and move closer as more measurements arrive. After the return trip, `merge_duplicate_tracks()` checks the final estimates again. It merges confirmed tracks within 0.6 m and weights their positions by detection count. If the camera saw two tracks in separate, non-overlapping boxes in the same frame, the search keeps them separate. The final marker update removes retired tracks. Two close people can still be merged if they were never observed in separate boxes.

## Verify the run

The default warehouse provides these ground-truth map positions in meters:

| Gazebo model | Ground truth `(x, y)` |
| --- | ---: |
| Standing | `(1.00, -1.00)` |
| Walking | `(-12.00, 15.00)` |

Compare each final estimate with the corresponding Gazebo pose using `hypot(x_est - x_true, y_est - y_true)`. Record the final count, positions, errors, and detection counts in [Warehouse_Report.tex](Warehouse_Report.tex). Use the terminal output from an actual Gazebo run for the results table.

To measure detector range, stop any autonomous search and relaunch with `navigate:=false`. In a separate sourced container shell, run teleop with `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true`. If `ros2 topic type /cmd_vel` reports `geometry_msgs/msg/TwistStamped`, add `-p stamped:=true`. Use `ros2 topic echo /search/detections --field detections` to count hits, including empty arrays. Face one person and sample ten arrays per distance. Record the farthest distance with at least eight hits. For the custom placement tests, add people in Gazebo, including one partly behind a shelf and one in a poorly covered area, and document a failure you actually observe.

### Useful checks inside the container

| Symptom | What to check |
| --- | --- |
| `ImportError` for `Format` from `typing_extensions` | Activate `.warehouse-venv`, upgrade `typing_extensions` inside it, and repeat the `PYTHONPATH` export from terminal 2. |
| Search startup times out | Confirm Gazebo is running and unpaused. Check `ros2 topic echo /clock --once`, `ros2 action list -t`, and `ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true`. If AMCL has no pose, use RViz **2D Pose Estimate** at the robot’s actual pose. |
| No person markers | Check `/search/detections` for nonempty arrays and inspect the search log for depth alignment or timestamped TF warnings. Check the RViz marker display and durability. |
| Camera topics differ | Use `ros2 topic list -t` and pass `image_topic:=...`, `depth_topic:=...`, or `info_topic:=...` as needed. If the bridge mislabeled aligned images, verify the physical alignment before using `optical_frame_override:=oakd_rgb_camera_optical_frame`. |

The included MRTP packages are from Stefano Carpin’s [Mobile Robotics: Theory and Practice repository](https://github.com/stefanocarpin/MRTP) at commit `09aee3e8aa8a173be27c7b4fbefd00c095826f96`. See [MRTP-LICENSE](MRTP-LICENSE).

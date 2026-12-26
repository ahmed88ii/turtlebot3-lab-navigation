# TurtleBot3 Lab Navigation

This project took waypoint navigation from Gazebo to a real TurtleBot3 Waffle Pi at Ruhr University Bochum. A C++ node sends four waypoints to Nav2 in a lab arena with three box obstacles.

![TurtleBot3 driving between the boxes in the lab arena](https://raw.githubusercontent.com/ahmed88ii/turtlebot3-lab-navigation/50a89b70a12df80ccf90e3f0f1f9177c9b4b0742/docs/media/robot-preview.gif)

[Download the 60-second demo (MP4)](https://raw.githubusercontent.com/ahmed88ii/turtlebot3-lab-navigation/50a89b70a12df80ccf90e3f0f1f9177c9b4b0742/docs/media/robot-demo.mp4) · [Read the lab report (PDF)](docs/navigation-report.pdf)

The preview shows the robot crossing the arena, circling the large box, and stopping near the floor markers. It plays at 1.5× speed and skips a stretch where the robot is mostly hidden. The 60-second demo is a continuous clip at the original speed.

## Navigation setup

Cartographer builds a 2D occupancy map from LiDAR scans. During navigation, AMCL uses the saved map to estimate the robot's pose. Nav2 uses NavFn in Dijkstra mode to plan through the costmap and DWB to follow the path. The waypoint node sends one `NavigateToPose` goal at a time and waits for Nav2's result.

The first Cartographer map was made at about 0.26 m/s. Driving at about 0.10 m/s and turning in place gave a cleaner second map, which was used for the navigation runs. The waypoints were measured from the arena walls and marked with tape before testing.

![Saved occupancy map with the four lab waypoints and the alternative second waypoint](docs/media/goals_map.png)

Getting the initial heading right mattered. The arena walls are almost symmetric, so the boxes were better landmarks for checking whether the live scan was lined up with the map.

| Before setting the initial pose | After setting the initial pose |
| --- | --- |
| ![RViz view with the robot at the map origin](docs/media/rviz_wrong_crop.png) | ![RViz view with the live scan aligned to the map](docs/media/rviz_loc_crop.png) |

## Lab results

| Measure | Result |
| --- | ---: |
| Missions completed | 6 of 7 |
| Waypoints reached | 24 of 25 |
| Median time for a completed mission | 97.2 s |
| Waypoint 2 time in completed missions | 9.4–135.4 s |

Waypoint 2 was the slowest leg in most runs. The [offline Dijkstra plot](docs/media/dijkstra_paths.png) shows its path passing between the large box and the wall through a gap about 0.68 m wide. The report discusses how inflation costs and the limited room to manoeuvre may account for the variation. Success was recorded from Nav2's action result. The final position error at the tape markers was not measured.

See the [map comparison](docs/media/maps_v1_v2.png) and the [per-waypoint timing plot](docs/media/goal_times.png) for more detail.

## Gazebo simulation

https://github.com/user-attachments/assets/0b2ff860-16ae-41b2-a013-25097e1be956

[Download the Gazebo navigation demo (MP4)](https://raw.githubusercontent.com/ahmed88ii/turtlebot3-lab-navigation/main/docs/media/gazebo-navigation.mp4)

These frames are from the earlier Gazebo run. The blue overlay shows the simulated laser scan as the robot moves around the obstacles.

| Gazebo at 00:23 | Gazebo at 00:46 |
| --- | --- |
| ![Simulated laser scan from the right side of the arena](docs/media/gazebo-right.jpg) | ![Simulated laser scan from the left side of the arena](docs/media/gazebo-left.jpg) |

## Build and run

The package targets **ROS 2 Humble** on Ubuntu 22.04. Build from the repository root with Humble, colcon and rosdep installed.

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths lab_nav --ignore-src -r -y
colcon build --packages-select lab_nav
source install/setup.bash
```

Bring up the robot drivers and Nav2 for your own map and robot configuration. For the Waffle Pi setup, see the [ROBOTIS navigation guide](https://emanual.robotis.com/docs/en/platform/turtlebot3/navigation/). In RViz, use **2D Pose Estimate** and check that the laser scan lines up with the map before starting the node.

The saved lab map and full Nav2 parameter file are needed to repeat the original experiment. They are unavailable in this repository. The built-in coordinates use the lab map frame. For another map, replace them with a route checked against that map.

```bash
ros2 run lab_nav navigation_manager --ros-args --params-file /path/to/route.yaml
```

The parameter file takes a flat list of `x, y, yaw` triples in metres and radians, using the `map` frame. This example shows the four coordinates from the report.

```yaml
navigation_manager:
  ros__parameters:
    waypoints: [-1.95, 1.48, 3.14, -0.36, 1.38, 0.0, -0.95, 0.73, -1.57, -2.05, 0.90, 1.57]
```

## Code

- [`main.cpp`](lab_nav/src/main.cpp) starts the ROS 2 node and reports the mission exit status.
- [`navigation_manager.cpp`](lab_nav/src/navigation_manager.cpp) sends each waypoint, logs distance feedback and retries an aborted waypoint once. A rejected or cancelled goal ends the sequence.
- [`waypoints.cpp`](lab_nav/src/waypoints.cpp) holds the lab coordinates, validates route parameters and converts yaw to a quaternion.

The published node was reimplemented from the waypoint behaviour and coordinates in the lab report. The reported results and media come from the original experiment. The ROS 2 Humble build and the waypoint-order and retry test against a mock Nav2 action server [pass in CI](https://github.com/ahmed88ii/turtlebot3-lab-navigation/actions/workflows/ros-check.yml). A run of the published node on the physical TurtleBot3 is still pending.

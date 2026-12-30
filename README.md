# campus_gyor_gz_autoware

<p>
  <a href="LICENSE"><img alt="License: BSD-3-Clause" src="https://img.shields.io/badge/license-BSD--3--Clause-c94c32?style=flat-square"></a>
  <a href="https://docs.ros.org/en/humble/"><img alt="ROS 2: Humble" src="https://img.shields.io/badge/ros2-humble-34aec5?style=flat-square"></a>
  <a href="https://ignitionrobotics.org/docs/fortress"><img alt="Ignition Gazebo: Fortress" src="https://img.shields.io/badge/ignition-gazebo%20fortress-ff6600?style=flat-square"></a>
</p>

Lets [Autoware](https://github.com/autowarefoundation/autoware) drive the cars of
[campus_gyor_gz](https://github.com/jkk-research/campus_gyor_gz), the Gazebo simulation of the Győr campus.
A repository of its own, so that the simulator stays free of Autoware.

![The Lexus in Gazebo and in Autoware](docs/autoware.jpg)

*The same moment from the same place in Gazebo and in Autoware, which finds its way and the others with the lidars of the
simulated car.*

**Tutorial:** [Install](#1-install) · [First drive](#2-first-drive) · [With the sensors](#3-with-the-sensors) ·
[The Nissan](#4-the-nissan) · [If something goes wrong](#if-something-goes-wrong)<br>
**Reference:** [Arguments](#arguments) · [How it works](#how-it-works) · [Measured](#measured-with-sensorstrue) · [Limits](#limits)

## 1 Install

Ubuntu 22.04 with ROS 2 Humble; for chapter 3 a graphics card of NVIDIA.

### Autoware

Who has it already goes on with the simulator. Tested is 1.6.0; its
[own guide](https://docs.autoware.org/main/installation/autoware/source-installation/) explains the steps (for the newest
version). `setup-dev-env.sh` asks some questions: say yes to NVIDIA and to the artifacts, the neural networks for chapter 3.
Setting up and building take some hours, Autoware and its networks about 10 GB, CUDA comes on top.

```bash
git clone -b 1.6.0 https://github.com/autowarefoundation/autoware.git ~/autoware
cd ~/autoware
./setup-dev-env.sh
mkdir -p src && vcs import src < repositories/autoware.repos
source /opt/ros/humble/setup.bash
rosdep update && rosdep install -y --from-paths src --ignore-src --rosdistro humble
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### The simulator and this repository

```bash
source ~/autoware/install/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/jkk-research/campus_gyor_gz
git clone https://github.com/jkk-research/campus_gyor_gz_autoware
cd ~/ros2_ws
rosdep install -y --from-paths src --ignore-src --skip-keys lanelet2_rviz2
colcon build --packages-select-regex campus_gyor_gz
```

### The lanelet2 map of the campus

```bash
wget -P ~/.cache/campus_gyor_gz https://raw.githubusercontent.com/jkk-research/lanelet2_maps/refs/heads/main/GyorUni/lanelet2_map_2026_12_28.osm
```

## 2 First drive

In every new terminal Autoware first, then this workspace:

```bash
source ~/autoware/install/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch campus_gyor_gz_autoware autoware.launch.py
```

Gazebo opens with the campus and 12 other cars, and RViz2 of Autoware, which looks down on the Lexus in its parking bay.
After about a minute *Localization | Initialized* is green: ready.

![Gazebo and RViz2 after the start](docs/start.jpg)

**Set the goal.** In RViz2 the wheel zooms and the middle mouse button moves the map. Go to where the car shall drive, so
near that you see both edges of the lane. Then click *2D Goal Pose* (1), press the left button in the middle of the lane,
drag in the driving direction and let go (2). A good first goal is the one in the picture: from the car straight on, then
behind the bend to the right.

![Setting the goal](docs/goal.jpg)

**Go.** The route turns green. Click *Auto* (3).

![The route](docs/auto.jpg)

The car drives back a little, then out of the bay, indicates, keeps its distance to the others and gives way. At the goal
it says *Routing | Arrived*, in red, but that is all right. The next goal can follow at once. *Stop* brings the car to a
halt in between, *Auto* lets it go on.

**Look around.** In the *Views* panel of RViz2 (on the right) double click *ThirdPersonFollower* to sit behind the car,
*TopDownOrtho* to look down again. Set goals only from there: in a slanted view they land beside the place you click on.
In Gazebo right click `lexus` in the *Entity Tree* and choose *Follow*.

**Start somewhere else.** *2D Pose Estimate* works like the goal and puts the car to that place.

Ctrl+C in the terminal ends everything.

## 3 With the sensors

So far Autoware was told where its car and the others are. Now it has to find out:

```bash
ros2 launch campus_gyor_gz_autoware autoware.launch.py sensors:=true
```

![A car in Gazebo and as Autoware finds it](docs/sensors.jpg)

*The yellow car, and what Autoware makes of it: points of the lidars with a box around them. Behind it the lidars see nothing.*

| | `sensors:=false` (default) | `sensors:=true` |
|---|---|---|
| position | the true one of the simulator | Autoware finds it out: lidars on a point cloud map (NDT), IMU, wheel speed; GNSS only for the start |
| other cars | the true ones | Autoware finds them with the lidars (CenterPoint) |
| for | planning and control | the whole chain |
| needs | | a graphics card, best with CUDA |

Everything else is as before, but *2D Pose Estimate* only tells Autoware where the car is, as on a real one. At the very
first start CenterPoint is made ready for the graphics card, which takes some minutes; until then no cars are found.
How well the simulated lidars match the real ones is written in the README of the simulator.

## 4 The Nissan

Its Autoware packages are in a branch of [jkk-research/autoware_launch](https://github.com/jkk-research/autoware_launch),
of which only two folders are needed:

```bash
git clone --depth 1 --sparse -b nissan_leaf_2.1.1 https://github.com/jkk-research/autoware_launch ~/nissan_ws/src/autoware_launch
git -C ~/nissan_ws/src/autoware_launch sparse-checkout set vehicle/nissan_vehicle_launch sensor_kit/nissan_sensor_kit_launch
source ~/autoware/install/setup.bash
cd ~/nissan_ws && colcon build
```

```bash
source ~/autoware/install/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/nissan_ws/install/setup.bash
ros2 launch campus_gyor_gz_autoware autoware.launch.py vehicle:=nissan9
```

## If something goes wrong

| | |
|---|---|
| no route; `Goal is not valid`, `Goal's footprint exceeds lane` in the terminal | the whole car has to fit into the lane at the goal: zoom in more, take the middle, drag along the lane |
| there is a route, but *Auto* stays grey; `node is duplicated` in the terminal | another Autoware runs in the same network: `export ROS_DOMAIN_ID=42` (any number up to 101) in all terminals |
| `… not found. Source Autoware before this workspace` | a new terminal, and both `source` lines in this order |
| `the lanelet2 map is missing` | the `wget` command [above](#the-lanelet2-map-of-the-campus) |
| RViz2 is light grey instead of black | the theme of Autoware is missing: `ansible-playbook autoware.dev_env.install_rviz_theme --ask-become-pass` in `~/autoware` |
| slow (the percentage in the corner of Gazebo is the speed against real time) | `traffic_vehicles:=5`, `headless:=true` (without the window of Gazebo) |
| the car does not leave a parking bay, `Not found safe pull out path` in the terminal | Autoware wants a few centimetres more room to the kerb: put the car a little nearer to the road |
| the car stops for good without an obstacle | is it the lanelet2 map of 2026-12-28? See [Limits](#limits) |

## Arguments

| argument | default | |
|---|---|---|
| `vehicle` | `lexus3` | `lexus3` or `nissan9`, the car that Autoware drives |
| `sensors` | `false` | see [With the sensors](#3-with-the-sensors) |
| `lidar_detection_model` | `centerpoint` | with `sensors:=true`: `clustering` needs no CUDA, but does not know what is a car; chosen by itself where CenterPoint or its model in `~/autoware_data` is missing |
| `vehicle_model`, `sensor_model` | those of the car | `sample_vehicle` and `sample_sensor_kit` for the Lexus (the same RX450h); `nissan_vehicle` and `nissan_sensor_kit` for the Nissan, from the branch `nissan_leaf_2.1.1` of [jkk-research/autoware_launch](https://github.com/jkk-research/autoware_launch) |
| `start` | where the simulator has the car | `x,y,z,yaw` on the road: the car is put there first. The other car always waits on a car park beside the west road, out of the way |
| `map_path` | made on its own | folder of an Autoware map with the local coordinates of the campus maps; by default the lanelet2 map above and a point cloud map of the simulated campus (`pointcloud_map.py`, 56 MB in `~/.cache/campus_gyor_gz`, made at the first start) |
| `simulator` | `true` | `false`: it runs already, maybe on another computer (with the sensors switched on, if needed) |
| `autoware` | `true` | `false`: only the simulator and the adapters |
| `rviz` | `true` | Autoware's RViz2 |

The usual lap round the campus starts in the bay of the Lexus or, with the Nissan, behind the give-way sign of the car
park (`start:=-84.77,-164.55,-0.95,1.66`), and ends in front of the post office (goal at x 30.3, y 5.2, eastwards).

The arguments of the simulator (`headless:=true`, `traffic_vehicles:=20`, `pedestrians:=0`, `traffic:=false` …) and of Autoware's
launch files work too.

## How it works

Nothing in Autoware is changed but for two parameters of its controller while it runs: it must not make up for slopes,
which the car in Gazebo does not feel. The topics are the ones of its own simulators:

| | |
|---|---|
| `autoware_vehicle.py` | takes `/control/command/*` and `/control/control_mode_request`; gives `/vehicle/status/*` |
| … with `sensors:=false` | also takes `/initialpose3d`; gives `/localization/kinematic_state`, `/localization/acceleration`, `/sensing/imu/imu_data` and `map` → `base_link` |
| `autoware_perception.py`, only then | gives the traffic as `/perception/object_recognition/detection/objects` (tracking and prediction are Autoware's), `/perception/obstacle_segmentation/pointcloud` and `/perception/occupancy_grid_map/map` |
| `autoware_sensing.py`, only with `sensors:=true` | gives the lidars, corrected for the way of the car while they turn, as `/sensing/lidar/concatenated/pointcloud`, the IMU as `/sensing/imu/imu_data` and the GNSS as `/sensing/gnss/pose_with_covariance` |

`sensors:=false` runs `planning_simulator.launch.xml` with `scenario_simulation:=true`, `sensors:=true` runs
`e2e_simulator.launch.xml` without a sensor kit and lets GNSS and IMU err as those of the real cars do. The Lexus uses its
three Ousters, the Nissan its only one.

The turn signals and the hazard lights of Autoware blink on the car in Gazebo. With *Autoware Control* switched off in
RViz2 the car brakes, and `/<car>/cmd_vel` is free for others.

## Measured with `sensors:=true`

Against the truth of the simulator, whose lidars see as badly as the real ones; Lexus: two drives of 0.8 km with 12 and
30 cars, Nissan: one of 0.9 km with 12; and each of them one of 1.0 km among 30 pedestrians and 10 cyclists. All of them
arrived, 4–7 cm from the goal, and touched nobody.

| | Lexus | Nissan |
|---|---|---|
| error along / across the road, 95 % | 0.13 m / 0.15 m | 0.09 m / 0.08 m |
| other cars found within 20 m, at 20–40, 40–60, 60–80 m | 96, 96, 58, 10 % | 53, 17, 3, 0 % |
| pedestrians found within 10 m, at 10–20, 20–30, 30–40 m | 90, 84, 58, 7 % | 71, 29, 1, 0 % |
| cyclists found within 10 m, at 10–20, 20–30, 30–40 m | 73, 79, 68, 14 % | 86, 33, 5, 0 % |

Those hidden behind trees, houses and other cars count as not found. The Nissan does not see the cars behind it, its
roof is in the way; ahead it finds all up to 20 m. The Lexus loses most cars that follow it closely (8 % found at 5–13
m, exactly behind): its lidars see only their front.

## Limits

* On the Jedlik bridge there is little for the lidar to hold on to: the position was up to 0.9 m off along the road there.
* The cameras are not used.
* Autoware stops for good behind a car that stands at the side, if less than 0.3 m are free beside it (`obstacle_stop`).
* Where the car would reach over the edge of its lane, `path_optimizer` stops it for good
  (`enable_outside_drivable_area_stop`). The lanelet2 map of 2026-12-28 has no such place on the way round the campus
  since its `map_version` 24 (third line of the file); older ones have several.
* It needs a strong computer: on 4 cores (Xeon W-2125) with an RTX A4000, 12 cars and 26 people in the traffic and
  without RViz2 the simulation runs at 0.7 × real time, with `sensors:=true` at 0.6 ×.

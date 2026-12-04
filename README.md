# Sensor-based-Control

ROS 2 Humble workspace for TurtleBot3 Burger trajectory tracking and blower
disturbance experiments using a super-twisting controller.

The physical controller uses native `/odom` feedback. Moving recovery captures
the forward part of the figure-eight without a timed blower pause. Current
settings include a minimum final-alignment turn command, faster approach and
tracking, and a separate final stopping tolerance.

## Detailed project report

[Read or download the project methodology and evaluation report (PDF)](docs/Project_Methodology_and_Evaluation.pdf).

The 41-page report explains the methodology with flowcharts, diagrams and
recorded plots; maps the implementation to Rochel et al. (2022); and covers
supporting visualizations, evidence limitations and a prioritized improvement
roadmap. Simulation truth and physical odometry results are identified separately.

## Contents

- `src/STA_controller`: controller, hardware/Gazebo launches, configurations and tests.
- `plot_tools`: plotting/export scripts and physical/Gazebo RViz views.
- `env.bash`: selects this workspace and clears unrelated ROS overlays.

Generated results, recordings, plots, videos, backups, build/install directories,
research PDFs and research handoff documents are excluded. The requested project
report above is the explicit PDF documentation exception.

## Build on the PC

Install ROS 2 Humble, colcon and rosdep, then run:

```bash
git clone https://github.com/sadia-saeed/Sensor-based-Control.git
cd Sensor-based-Control
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select sta_controller
source env.bash
```

## Physical robot

On the robot's onboard computer, using its normal ROS environment and the same
reachable network as the PC, start bringup. The shown settings are for Burger
with the HLDS LDS-01 driver; select the fitted sensor model for another robot.

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-01
export ROS_DOMAIN_ID=30
export ROS_LOCALHOST_ONLY=0
ros2 launch turtlebot3_bringup robot.launch.py
```

Keep bringup running. In a PC terminal, from the repository root:

```bash
source env.bash
export ROS_DOMAIN_ID=30
ros2 topic echo /odom --once --field header
ros2 launch sta_controller sta_hardware.launch.py blower_test:=true
```

The launch **starts physical movement** when fresh odometry arrives: approach
`(0.5, 0.5)` metres in `odom`, align heading, then follow the figure-eight. It
has no obstacle avoidance. First verify a complete run without blowing.

In another PC terminal, from the repository root:

```bash
source env.bash
export ROS_DOMAIN_ID=30
rviz2 -d plot_tools/sta_live.rviz
```

The hardware profile specifies a 0.12 m/s approach cap, approximately 0.145 m/s
planned peak tracking speed, a 0.25 rad/s minimum final-alignment turn request,
and a 1 cm final stopping tolerance. Moving recovery retains its separate 5 mm
tolerance. Platform wheel-speed and acceleration limits remain enforced.

Wheel spin can appear as motion in native odometry. Physical recovery must be
verified from actual body motion; the current code does not independently
measure lateral slip or guarantee traction against an arbitrary applied load.

## Gazebo blower test

From the repository root, start the default continuous front-force experiment:

```bash
source env.bash
ros2 launch sta_controller sta_makita_blower.launch.py
```

In another terminal:

```bash
bash plot_tools/gazebo_rviz.bash 87
```

Simulation runs on a separate local ROS domain. Gazebo ground truth is used
for visualization and evaluation, never as controller feedback. The blower
load is an uncalibrated CAD/air-jet estimate; the manufacturer's source rating
is not a measured force on the chassis. A simulation pass does not establish
physical recovery under the real blower.

## Tests

After building, run mocked ROS tests on an isolated local domain:

```bash
source env.bash
export ROS_DOMAIN_ID=97
export ROS_LOCALHOST_ONLY=1
export STA_ROS_TESTS=1
python3 -m pytest -q src/STA_controller/tests plot_tools
```

Some replay checks skip when local hardware recordings are absent. Tests and
simulations do not constitute a physical robot validation.

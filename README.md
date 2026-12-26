[![Stonefish ROS 2 Build](https://github.com/vortexntnu/stonefish_ros2/actions/workflows/build-package.yml/badge.svg)](https://github.com/vortexntnu/stonefish_ros2/actions/workflows/build-package.yml)

### stonefish_ros2 package for ROS

This package delivers a ROS2 interface for the _Stonefish_ library. It also includes a standard simulator node, which loads the simulation scenario from a scenario description file (XML). The included parser extends the standard functionality of the _Stonefish_ library to enable search for files, resolution of parameters as well as a complete message interface. 

### Installation

1. Install the open-source [Stonefish](https://github.com/patrykcieslak/stonefish) library (*the same version as the ROS2 package!*).
2. Clone the *stonefish_ros2* package to your workspace.
3. Compile the workspace.

### Launching

To run the standard simulator node you have to include the 'stonefish_simulator.launch.py' file in your own launch file, overriding the default arguments.
Please refer to the documentation for details.

### Credits
This software was written and is continuously developed by Patryk Cieślak.

If you find this software useful in your research, please cite:

*Patryk Cieślak, "Stonefish: An Advanced Open-Source Simulation Tool Designed for Marine Robotics, With a ROS Interface", In Proceedings of MTS/IEEE OCEANS 2019, June 2019, Marseille, France*
```
@inproceedings{stonefish,
   author = {Cie{\'s}lak, Patryk},
   booktitle = {OCEANS 2019 - Marseille},
   title = {{Stonefish: An Advanced Open-Source Simulation Tool Designed for Marine Robotics, With a ROS Interface}},
   month = jun,
   year = {2019},
   doi={10.1109/OCEANSE.2019.8867434}}
```

### Support
I offer paid support on setting up the simulation of your own systems, including necessary 3D modelling (simplification of CAD models for physics, preparation of accurate visualisations, etc.), setup of simulation scenarios, development of new sensors, actuators, and custom features that do not require significant changes to the code base. Please contact me at [patryk.cieslak@udg.edu](mailto:patryk.cieslak@udg.edu).

### Funding
Currently there is no funding of this work. It is developed by the author following his needs and requests from other users.

### License
This is free software, published under the General Public License v3.0.

## Route in the 3D view

`<ros_waypoint topic="/orca/current_waypoint"/>` in a scenario draws where the vehicle is going:

- A line to the waypoint it is on its way to (X), with a line down from the surface that shows the depth. It moves on to the next one when the waypoint manager does. Corners count as reached within their tolerance, so there that is a little before the vehicle is on top of it.
- Dashes through the waypoints after it (o), and an arrow at the last one: only there does the vehicle stop and turn to the heading.

The waypoints after it come from `/orca/current_waypoint/route` (`nav_msgs/Path`): all that are still to come, sent again when one is passed, empty when there are none. Without that topic only the waypoint (`vortex_msgs/Waypoint`) is drawn.

Both are in the vehicle's odometry, which drifts. The route is drawn relative to the vehicle, so the vehicle ends up where the waypoint is drawn. This needs `<ros_landmark_frames map_frame="" world_frame=""/>` and `odom -> base_link` on `/tf`; without them the odometry is taken as the true position.

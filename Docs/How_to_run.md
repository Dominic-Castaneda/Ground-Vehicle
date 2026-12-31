# How to run it

Needs Linux; Windows 11 can run it with `wsl --install -d Ubuntu-24.04`. About 10 GB, mostly downloads.

1. Install [micromamba](https://mamba.readthedocs.io), then ROS 2 and Gazebo:

       micromamba create -n ros -c robostack-jazzy -c conda-forge ros-jazzy-ros-base ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-ros-gz ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-rviz2 colcon-common-extensions pytest scipy numpy

2. Build, from the `Code` folder (copy it somewhere on the Linux side first):

       micromamba activate ros
       export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
       colcon build --symlink-install && source install/setup.bash

3. Watch it being taught, then repeating the route with a box in the way:

       ros2 launch ground_vehicle_sim lab.launch.py gui:=true rviz:=true demo:=true scenario:=teach,box

   Other runs: `clear`, `offset_left`, `offset_right`, `tote_storeroom`, `two_boxes`, `person`, `person_and_box`, `sudden_box`, `door_shut`, `door_stays_shut`. Logs land in `/tmp/ground_vehicle`.

   Other destinations have their own name after an `@`, and are taught the same way: `scenario:=teach@drums,clear@drums` or `scenario:=teach@robot_table,box_by_robot@robot_table`. The routes are listed in `make_world.py`; add one there to put the destination somewhere else.

By hand, with the lab running and no `demo`:

    ros2 service call /start_teaching std_srvs/srv/Trigger
    ros2 topic pub --once /people std_msgs/msg/String "{data: push storeroom}"
    ros2 service call /mark_destination std_srvs/srv/Trigger
    ros2 service call /start_repeat std_srvs/srv/Trigger
    ros2 service call /stop std_srvs/srv/Trigger

Tests that need no simulator: `python -m pytest src/ground_vehicle_route/test`

Tested on Ubuntu 24.04. Not tried on Windows yet.

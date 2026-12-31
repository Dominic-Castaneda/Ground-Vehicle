# Route-Learning Ground Vehicle

A small four-wheel vehicle, simulated in ROS 2 and Gazebo. A person pushes it along a route and marks where it should stop. It then drives that route on its own, and uses lidar to stop for or steer around things that were not there when it was taught.

**This is a simulation. No physical vehicle was built.** The model is about the size of an ELEGOO four-wheel car, with a 2D lidar added.

![The vehicle steering around a box it was not taught about](Media/demo.gif)

[Video](Media/Route_Learning_Vehicle_demo.mp4): three runs to three destinations at normal speed, filmed with one camera that follows the vehicle. The only cuts are between the runs. Each route was taught beforehand, which the video does not show.

CAD: [STEP file](CAD/Route_Learning_Ground_Vehicle.step), opens in most CAD programs.

Tools: ROS 2 Jazzy, Gazebo Harmonic, Python, RViz. CAD drawn in CadQuery.

## What it does

1. **Teach.** The motors switch off and the person pushes the vehicle (in the simulation, a hand force on its rear bar). While it rolls, it draws a map from the lidar and records its path. "Mark destination" saves both.
2. **Find itself.** Put back roughly at the start, it compares the lidar with the saved map to work out exactly where it stands.
3. **Repeat.** It follows the recorded path and corrects its position with every lidar scan, 10 times a second.
4. **Obstacles.** It looks for anything in its way that is not on the map. It slows, then stops about 40 cm away, and gives the thing 3 seconds to move. If it moves, the vehicle drives on. If it stays, the vehicle plans a way around it and joins the taught route again. If there is no way around, it waits and carries on when the way is clear.
5. **Take over.** Any manual command ends automatic driving. If commands stop coming, it stops within half a second.

## How it was built

![Parts of the vehicle](Media/CAD_exploded.png)

1. **CAD.** Drawn in CadQuery: two plates on standoffs, a gear motor for each wheel, battery, two boards and a 2D lidar. 259 x 186 x 158 mm. The same script writes the STEP file and the meshes for the simulator.
2. **Simulation.** In Gazebo the vehicle has weight, wheel grip, motors with limited torque, wheel encoders, a gyro and a noisy lidar with 360 readings, 10 times a second. The lab around it has furniture, a doorway and a person who walks through.
3. **Software.** Three ROS 2 nodes in Python: one drives the motors and counts the wheels, one draws the map and finds the vehicle on it, one records and follows the route.
4. **Testing.** A script plays the person: it teaches a route, puts things in the way and scores each run with the simulator's true position, which the vehicle never gets.

## Results

![Three routes](Media/Three_destinations.png)

Three destinations from the same start, 4.8, 9.1 and 11.2 m away along the route. Each was taught once. Then 20 runs with different things in the way.

- All 19 runs that could reach the destination did, 1.6 to 2.9 cm and at most 1.2 degrees off.
- In the twentieth the doorway stayed shut. The vehicle stopped and waited, as it should.
- It touched nothing in any run.

Every run is in [Docs/Results.md](Docs/Results.md), with its log in [Docs/Run_logs](Docs/Run_logs).

The longest route with two new obstacles in the way:

![Taught route and driven route](Media/Taught_vs_driven.png)

| Going around a box, in Gazebo | The same moment in RViz |
|---|---|
| ![Gazebo](Media/Screenshots/03_Gazebo_going_around_box.png) | ![RViz](Media/Screenshots/04_RViz_going_around_box.png) |

| Stopped for a person | Through the doorway |
|---|---|
| ![Stopped for a person](Media/Screenshots/05_Stopped_for_person.jpg) | ![Doorway](Media/Screenshots/06_Through_the_doorway.jpg) |

## Run it

Steps are in [Docs/How_to_run.md](Docs/How_to_run.md). In short, with ROS 2 Jazzy and Gazebo Harmonic installed, from the `Code` folder:

    colcon build --symlink-install && source install/setup.bash
    ros2 launch ground_vehicle_sim lab.launch.py gui:=true rviz:=true demo:=true scenario:=teach,box

## Folders

| Folder | What is in it |
|---|---|
| `CAD` | `Route_Learning_Ground_Vehicle.step`, and `vehicle_cad.py` that draws it |
| `Code/src/ground_vehicle_description` | The vehicle model for ROS 2 and Gazebo |
| `Code/src/ground_vehicle_sim` | The lab, the people in it, the launch file and the test runs |
| `Code/src/ground_vehicle_route` | The vehicle's software |
| `Code/tools` | Plots and the results table |
| `Media` | Screenshots, plots and video |
| `Docs` | Results, run logs, how to run it |

The software, all in Python:

| File | Job |
|---|---|
| `base_driver.py` | Turns speed commands into motor torque; works out travel from wheel encoders and gyro. On a real car a microcontroller would do this |
| `localizer.py`, `grid_map.py` | Draws the map while teaching, then finds the vehicle on it |
| `route_node.py`, `route.py` | Records, saves and follows the route; decides when to stop, wait, go around or carry on |
| `detour.py` | Finds the way around an obstacle and where to join the route again |

## Limits

- One lab and three taught routes have been tested. A new destination needs a new push. The floor is flat.
- The lidar sees one flat slice, 15 cm above the floor. Lower things, and table tops above it, are invisible to it.
- Motor strength, wheel grip, encoder resolution and sensor noise are typical values, not measured from a real car.
- Moving to a real car needs wheel encoders, a lidar and a small computer as well as a motor controller.

# Results

December 31, 2026. Simulation in Gazebo, ROS 2 Jazzy. Twenty set runs to three destinations, all from the same start. The vehicle was taught each route once, by pushing it, and drove every run from that one lesson. Everything is measured with the simulator's true position, which the vehicle never gets.

**All 19 runs that could reach the destination did**, 1.6 to 2.9 cm and at most 1.2 degrees off. In the twentieth the doorway stayed shut: the vehicle stopped, and was still waiting when the test ended 30 s later. It touched nothing in any run.

![The three routes](../Media/Three_destinations.png)

## Destination in the storeroom, 11.2 m

Through the lab, a 1 m doorway and around the storeroom. Eleven runs.

| Run | Reached the destination | Off the destination | Off the route, mean / most | Nearest it came to the new thing | Touches | Time |
|---|---|---|---|---|---|---|
| Clear route | yes | 2.8 cm, 0.8 deg | 1.0 / 3.7 cm | nothing there | 0 | 74 s |
| Put down 9 cm and 8 degrees off | yes | 2.7 cm, 0.7 deg | 1.2 / 9.4 cm | nothing there | 0 | 76 s |
| Put down 10 cm and 9 degrees off the other way | yes | 2.6 cm, 0.4 deg | 1.2 / 9.4 cm | nothing there | 0 | 75 s |
| Box on the route in the lab | yes | 2.7 cm, 0.6 deg | 0.9 / 3.7 cm | 30 cm | 0 | 86 s |
| Tote on the route in the storeroom | yes | 2.5 cm, 0.6 deg | 0.8 / 3.3 cm | 14 cm | 0 | 86 s |
| A box in each room | yes | 2.3 cm, 1.2 deg | 0.8 / 3.2 cm | 10 cm | 0 | 97 s |
| Person walks across | yes | 2.5 cm, 0.5 deg | 1.0 / 3.8 cm | person 13 cm | 0 | 76 s |
| Person walks across, then a box | yes | 2.6 cm, 1.2 deg | 1.0 / 3.8 cm | 11 cm, person 8 cm | 0 | 87 s |
| Box put down right in front of it | yes | 2.6 cm, 0.8 deg | 0.9 / 3.7 cm | 25 cm | 0 | 83 s |
| Doorway shut for 15 s, then opened | yes | 2.7 cm, 0.4 deg | 1.0 / 3.8 cm | 36 cm | 0 | 94 s |
| Doorway stays shut | no, stopped and waited | - | 1.2 / 3.8 cm | 36 cm | 0 | 72 s |

- "Off the route" counts only while it follows the taught route, not while it goes around something. The two runs with about 9 cm are the ones where it was put down that far off the line on purpose.
- "Person walks across, then a box": the person stops just past the route, and the vehicle passes close by their foot. It keeps 5 cm free on each side when it looks ahead.
- "Nearest" to a person uses a box around both feet.
- Target set in October, before building: at least 9 of 10 runs done, within 15 cm and 10 degrees.
- The person's path was moved after the first round of these eleven because it clipped a bench. That one run was done again.

## Destination by the drums, 9.1 m

Through the same doorway, then straight on. Five runs.

| Run | Reached the destination | Off the destination | Off the route, mean / most | Nearest it came to the new thing | Touches | Time |
|---|---|---|---|---|---|---|
| Clear route | yes | 2.9 cm, 0.7 deg | 1.0 / 3.2 cm | nothing there | 0 | 59 s |
| Put down 9 cm and 8 degrees off | yes | 2.8 cm, 1.2 deg | 1.3 / 9.2 cm | nothing there | 0 | 60 s |
| Put down 10 cm and 9 degrees off the other way | yes | 2.8 cm, 0.1 deg | 1.2 / 9.3 cm | nothing there | 0 | 60 s |
| Person walks across | yes | 2.8 cm, 0.4 deg | 1.0 / 3.2 cm | person 13 cm | 0 | 61 s |
| Box on the route in the storeroom | yes | 2.3 cm, 0.6 deg | 1.1 / 3.0 cm | 20 cm | 0 | 72 s |

## Destination by the robot table, 4.8 m

Down the other side of the lab, between the tool chests and the bench. Four runs.

| Run | Reached the destination | Off the destination | Off the route, mean / most | Nearest it came to the new thing | Touches | Time |
|---|---|---|---|---|---|---|
| Clear route | yes | 2.6 cm, 1.1 deg | 1.3 / 3.4 cm | nothing there | 0 | 35 s |
| Put down 9 cm and 8 degrees off | yes | 2.9 cm, 0.1 deg | 1.7 / 10.1 cm | nothing there | 0 | 36 s |
| Put down 10 cm and 9 degrees off the other way | yes | 2.7 cm, 0.8 deg | 1.4 / 4.3 cm | nothing there | 0 | 34 s |
| Box on the route, just before the destination | yes | 1.6 cm, 0.8 deg | 1.6 / 4.5 cm | 16 cm | 0 | 44 s |

## Taking over by hand

Driving on its own, then a person asks for 5 m/s: it switches to manual and holds its limit of 0.2 m/s. When the commands stop, it rolls on about 10 cm and stays put.

## Not tested

A real vehicle, other rooms, slopes, bumps, loose rugs, things lower than the lidar's beam, or crowds.

# Results

December 31, 2026. Simulation in Gazebo, ROS 2 Jazzy. Eleven set runs on one taught route of 11.2 m, through a lab, a 1 m doorway and a storeroom. The vehicle was taught once, by pushing it, then ran all eleven from that one lesson. Everything is measured with the simulator's true position, which the vehicle never gets.

**All 10 runs that could reach the destination did**, 2.3 to 2.8 cm and at most 1.2 degrees off. In the eleventh the doorway stayed shut: the vehicle stopped, and was still waiting when the test ended 30 s later. It touched nothing in any run.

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
- The person's path was moved after the first round because it clipped a bench. That one run was done again.

## Taking over by hand

Driving on its own, then a person asks for 5 m/s: it switches to manual and holds its limit of 0.2 m/s. When the commands stop, it rolls on about 10 cm and stays put.

## Not tested

A real vehicle, other rooms or routes, slopes, bumps, loose rugs, things lower than the lidar's beam, or crowds.

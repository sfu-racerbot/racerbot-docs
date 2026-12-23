# Lab 5: SLAM and Pure Pursuit

## I. Learning Goals

- SLAM
- Localization with Particle Filter
- Pure Pursuit Algorithm

## II. Pure Pursuit Implementation

The skeleton for the pure pursuit node is [here](pure_pursuit_node.cpp). When you're testing in the simulator, use the groud truth pose provided by the sim as the localization (`/ego_racecar/odom`).

As shown in the lecture, the curvature of the arc to track
can be calculated as:

$$\gamma=\frac{2|y|}{L^2}$$

You can set the map in `config/sim.yaml` accordingly:

| Track | `map_path` | `sx`, `sy`, `stheta` | Run |
| --- | --- | --- | --- |
| Levine | `'maps/levine_blocked'` | `-12.0`, `0.0`, `0.0` (the stock start pose) | three laps in a row, counter-clockwise |
| Spielberg | `'maps/Spielberg'` | `14.59`, `3.92`, `-2.877` | one lap, in the direction of its centerline |

You can use the provided centerline for [Levine](levine.csv) and [Speiolberg](spielberg.csv). You are free to reshape them, or make your own.

## III. Visualizing Waypoints

If you'd like to visualize the list of waypoints you have, and to visualize the current waypoint you're picking, you'll need to use the `visualization_msgs` messages and a visualizer such as RViz. You can find some information [here](http://wiki.ros.org/rviz/DisplayTypes/Marker).

## IV. Deliverables

Record a video of your car completing a run in the simulator using one of the tracks listed in the table above. The video should clearly demonstrate your Pure Pursuit implementation successfully following the selected path.

**Only the topics the lab needs:** Your nodes may read the simulator's localization (`/ego_racecar/odom`, `/tf`), `/scan` and `/initialpose`, and publish on `/drive`.

## Credits
Adapted from [f1tenth lab 5](https://github.com/f1tenth/f1tenth_lab5_template).

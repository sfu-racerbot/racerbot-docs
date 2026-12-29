# Roadmap

Throughout using `ROS 2`, you may find this [workflow](/resources/WORKFLOW.md) document to be very helpful.

## Module A: Introduction to ROS, RoboRacer & the Simulator

Introduces ROS 2, RoboRacer, autonomous vehicle fundamentals, and the simulation tools used throughout the course.

1. [Lecture 1](https://www.youtube.com/watch?v=v6w_zVHL8WQ)
    - [Lecture 1 Notes](notes/LECTURE-1.md)
2. [Tutorial 1](https://www.youtube.com/watch?v=EU-QaO6xTv4)
    - [Tutorial 1 Notes](notes/TUTORIAL-1.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Build practical ROS 2 skills by creating packages, publisher/subscriber nodes, launch files, and working with Docker-based development environments.

3. [Lab 1](labs/lab-1/)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Introduces range sensors and Time-to-Collision (TTC) based safety methods for detecting obstacles and implementing Automatic Emergency Braking (AEB).

4. [Lecture 2](https://www.youtube.com/watch?v=k4FQ-dZ0Lp8)
    - [Lecture 2 Notes](notes/LECTURE-2.md) ([This](notes/LECTURE-2.md#working-with-laser-scan-data) part is very helpful for lab 2)
5. [Tutorial 2](https://www.youtube.com/watch?v=eeV9XHYXMlI)
    - [Tutorial 2 Notes](notes/TUTORIAL-2.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Develop a ROS 2 safety node that uses LiDAR-based iTTC to detect imminent collisions and trigger Automatic Emergency Braking (AEB).

6. [Lab 2](labs/lab-2/)
    - Make sure you set up the [Official Workspace](https://github.com/sfu-racerbot/racerbot_ws) for this lab and for the future.

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Introduces state estimation, coordinate frames, rigid-body transformations, and ROS 2 TF2 for tracking and transforming poses and sensor data between reference frames.

7. [Lecture 3](https://www.youtube.com/watch?v=XwNsJFcSQx4)
    - [Lecture 3 Notes](notes/LECTURE-3.md) ([This](notes/LECTURE-3.md#rigid-body-transformations) part is very helpful for understanding the math)
8. [Tutorial 3](https://docs.google.com/presentation/d/1GjGW39ufWI3bDcy7rMcaRYin_11soNIzCh2CtzO7580/edit?slide=id.p#slide=id.p)
    - [Tutorial 3 Notes](notes/TUTORIAL-3.md)

## Module B: Reactive Methods

Introduces feedback control and PID-based wall following, along with the practical setup, calibration, and operation of the F1TENTH race car.

1. [Lecture 4](https://www.youtube.com/watch?v=qIpiqhO3ITY)
    - [Lecture 4 Notes](notes/LECTURE-4.md)
2. [Tutorial 4](https://docs.google.com/presentation/d/1UCK95gx2mgJhX8YmabORjkEsaA3jR8FudmndzV3sHY4/edit?slide=id.p#slide=id.p)
    - [Tutorial 4 Notes](notes/TUTORIAL-4.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Develop a PID-based autonomous wall-following controller that uses LiDAR measurements to estimate wall distance, compute steering, and adjust speed for safe driving.

3. [Lab 3](labs/lab-3/)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Introduces reactive obstacle avoidance using Follow-the-Gap, safety bubbles, disparity extension, and LiDAR-based speed control for fast, map-free navigation.

4. [Lecture 5](https://www.youtube.com/watch?v=5asfD-_Z9x8)
    - [Lecture 5 Notes](notes/LECTURE-5.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Implement a reactive Follow-the-Gap algorithm that processes LiDAR scans, identifies safe driving gaps, selects a target point, and autonomously navigates the car through obstacles.

5. [Lab 4](labs/lab-4/)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Introduces vehicle states, dynamics models, tire behavior, understeer/oversteer, and map representations for modeling, simulation, planning, and autonomous driving.

6. [Lecture 6](https://www.youtube.com/watch?v=8zr5NUS05cM)
    - [Lecture 6 Notes](notes/LECTURE-6.md)

## Module C: Mapping & Localization

Introduces probabilistic localization and state estimation using Bayes filters, Kalman filters, and particle filters to fuse odometry and LiDAR measurements for estimating vehicle pose.

1. [Lecture 7](https://youtu.be/kQi5IGzvr0c?si=89jK2Q1ja-OfM-Ym) & [Lecture 8](https://youtu.be/SRBdpoPl57Q?t=1266) (from time 21:05)
    - [Lecture 7 Notes](notes/LECTURE-7.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Introduces SLAM, occupancy grid mapping, Hector SLAM scan matching, particle filter localization, resampling, and AMCL with KLD sampling for accurate map-based vehicle localization.

2. [Lecture 8](https://www.youtube.com/watch?v=SRBdpoPl57Q)
    - [Lecture 8 Notes](notes/LECTURE-8.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Introduces graph-based SLAM, pose graphs, spatial constraints, loop closure, least-squares optimization, and scan matching methods for correcting accumulated localization and mapping errors.

3. [Lecture 9](https://docs.google.com/presentation/d/1F92eaq1z98yY0OkGX_mlp3luqChNwqkPMNsiXZcayqM/edit)
    - [Lecture 9 Notes](notes/LECTURE-9.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Set up and run `slam_toolbox` for 2D mapping, then configure and run the particle filter for map-based localization, including RViz2 visualization, map selection, and initial pose setup.

4. [Tutorial 5](https://docs.google.com/presentation/d/1NSLurHQVMVvQxcS9Ak_V12aZkTbiSgpLeReDgo2snoU/edit?slide=id.p#slide=id.p)
    - [Tutorial 5 Notes](notes/TUTORIAL-5.md)

## Module D: Planning & Control

Introduces Pure Pursuit path tracking, including lookahead-based goal selection, curvature and steering control, speed-dependent tuning, ROS integration, and the limitations of the kinematic model.

1. [Lecture 10](https://www.youtube.com/watch?v=x9s8J4ucgO0)
    - [Lecture 10 Notes](notes/LECTURE-10.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Implement a Pure Pursuit path-tracking algorithm that uses the car's pose and a sequence of waypoints to select a lookahead goal, calculate the required curvature and steering angle, and autonomously follow a reference path.

2. [Lab 5](labs/lab-5/)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

Introduces motion planning concepts, including configuration space and planning architectures. Covers PRM, MOP, and RRT algorithms, RRT-based race car planning, splines, curvature, clothoid optimization, and state lattices.

3. [Lecture 11](https://docs.google.com/presentation/d/1Q6z5NeoF2kP3zAuVbUPGw7dr8uE4zxZchvR-DGBkW8s/edit?usp=sharing)
    - [Lecture 11 Notes](notes/LECTURE-11.md)

<hr style="border-top: 1px dotted #bbb; background: transparent;">

4. Lab 6

## Module E: Vision

1. Lecture 12

<hr style="border-top: 1px dotted #bbb; background: transparent;">

2. Lecture 13

<hr style="border-top: 1px dotted #bbb; background: transparent;">

3. Lab 7

## Module F: Special Topics

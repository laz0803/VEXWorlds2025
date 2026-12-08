# VEX V5 World Championship Finalist — Autonomous Control & Odometry System

> **Competition Result:** 2nd Place (World Finalist), 2025 VEX Robotics World Championship (High Stakes)

## Overview
This repository contains the C++ autonomous navigation, localization, and closed-loop motion control codebase developed for our 2024–2025 VEX V5 competition robot. Designed for deterministic 15-second autonomous routines and 60-second Programming Skills runs, the system integrates real-time sensor fusion with custom trajectory-tracking controllers to maintain sub-inch positional accuracy under high-speed drivetrain dynamics.

## Core Software Architecture
* **Odometry & State Estimation:** Real-time $(x, y, \theta)$ pose tracking combining unpowered dead-wheel quadrature/rotation encoders with inertial measurement unit (IMU) heading fusion to eliminate wheel-slip drift.
* **Closed-Loop Motion Control:** Custom lateral, angular, and swing PID controllers with slew-rate limiting, integral anti-windup, and exit-condition settling thresholds.
* **Path Following & Trajectory Generation:** Pure Pursuit / boomerang path-following algorithms enabling smooth multi-waypoint splines, dynamic lookahead distance scaling, and simultaneous subsystem actuation during transit.
* **Subsystem State Machines:** Non-blocking asynchronous tasks for intake, pneumatic/motorized clamp actuation, and optical/distance sensor color-sorting and scoring verification.

## Author
Lawrence Zhao — Team Captain & Lead Programmer (2024–2025 Season)

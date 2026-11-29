# Robotic-Arm
Simple Robotic Arm simulator
# Robotic Arm Builder

An open-source C++ project focused on building, modelling and simulating robotic manipulators from the ground up.

The goal is to develop an interactive 3D environment where users can construct robotic arms, configure joints and links, and explore the mathematics behind robotic motion.

## Project Overview

Robotic Arm Builder is a personal robotics software project developed using C++. It aims to combine 3D visualization, mathematical modelling and robotics algorithms into a single application.

Rather than relying entirely on existing robotics simulation frameworks, the objective is to implement the core modelling and kinematics functionality independently.

## Current Features

- 3D visualization using raylib
- Three-link planar robotic arm model
- Three revolute joints
- Forward kinematics using homogeneous transformation matrices
- End-effector position calculation using Eigen
- CMake-based project configuration

## Technology Stack

| Technology | Purpose |
|---|---|
| C++17 | Core application |
| raylib | 3D visualization |
| Eigen | Linear algebra and transformations |
| CMake | Build system |
| Git | Version control |

## Project Structure

```text
RoboticArmBuilder/
├── external/
│   └── eigen/
├── include/
│   └── Robot.h
├── src/
│   ├── main.cpp
│   └── Robot.cpp
├── assets/
├── tests/
├── CMakeLists.txt
└── README.md
```

## Development Roadmap

The project is being developed incrementally.

- [x] Initial C++ project setup
- [x] 3D visualization environment
- [x] Three-link planar robot model
- [x] Forward kinematics implementation
- [ ] Interactive joint angle control
- [ ] Visual representation of robotic links and joints
- [ ] Inverse kinematics
- [ ] User-configurable link dimensions and joint limits
- [ ] Trajectory generation and visualization
- [ ] Collision detection
- [ ] Robot model export (URDF)
- [ ] Dynamic simulation

## Project Status

<em>Early development — core architecture and forward kinematics are currently being implemented.</em>

## Motivation

The project is intended as a practical exploration of robotics, rigid-body transformations, kinematics and 3D simulation, with an emphasis on understanding and implementing the underlying engineering concepts.

## License

To be determined.

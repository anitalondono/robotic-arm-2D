# 2D Robotic Arm Simulation – Robotics Guide

This project was developed as part of a **Robotics course guide**.  
It focuses on the simulation of a **2D robotic arm** and its motion using different configurations.

---

## Description

The project simulates the movement of a planar robotic arm in **four configurations**:

- 2 DOF – Elbow Up  
- 2 DOF – Elbow Down  
- 3 DOF – Elbow Up  
- 3 DOF – Elbow Down  

The robotic arm follows predefined trajectories to **draw letters in a 2D workspace**, applying fundamental concepts of **ROBOTICS**, especially inverse kinematics.

---

## Project Structure

The project is composed of **6 main function files**:

- `setupPlane.m`  
  Configures the visualization environment (axes, grid, and style).

- `draw_letters.m`  
  Defines and plots the coordinate points of the letters to be drawn.

- `draw_circles.m`  
  Draws the workspace limits for the 2DOF robotic arm.

- `draw_circles3.m`  
  Draws the workspace limits for the 3DOF robotic arm.

- `mov2ar.m`  
  Simulates the motion of the 2DOF robotic arm using inverse kinematics.

- `mov3ar.m`  
  Simulates the motion of the 3DOF robotic arm, including wrist movement.

Additionally:

- `arm_main.m`  
  Main script that executes all simulations.



## How to Run

To run the project:

1. Open MATLAB  
2. Open the project folder  
3. Run the main script:

```matlab
arm_main.m
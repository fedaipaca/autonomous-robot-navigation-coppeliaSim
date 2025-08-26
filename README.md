# Robotics Simulation with CoppeliaSim

## Overview

This project is a robotics simulation framework that uses the CoppeliaSim (formerly V-REP) environment to simulate and control a robot. It includes implementations of pathfinding algorithms, sensor data processing, and robot control. The primary goal of this project is to demonstrate and test autonomous navigation and control of a robot in a simulated environment.

## Features

- **CoppeliaSim Integration**: Communicates with the CoppeliaSim environment using the remote Python API.
- **Pathfinding Algorithms**: Implements the A* and D* Lite search algorithms for path planning.
- **Robot Control**: Includes a Stanley controller for path tracking.
- **Sensor Processing**: Capable of handling data from IR and vision sensors.
- **Simulation Control**: Provides functionalities to start, pause, and stop the simulation.

## File Descriptions

- `main.py`: The main script to run the simulation. It initializes the connection to CoppeliaSim, controls the robot's movement, and processes sensor data.
- `a_star.py`: Contains the implementation of the A* pathfinding algorithm.
- `d_star.py`: Contains the implementation of the D* Lite pathfinding algorithm.
- `stanley_controller.py`: Implements the Stanley controller for vehicle path tracking.
- `sim.py`: A Python wrapper for the CoppeliaSim remote API functions, allowing interaction with the simulation.
- `simConst.py`: Defines constants used by the CoppeliaSim remote API.
- `indoor.ttt`: The CoppeliaSim scene file for the indoor environment.
- `remoteApi.dll`: The dynamic link library required for the remote API to function on Windows.

## Requirements

- Python 3.x
- CoppeliaSim
- NumPy
- Matplotlib
- OpenCV (`cv2`)

## How to Run

1.  **Open the Scene**: Launch CoppeliaSim and open the `indoor.ttt` scene file.
2.  **Run the Simulation**: Start the simulation in CoppeliaSim.
3.  **Execute the Main Script**: Run the `main.py` script to connect to the simulation and start the robot's control loop.

    ```bash
    python main.py
    ```

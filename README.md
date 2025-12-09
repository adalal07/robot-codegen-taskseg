# Robot Trajectory Simulation with Robosuite

This project provides tools to run Python robot trajectory scripts in robosuite simulations using the Franka Emika (Panda) robot and generate videos of the execution.

## Overview

The system consists of:
- **`run_simulation.py`**: Main script that executes trajectory scripts in robosuite
- **`robosuite_simulator.py`**: Wrapper that bridges trajectory script API to robosuite commands
- **`video_recorder.py`**: Handles video recording from the simulation
- **`tape_on_tape.py`**: Example trajectory script

## Installation

1. Install dependencies:
```bash
pip install -r requirements.txt
```
## Usage


Run a trajectory script and generate a video:

```bash
python run_simulation.py place_tape_on_tape.py --output-video output.mp4
```

### Command Line Options

- `trajectory_script`: Path to the Python trajectory script to execute (required)
- `--output-video`: Output video file path (default: `robot_trajectory.mp4`)
- `--headless`: Run simulation without GUI (useful for headless servers)
- `--camera-name`: Camera name for recording (default: `frontview`)
- `--control-frequency`: Control frequency in Hz (default: 20)

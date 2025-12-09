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

2. Ensure you have MuJoCo installed (required by robosuite):
```bash
# MuJoCo is typically installed automatically with robosuite, but you may need:
pip install mujoco
```

## Usage

### Basic Usage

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
- `--render-frequency`: Render frequency in Hz (default: 20)

### Examples

1. **Run with GUI (interactive)**:
```bash
python run_simulation.py place_tape_on_tape.py
```

2. **Run headless (no GUI)**:
```bash
python run_simulation.py place_tape_on_tape.py --headless --output-video my_trajectory.mp4
```

3. **Use different camera**:
```bash
python run_simulation.py place_tape_on_tape.py --camera-name agentview --output-video agent_view.mp4
```

## Trajectory Script API

Your trajectory scripts should use the following functions (which are automatically provided by the simulator):

### `get_object_pose(object_name)`
Returns the pose of an object in the scene.
- **Args**: `object_name` (str) - Name of the object
- **Returns**: `(position, quaternion, additional_info)`
  - `position`: numpy array `[x, y, z]`
  - `quaternion`: numpy array `[x, y, z, w]`
  - `additional_info`: None (for compatibility)

### `sample_grasp_pose(object_pos)`
Samples a grasp pose for an object (top-down by default).
- **Args**: `object_pos` - numpy array `[x, y, z]`
- **Returns**: `(position, quaternion)`

### `goto_pose(position, quaternion, z_approach=0.0)`
Moves the robot end-effector to a target pose.
- **Args**:
  - `position`: numpy array `[x, y, z]`
  - `quaternion`: numpy array `[x, y, z, w]`
  - `z_approach`: If > 0, first moves to position + `[0, 0, z_approach]`

### `close_gripper()`
Closes the gripper.

### `open_gripper()`
Opens the gripper.

## Example Trajectory Script

See `place_tape_on_tape.py` for a complete example that:
1. Gets object poses using perception
2. Plans a grasp trajectory
3. Executes pick and place operations
4. Returns to a safe position

## Video Output

Videos are saved in MP4 format by default. The video captures the robot's motion from the specified camera view. The recording automatically starts when the trajectory execution begins and stops when it completes.

## Troubleshooting

### Import Errors
If you get import errors for `robosuite`, ensure it's installed:
```bash
pip install robosuite
```

### MuJoCo Errors
If you encounter MuJoCo-related errors, you may need to install MuJoCo separately:
```bash
pip install mujoco
```

### Video Not Saving
- Ensure OpenCV is installed: `pip install opencv-python`
- Check that the output directory is writable
- Verify the camera name exists in the environment

### Robot Not Moving
- Check that your trajectory script is calling `goto_pose()` correctly
- Verify the target positions are within the robot's workspace
- Ensure the environment has been properly initialized

## Notes

- The simulator uses Operational Space Control (OSC) by default
- Position coordinates are in meters, relative to the robot base
- The default environment is "Lift" - you can modify `robosuite_simulator.py` to use different environments
- Video recording happens automatically during trajectory execution


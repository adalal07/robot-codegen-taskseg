#!/usr/bin/env python3
"""
Main simulation runner for executing robot trajectory scripts in robosuite.

This script takes a trajectory Python script and runs it in a robosuite simulation
with the Franka Emika robot, then outputs a video of the execution.
"""

import sys
import os
import argparse
import importlib.util
from pathlib import Path
import numpy as np
import time

from robosuite_simulator import RobosuiteSimulator
from video_recorder import VideoRecorder


def load_trajectory_script(script_path):
    """
    Dynamically load a trajectory script module.
    
    Args:
        script_path: Path to the Python trajectory script
        
    Returns:
        The loaded module
    """
    script_path = Path(script_path).resolve()
    
    if not script_path.exists():
        raise FileNotFoundError(f"Trajectory script not found: {script_path}")
    
    # Load the module
    spec = importlib.util.spec_from_file_location("trajectory_script", script_path)
    if spec is None or spec.loader is None:
        raise ImportError(f"Could not load trajectory script: {script_path}")
    
    module = importlib.util.module_from_spec(spec)
    
    # Inject the simulator into the module's namespace before loading
    # This allows the trajectory script to use robosuite functions
    sys.modules["trajectory_script"] = module
    
    spec.loader.exec_module(module)
    
    return module


def main():
    parser = argparse.ArgumentParser(
        description="Run a robot trajectory script in robosuite simulation"
    )
    parser.add_argument(
        "trajectory_script",
        type=str,
        help="Path to the Python trajectory script to execute"
    )
    parser.add_argument(
        "--output-video",
        type=str,
        default="robot_trajectory.mp4",
        help="Output video file path (default: robot_trajectory.mp4)"
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run simulation in headless mode (no GUI)"
    )
    parser.add_argument(
        "--camera-name",
        type=str,
        default="frontview",
        help="Camera name for video recording (default: frontview)"
    )
    parser.add_argument(
        "--control-frequency",
        type=int,
        default=20,
        help="Control frequency in Hz (default: 20)"
    )
    parser.add_argument(
        "--render-frequency",
        type=int,
        default=20,
        help="Render frequency in Hz (default: 20)"
    )
    
    args = parser.parse_args()
    
    print("=" * 70)
    print("ROBOSUITE TRAJECTORY SIMULATION RUNNER")
    print("=" * 70)
    print(f"Trajectory script: {args.trajectory_script}")
    print(f"Output video: {args.output_video}")
    print(f"Headless mode: {args.headless}")
    print("=" * 70)
    print()
    
    # Initialize simulator
    print("Initializing robosuite simulator...")
    simulator = RobosuiteSimulator(
        headless=args.headless,
        control_freq=args.control_frequency,
        render_freq=args.render_frequency
    )
    
    # Initialize video recorder with auto-capture
    print("Initializing video recorder...")
    from video_recorder import AutoCaptureVideoRecorder
    recorder = AutoCaptureVideoRecorder(
        simulator.env,
        camera_name=args.camera_name,
        output_path=args.output_video
    )
    
    try:
        # Load trajectory script
        print(f"Loading trajectory script: {args.trajectory_script}")
        trajectory_module = load_trajectory_script(args.trajectory_script)
        
        # Inject simulator into the module namespace
        # This replaces the mock functions with real robosuite calls
        trajectory_module.get_object_pose = simulator.get_object_pose
        trajectory_module.sample_grasp_pose = simulator.sample_grasp_pose
        trajectory_module.goto_pose = simulator.goto_pose
        trajectory_module.close_gripper = simulator.close_gripper
        trajectory_module.open_gripper = simulator.open_gripper
        
        # Start video recording (this installs the hook)
        recorder.start_recording()
        
        print("\n" + "=" * 70)
        print("EXECUTING TRAJECTORY")
        print("=" * 70)
        
        # Execute the trajectory script's main block
        # We need to re-execute the script with the updated namespace
        # that includes our robosuite functions
        script_code = open(args.trajectory_script).read()
        
        # Create execution namespace with all necessary imports and functions
        exec_namespace = {
            '__name__': '__main__',
            '__file__': args.trajectory_script,
            'np': np,
            'time': time,
            'get_object_pose': simulator.get_object_pose,
            'sample_grasp_pose': simulator.sample_grasp_pose,
            'goto_pose': simulator.goto_pose,
            'close_gripper': simulator.close_gripper,
            'open_gripper': simulator.open_gripper,
        }
        
        # Execute the script
        exec(script_code, exec_namespace)
        
        print("\n" + "=" * 70)
        print("TRAJECTORY EXECUTION COMPLETE")
        print("=" * 70)
        
        # Stop recording and save video
        print(f"\nSaving video to: {args.output_video}")
        recorder.stop_and_save()
        
        print("\n" + "=" * 70)
        print("SIMULATION COMPLETE")
        print(f"Video saved to: {args.output_video}")
        print("=" * 70)
        
    except KeyboardInterrupt:
        print("\n\nSimulation interrupted by user")
        recorder.stop_and_save()
        sys.exit(1)
    except Exception as e:
        print(f"\n\nError during simulation: {e}")
        import traceback
        traceback.print_exc()
        recorder.stop_and_save()
        sys.exit(1)
    finally:
        simulator.close()


if __name__ == "__main__":
    main()


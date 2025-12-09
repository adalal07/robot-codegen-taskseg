"""
Robosuite simulator wrapper that provides a robot interface compatible
with the trajectory script's mock API.
"""

import numpy as np
import time
from scipy.spatial.transform import Rotation as R

try:
    import robosuite as suite
    from robosuite.wrappers import VisualizationWrapper
    ROBOSUITE_AVAILABLE = True
except ImportError:
    ROBOSUITE_AVAILABLE = False
    print("Warning: robosuite not installed. Install with: pip install robosuite")

# Import custom environment
try:
    from tape_stacking_env import TapeStackingEnv
    TAPE_STACKING_ENV_AVAILABLE = True
except ImportError:
    TAPE_STACKING_ENV_AVAILABLE = False
    print("Warning: Custom tape stacking environment not available")


class RobosuiteSimulator:
    """
    Wrapper around robosuite that provides a simple API matching
    the trajectory script's mock robot interface.
    """
    
    def __init__(
        self,
        headless=False,
        control_freq=20,
        render_freq=20,
        env_name="TapeStacking",
        robot_name="Panda"
    ):
        """
        Initialize the robosuite environment.
        
        Args:
            headless: If True, run without GUI
            control_freq: Control frequency in Hz
            render_freq: Render frequency in Hz
            env_name: Name of the robosuite environment
            robot_name: Name of the robot (should be "Panda" for Franka Emika)
        """
        if not ROBOSUITE_AVAILABLE:
            raise ImportError(
                "robosuite is not installed. Install with: pip install robosuite"
            )
        
        self.headless = headless
        self.control_freq = control_freq
        self.render_freq = render_freq
        
        # Create environment
        # Use custom TapeStacking environment if available, otherwise use standard environments
        if env_name == "TapeStacking" and TAPE_STACKING_ENV_AVAILABLE:
            print("Using custom TapeStacking environment")
            self.env = TapeStackingEnv(
                robots=robot_name,
                has_renderer=not headless,
                has_offscreen_renderer=True,  # Needed for video recording
                use_camera_obs=True,
                use_object_obs=True,
                control_freq=control_freq,
                camera_names=["frontview", "agentview"],
                camera_heights=256,
                camera_widths=256,
                horizon=10000,  # Very long horizon to prevent termination
            )
        else:
            # Use standard robosuite environments
            try:
                self.env = suite.make(
                    env_name=env_name if env_name != "TapeStacking" else "Lift",
                    robots=robot_name,
                    has_renderer=not headless,
                    has_offscreen_renderer=True,  # Needed for video recording
                    use_camera_obs=True,
                    use_object_obs=True,
                    control_freq=control_freq,
                    #render_freq=render_freq,
                    camera_names=["frontview", "agentview"],
                    camera_heights=256,
                    camera_widths=256,
                    horizon=10000,  # Very long horizon to prevent termination
                )
            except Exception as e:
                print(f"Warning: Environment creation failed: {e}")
                # Fallback to Lift
                self.env = suite.make(
                    env_name="Lift",
                    robots=robot_name,
                    has_renderer=not headless,
                    has_offscreen_renderer=True,
                    use_camera_obs=True,
                    use_object_obs=True,
                    control_freq=control_freq,
                    camera_names=["frontview", "agentview"],
                    camera_heights=256,
                    camera_widths=256,
                    horizon=10000,
                )
        
        # Wrap with visualization if not headless
        if not headless:
            self.env = VisualizationWrapper(self.env)
        
        # Reset environment
        self.env.reset()
        
        # Store object positions (for get_object_pose) - these are relative to table
        # Table is at z=0.8, so objects are at z=0.8 + 0.025 = 0.825
        # But we'll query from simulation, so these are fallbacks
        self.object_positions = {
            "tape_roll_1": np.array([0.3, -0.2, 0.8 + 0.025]),  # Add table height
            "tape_roll_2": np.array([0.3, 0.2, 0.8 + 0.025]),  # Add table height
            "tape roll": np.array([0.3, -0.2, 0.8 + 0.025]),  # Alias for tape_roll_1
            "another tape roll": np.array([0.3, 0.2, 0.8 + 0.025]),  # Alias for tape_roll_2
        }
        
        # Store object bounding box extents [width, height, depth] in meters
        self.object_extents = {
            "tape_roll_1": np.array([0.05, 0.05, 0.05]),  # 5cm cube (approximate)
            "tape_roll_2": np.array([0.05, 0.05, 0.05]),
            "tape roll": np.array([0.05, 0.05, 0.05]),
            "another tape roll": np.array([0.05, 0.05, 0.05]),
        }
        
        # Store current gripper state
        self.gripper_open = True
        
        print(f"Robosuite environment initialized: {env_name} with {robot_name}")
    
    def get_object_pose(self, object_name, return_bbox_extent=False):
        """
        Get the pose of an object in the scene.
        This matches the trajectory script's API.
        
        Args:
            object_name: Name of the object
            return_bbox_extent: If True, also return bounding box extent
            
        Returns:
            If return_bbox_extent=False:
                position: [x, y, z] array
                quaternion: [x, y, z, w] array
                additional_info: None (for compatibility)
            If return_bbox_extent=True:
                position: [x, y, z] array
                quaternion: [x, y, z, w] array
                bbox_extent: [width, height, depth] array
        """
        print(f"[System] Perception active: Scanning for '{object_name}'...")
        
        # Try to get from environment first (if objects exist in simulation)
        try:
            if hasattr(self.env, 'sim') and hasattr(self.env.sim, 'data'):
                # Map object names to environment object names (Stack env uses cubeA, cubeB)
                env_obj_map = {
                    "tape_roll_1": "cubeA",
                    "tape_roll_2": "cubeB",
                    "tape roll": "cubeA",
                    "another tape roll": "cubeB",
                }
                
                env_obj_name = env_obj_map.get(object_name)
                if env_obj_name:
                    try:
                        body_id = self.env.sim.model.body_name2id(env_obj_name)
                        pos = self.env.sim.data.body_xpos[body_id].copy()
                        # Get orientation
                        rot_matrix = self.env.sim.data.body_xmat[body_id].reshape(3, 3)
                        rot = R.from_matrix(rot_matrix)
                        quat = rot.as_quat()  # [x, y, z, w]
                        
                        print(f"  -> Found object '{object_name}' (env: {env_obj_name}) at world position: {pos}")
                        
                        if return_bbox_extent:
                            # Get object size from model
                            geom_id = self.env.sim.model.body_geomadr[body_id]
                            if geom_id >= 0:
                                size = self.env.sim.model.geom_size[geom_id]
                                # Convert to [width, height, depth] format
                                extent = np.array([size[0]*2, size[1]*2, size[2]*2])
                            else:
                                extent = self.object_extents.get(object_name, np.array([0.05, 0.05, 0.05]))
                            return pos, quat, extent
                        else:
                            return pos, quat, None
                    except:
                        # Fall through to default positions
                        pass
        except:
            pass
        
        # Fallback to stored positions
        if object_name in self.object_positions:
            pos = self.object_positions[object_name]
            # Default orientation (identity quaternion)
            quat = np.array([0, 0, 0, 1])  # [x, y, z, w]
            
            if return_bbox_extent:
                extent = self.object_extents.get(object_name, np.array([0.05, 0.05, 0.05]))
                return pos, quat, extent
            else:
                return pos, quat, None
        else:
            raise ValueError(f"Object '{object_name}' not found.")
    
    def sample_grasp_pose(self, object_pos):
        """
        Sample a grasp pose for an object.
        Returns a top-down grasp pose.
        
        Args:
            object_pos: [x, y, z] position of the object
            
        Returns:
            position: [x, y, z] grasp position
            quaternion: [x, y, z, w] grasp orientation
        """
        # Top-down grasp: gripper pointing down
        # In Franka's coordinate system, this is typically a rotation
        # around the y-axis by 180 degrees
        # Quaternion for top-down: [0, 1, 0, 0] or [1, 0, 0, 0] depending on convention
        top_down_quat = np.array([1.0, 0.0, 0.0, 0.0])  # [x, y, z, w]
        return object_pos, top_down_quat
    
    def goto_pose(self, position, quaternion, z_approach=0.0):
        """
        Move the robot end-effector to a target pose.
        
        Args:
            position: [x, y, z] target position
            quaternion: [x, y, z, w] target orientation
            z_approach: If > 0, first move to position + [0, 0, z_approach]
        """
        # Get current position for debugging
        current_pos = self._get_eef_position()
        print(f"  -> Current EEF position: {current_pos}")
        print(f"  -> Target position: {position}")
        print(f"  -> Distance to target: {np.linalg.norm(position - current_pos):.3f}m")
        
        if z_approach > 0:
            approach_pos = position + np.array([0, 0, z_approach])
            print(f"  -> Moving to APPROACH position: {approach_pos} (z_approach={z_approach})")
            self._move_to_pose(approach_pos, quaternion)
        
        print(f"  -> Moving to TARGET position:   {position}")
        self._move_to_pose(position, quaternion)
    
    def _move_to_pose(self, target_pos, target_quat):
        """
        Internal method to move robot to a pose using position control.
        
        Args:
            target_pos: [x, y, z] target position
            target_quat: [x, y, z, w] target orientation
        """
        # Get current end-effector pose
        current_ee_pos = self._get_eef_position()
        
        current_ee_quat = self._get_eef_quaternion()
        
        # Debug: print current and target
        distance = np.linalg.norm(target_pos - current_ee_pos)
        print(f"    _move_to_pose: current={current_ee_pos}, target={target_pos}, distance={distance:.3f}m")
        
        # Convert quaternion to rotation matrix for control
        # Input quat is [x, y, z, w], scipy expects [w, x, y, z]
        target_rot = R.from_quat([target_quat[3], target_quat[0], target_quat[1], target_quat[2]])
        target_rot_matrix = target_rot.as_matrix()
        
        # Calculate trajectory length
        steps = max(20, int(distance * 200))  # More steps for smoother motion
        steps = min(steps, 200)  # Cap at 200 steps
        print(f"    _move_to_pose: using {steps} steps")
        
        for i in range(steps):
            # Interpolate position
            alpha = (i + 1) / steps
            interp_pos = current_ee_pos + alpha * (target_pos - current_ee_pos)
            
            # Interpolate orientation using SLERP
            current_rot = R.from_quat([
                current_ee_quat[3], current_ee_quat[0], 
                current_ee_quat[1], current_ee_quat[2]
            ])
            
            # Use scipy's Slerp for proper quaternion interpolation
            from scipy.spatial.transform import Slerp
            key_times = [0, 1]
            key_rots = R.from_quat([
                [current_ee_quat[3], current_ee_quat[0], current_ee_quat[1], current_ee_quat[2]],
                [target_quat[3], target_quat[0], target_quat[1], target_quat[2]]
            ])
            slerp = Slerp(key_times, key_rots)
            interp_rot = slerp([alpha])[0]
            
            # Get current end-effector position for delta calculation
            current_ee_pos_now = self._get_eef_position()
            
            # Convert to control format
            # The environment uses OSC (Operational Space Control) by default
            # Action format: [dx, dy, dz, droll, dpitch, dyaw, gripper]
            action = np.zeros(7)
            
            # Position delta (in robot base frame)
            action[:3] = target_pos - current_ee_pos_now
            
            # Scale down if too large
            max_pos_delta = 0.05  # 5cm per step
            pos_delta_norm = np.linalg.norm(action[:3])
            if pos_delta_norm > max_pos_delta:
                action[:3] = action[:3] / pos_delta_norm * max_pos_delta
            
            # Orientation delta (convert to euler angles)
            try:
                current_rot_now = R.from_quat([
                    self._get_eef_quaternion()[3],
                    self._get_eef_quaternion()[0],
                    self._get_eef_quaternion()[1],
                    self._get_eef_quaternion()[2]
                ])
            except:
                current_rot_now = current_rot
            
            # Calculate orientation error
            rot_error = target_rot * current_rot_now.inv()
            euler_error = rot_error.as_euler('xyz')
            
            # Scale orientation delta
            max_rot_delta = 0.1  # radians
            rot_delta_norm = np.linalg.norm(euler_error)
            if rot_delta_norm > max_rot_delta:
                euler_error = euler_error / rot_delta_norm * max_rot_delta
            
            action[3:6] = euler_error
            
            # Gripper action (keep current state)
            action[6] = 1.0 if self.gripper_open else -1.0
            
            # Clip action to valid range
            action = np.clip(action, -1, 1)
            
            # Step environment with error handling for terminated episodes
            try:
                obs, reward, done, info = self.env.step(action)
                # If episode terminated, reset to continue
                if done:
                    print("  -> Episode done, resetting environment to continue...")
                    obs = self.env.reset()
                    # Re-position objects after reset
                    try:
                        if hasattr(self.env, 'sim'):
                            self.env.sim.data.set_joint_qpos(
                                "cubeA_joint0",
                                np.concatenate([[0.3, -0.2, 0.825], [1, 0, 0, 0]])
                            )
                            self.env.sim.data.set_joint_qpos(
                                "cubeB_joint0",
                                np.concatenate([[0.3, 0.2, 0.825], [1, 0, 0, 0]])
                            )
                            self.env.sim.forward()
                    except:
                        pass
            except ValueError as e:
                if "terminated episode" in str(e) or "executing action in terminated" in str(e):
                    # Episode terminated, reset to continue
                    print("  -> Episode terminated, resetting environment...")
                    obs = self.env.reset()
                    # Re-position objects after reset
                    try:
                        if hasattr(self.env, 'sim'):
                            self.env.sim.data.set_joint_qpos(
                                "cubeA_joint0",
                                np.concatenate([[0.3, -0.2, 0.825], [1, 0, 0, 0]])
                            )
                            self.env.sim.data.set_joint_qpos(
                                "cubeB_joint0",
                                np.concatenate([[0.3, 0.2, 0.825], [1, 0, 0, 0]])
                            )
                            self.env.sim.forward()
                    except:
                        pass
                    # Step again after reset
                    obs, reward, done, info = self.env.step(action)
                    if done:
                        obs = self.env.reset()
                else:
                    raise
            
            # Render if not headless
            if not self.headless:
                self.env.render()
            
            # Small delay for smooth motion
            time.sleep(1.0 / self.control_freq)
            
            # Check if we're close enough to target
            if i > 10:  # Give it a few steps to start moving
                try:
                    current_pos_check = self._get_eef_position()
                    if np.linalg.norm(target_pos - current_pos_check) < 0.01:  # 1cm tolerance
                        break
                except:
                    pass
    
    def _get_eef_position(self):
        """
        Get current end-effector position from the environment.
        """
        try:
            # Try to get from observations first (most reliable)
            obs = self.env._get_observations()
            if 'robot0_eef_pos' in obs:
                return obs['robot0_eef_pos']
        except:
            pass
        
        try:
            # Try to get from robot's hand pose
            if hasattr(self.env, 'robots') and len(self.env.robots) > 0:
                robot = self.env.robots[0]
                if hasattr(robot, '_hand_pose'):
                    # _hand_pose is [x, y, z, qw, qx, qy, qz]
                    return robot._hand_pose[:3]
        except:
            pass
        
        try:
            # Try environment attribute
            if hasattr(self.env, '_eef_xpos'):
                return self.env._eef_xpos
        except:
            pass
        
        # Default position (home position)
        return np.array([0.5, 0, 0.8])
    
    def _get_eef_quaternion(self):
        """
        Get current end-effector quaternion from the environment.
        """
        try:
            # Try to get from observations first (most reliable)
            obs = self.env._get_observations()
            if 'robot0_eef_quat' in obs:
                quat = obs['robot0_eef_quat']
                # robosuite returns [w, x, y, z], convert to [x, y, z, w]
                if len(quat) == 4:
                    return np.array([quat[1], quat[2], quat[3], quat[0]])
                return quat
        except:
            pass
        
        try:
            # Try to get from robot's hand pose
            if hasattr(self.env, 'robots') and len(self.env.robots) > 0:
                robot = self.env.robots[0]
                if hasattr(robot, '_hand_pose'):
                    # _hand_pose is [x, y, z, qw, qx, qy, qz]
                    hand_pose = robot._hand_pose
                    if len(hand_pose) >= 7:
                        # Convert from [x, y, z, qw, qx, qy, qz] to [x, y, z, w]
                        return np.array([hand_pose[4], hand_pose[5], hand_pose[6], hand_pose[3]])
        except:
            pass
        
        try:
            # Try to get from mujoco simulation directly
            if hasattr(self.env, 'sim'):
                # Get gripper body name (varies by robot)
                robot = self.env.robots[0]
                # Try common end-effector body names
                eef_names = ['right_hand', 'gripper0', 'end_effector', 'ee_link']
                eef_body_id = None
                
                for name in eef_names:
                    try:
                        eef_body_id = self.env.sim.model.body_name2id(name)
                        break
                    except:
                        continue
                
                # If not found, try to get from robot's gripper
                if eef_body_id is None and hasattr(robot, 'gripper'):
                    try:
                        gripper_body = robot.gripper.root_body
                        eef_body_id = self.env.sim.model.body_name2id(gripper_body)
                    except:
                        pass
                
                if eef_body_id is not None:
                    # Get rotation matrix
                    rot_matrix = self.env.sim.data.body_xmat[eef_body_id].reshape(3, 3)
                    # Convert to quaternion
                    rot = R.from_matrix(rot_matrix)
                    quat = rot.as_quat()  # [x, y, z, w]
                    return quat
        except:
            pass
        
        # Default identity quaternion
        return np.array([0, 0, 0, 1])
    
    def close_gripper(self):
        """Close the gripper."""
        print("  -> ACTION: Closing Gripper")
        self.gripper_open = False
        
        # Execute gripper close action
        for _ in range(10):  # Multiple steps to ensure gripper closes
            action = np.zeros(7)
            action[6] = -1.0  # Close gripper
            try:
                obs, reward, done, info = self.env.step(action)
                if done:
                    obs = self.env.reset()
            except ValueError as e:
                if "terminated episode" in str(e):
                    obs = self.env.reset()
                    obs, reward, done, info = self.env.step(action)
                else:
                    raise
            
            if not self.headless:
                self.env.render()
            
            time.sleep(1.0 / self.control_freq)
    
    def open_gripper(self):
        """Open the gripper."""
        print("  -> ACTION: Opening Gripper")
        self.gripper_open = True
        
        # Execute gripper open action
        for _ in range(10):  # Multiple steps to ensure gripper opens
            action = np.zeros(7)
            action[6] = 1.0  # Open gripper
            try:
                obs, reward, done, info = self.env.step(action)
                if done:
                    obs = self.env.reset()
            except ValueError as e:
                if "terminated episode" in str(e):
                    obs = self.env.reset()
                    obs, reward, done, info = self.env.step(action)
                else:
                    raise
            
            if not self.headless:
                self.env.render()
            
            time.sleep(1.0 / self.control_freq)
    
    def close(self):
        """Close the environment."""
        if hasattr(self, 'env'):
            self.env.close()


"""
Custom robosuite environment for tape roll stacking task.
This environment has two tape roll objects that can be stacked.
Uses robosuite's Stack environment as a base and modifies it.
"""

import numpy as np

try:
    import robosuite as suite
    from robosuite.environments.manipulation.stack import Stack
    ROBOSUITE_AVAILABLE = True
except ImportError:
    ROBOSUITE_AVAILABLE = False


def create_tape_stacking_env(robots="Panda", **kwargs):
    """
    Create a tape stacking environment using robosuite's Stack environment.
    We'll modify it to have two tape roll-like objects.
    """
    if not ROBOSUITE_AVAILABLE:
        raise ImportError("robosuite is not installed")
    
    # Use Stack environment as base - it's designed for stacking tasks
    # We'll modify object positions after creation
    env = suite.make(
        env_name="Stack",
        robots=robots,
        has_renderer=kwargs.get("has_renderer", False),
        has_offscreen_renderer=kwargs.get("has_offscreen_renderer", True),
        use_camera_obs=kwargs.get("use_camera_obs", True),
        use_object_obs=kwargs.get("use_object_obs", True),
        control_freq=kwargs.get("control_freq", 20),
        camera_names=kwargs.get("camera_names", ["frontview", "agentview"]),
        camera_heights=kwargs.get("camera_heights", 256),
        camera_widths=kwargs.get("camera_widths", 256),
        horizon=kwargs.get("horizon", 10000),
    )
    
    # Store original reset method BEFORE creating wrapper
    original_reset = env.reset
    
    # Modify object positions to match our tape roll positions
    # Stack environment has objects named "cubeA" and "cubeB" by default
    def reset_with_tape_positions():
        """Reset environment with tape roll positions"""
        # Call the ORIGINAL reset method, not the overridden one
        obs = original_reset()
        
        # Set object positions to match tape roll locations
        # Position 1: [0.3, -0.2, 0.025] relative to table (table is at z=0.8, so world z=0.825)
        # Position 2: [0.3, 0.2, 0.025] relative to table
        # cubeA = red (first tape roll, will be picked up)
        # cubeB = green (second tape roll, target)
        
        try:
            # Change cube colors: cubeA to red, cubeB to green
            try:
                cubeA_geom_id = env.sim.model.geom_name2id("cubeA")
                cubeB_geom_id = env.sim.model.geom_name2id("cubeB")
                # Set colors: RGBA format
                env.sim.model.geom_rgba[cubeA_geom_id] = [0.8, 0.2, 0.2, 1.0]  # Red
                env.sim.model.geom_rgba[cubeB_geom_id] = [0.2, 0.8, 0.2, 1.0]  # Green
                print("Set cube colors: cubeA=red, cubeB=green")
            except Exception as color_e:
                print(f"Warning: Could not set cube colors: {color_e}")
            
            # Try multiple methods to set object positions
            # Method 1: Direct joint names (Stack environment)
            try:
                # Stack environment uses cubeA_joint0 and cubeB_joint0
                # Table is at z=0.8, objects should be at table + 0.025 = 0.825
                table_height = 0.8
                object_height = 0.025
                env.sim.data.set_joint_qpos(
                    "cubeA_joint0",
                    np.concatenate([[0.3, -0.2, table_height + object_height], [1, 0, 0, 0]])
                )
                env.sim.data.set_joint_qpos(
                    "cubeB_joint0",
                    np.concatenate([[0.3, 0.2, table_height + object_height], [1, 0, 0, 0]])
                )
                # Forward the simulation to apply changes
                env.sim.forward()
                print(f"Set object positions: cubeA at [0.3, -0.2, {table_height + object_height}], cubeB at [0.3, 0.2, {table_height + object_height}]")
            except:
                # Method 2: Using object attributes
                try:
                    if hasattr(env, 'cubeA') and hasattr(env, 'cubeB'):
                        # Get joint IDs
                        cubeA_joint_id = env.sim.model.joint_name2id("cubeA_joint0")
                        cubeB_joint_id = env.sim.model.joint_name2id("cubeB_joint0")
                        
                        table_height = 0.8
                        object_height = 0.025
                        env.sim.data.qpos[cubeA_joint_id:cubeA_joint_id+7] = np.concatenate([[0.3, -0.2, table_height + object_height], [1, 0, 0, 0]])
                        env.sim.data.qpos[cubeB_joint_id:cubeB_joint_id+7] = np.concatenate([[0.3, 0.2, table_height + object_height], [1, 0, 0, 0]])
                        env.sim.forward()
                        print("Set object positions using joint IDs")
                except:
                    # Method 3: Using objects list
                    try:
                        if hasattr(env, 'objects') and len(env.objects) >= 2:
                            table_height = 0.8
                            object_height = 0.025
                            env.sim.data.set_joint_qpos(
                                env.objects[0].joints[0],
                                np.concatenate([[0.3, -0.2, table_height + object_height], [1, 0, 0, 0]])
                            )
                            env.sim.data.set_joint_qpos(
                                env.objects[1].joints[0],
                                np.concatenate([[0.3, 0.2, table_height + object_height], [1, 0, 0, 0]])
                            )
                            env.sim.forward()
                            print("Set object positions using objects list")
                    except Exception as e2:
                        print(f"Warning: Could not set object positions: {e2}")
        except Exception as e:
            print(f"Warning: Could not set object positions: {e}")
            import traceback
            traceback.print_exc()
        
        return obs
    
    # Override the reset method
    env.reset = reset_with_tape_positions
    
    return env


class TapeStackingEnv:
    """
    Wrapper class for tape stacking environment.
    """
    
    def __init__(self, robots="Panda", **kwargs):
        self.env = create_tape_stacking_env(robots=robots, **kwargs)
    
    def __getattr__(self, name):
        """Delegate all other attributes to the underlying environment"""
        return getattr(self.env, name)
    
    def reset(self):
        return self.env.reset()
    
    def step(self, action):
        return self.env.step(action)
    
    def render(self):
        return self.env.render()
    
    def close(self):
        return self.env.close()
    
    def _get_observations(self):
        return self.env._get_observations()

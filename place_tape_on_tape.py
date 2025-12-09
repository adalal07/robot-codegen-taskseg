import numpy as np
import time

# ==============================================================================
# MOCK ROBOT INTERFACE (Hardware Abstraction Layer)
# ==============================================================================
# These functions simulate the API calls to the physical Franka robot or simulator.
# In a real deployment, these would call your specific ROS nodes or motion planner.

def get_object_pose(object_name):
    """
    Simulates a vision system returning position [x, y, z] and orientation [x, y, z, w].
    """
    print(f"[System] Perception active: Scanning for '{object_name}'...")
    if object_name == "tape_roll_1":
        # Source tape on the left
        return np.array([0.3, -0.2, 0.025]), np.array([0, 1, 0, 0]), None
    elif object_name == "tape_roll_2":
        # Target tape on the right
        return np.array([0.3, 0.2, 0.025]), np.array([0, 1, 0, 0]), None
    else:
        raise ValueError(f"Object '{object_name}' not found.")

def sample_grasp_pose(object_pos):
    """
    Returns a top-down grasp pose (gripper pointing down) centered on the object.
    """
    # Standard top-down quaternion for Franka (approximate)
    top_down_quat = np.array([1.0, 0.0, 0.0, 0.0]) 
    return object_pos, top_down_quat

def goto_pose(position, quaternion, z_approach=0.0):
    """
    Commands the robot to move to a target pose.
    If z_approach is set, it executes a via-point above the target first.
    """
    if z_approach > 0:
        approach_pos = position + np.array([0, 0, z_approach])
        print(f"  -> Moving to APPROACH position: {approach_pos}")
        time.sleep(0.5) # Simulate travel time
        
    print(f"  -> Moving to TARGET position:   {position}")
    time.sleep(0.5)

def close_gripper():
    print("  -> ACTION: Closing Gripper")
    time.sleep(0.5)

def open_gripper():
    print("  -> ACTION: Opening Gripper")
    time.sleep(0.5)

# ==============================================================================
# MAIN TASK SCRIPT: "STACK TAPE ROLLS"
# ==============================================================================

if __name__ == "__main__":
    print("--- STARTING TASK: STACK TAPE ROLL 1 ON TAPE ROLL 2 ---\n")

    # -------------------------------------------------------------------------
    # PERCEPTION (Setup Phase)
    # -------------------------------------------------------------------------
    # We resolve the world state first. This is required for the script to run, 
    # but is distinct from the physical manipulation trajectory segments.
    tape_a_pos, _, _ = get_object_pose("tape_roll_1")
    tape_b_pos, _, _ = get_object_pose("tape_roll_2")
    
    # Calculate dimensions (approx height of a tape roll)
    TAPE_HEIGHT = 0.05 
    
    print("\n--- BEGINNING TRAJECTORY EXECUTION ---")

    # -------------------------------------------------------------------------
    # SEGMENT 1: GRASP PREPARATION & EXECUTION
    # -------------------------------------------------------------------------
    # We calculate a top-down grasp for the source object (Tape A)
    grasp_pos, grasp_quat = sample_grasp_pose(tape_a_pos)

    # Move to hover above the object, then descend
    # z_approach=0.10 adds 10cm safety clearance
    goto_pose(grasp_pos, grasp_quat, z_approach=0.10)

    # Secure the object
    close_gripper()

    # -------------------------------------------------------------------------
    # SEGMENT 2: LIFT & ALIGN
    # -------------------------------------------------------------------------
    # Lift the object vertically to a safe travel plane
    # We add 20cm to the current Z height to avoid table obstacles
    lift_pos = grasp_pos + np.array([0, 0, 0.20])
    goto_pose(lift_pos, grasp_quat)

    # Move the object to be concentric with the target object (Tape B)
    # We align with Tape B's X/Y coordinates, but maintain our Lift Z height
    align_pos = np.array([tape_b_pos[0], tape_b_pos[1], lift_pos[2]])
    goto_pose(align_pos, grasp_quat)

    # -------------------------------------------------------------------------
    # SEGMENT 3: STACK (PLACE)
    # -------------------------------------------------------------------------
    # Calculate the placement coordinate
    # Target Z = Bottom Tape Z + Height of Tape A
    stack_pos = tape_b_pos + np.array([0, 0, TAPE_HEIGHT])
    
    # Execute the placement (descend)
    goto_pose(stack_pos, grasp_quat)

    # Release the object
    open_gripper()

    # -------------------------------------------------------------------------
    # SEGMENT 4: RETREAT
    # -------------------------------------------------------------------------
    # Move the gripper vertically up to clear the new stack
    retreat_pos = stack_pos + np.array([0, 0, 0.15])
    goto_pose(retreat_pos, grasp_quat)

    print("\n--- TASK COMPLETED SUCCESSFULLY ---")
import numpy as np
import time

# ==============================================================================
# MAIN TASK SCRIPT: "STACK TAPE ROLL ON ANOTHER TAPE ROLL"
# ==============================================================================

if __name__ == "__main__":
    print("--- STARTING TASK: STACK TAPE ROLL ON ANOTHER TAPE ROLL ---\n")
    
    # -------------------------------------------------------------------------
    # SEGMENT 1: Pick up the first tape roll
    # -------------------------------------------------------------------------
    print("\n--- SEGMENT 1: PICK UP FIRST TAPE ROLL ---")
    
    # Open the gripper to ensure it is ready to grasp
    open_gripper()
    
    # Get the position of the object "tape roll"
    pick_pos, _, _ = get_object_pose("tape roll")
    
    # Get the bounding box extent of the "tape roll" to use for stacking calculations later
    # We need to know how tall the object is (z-dimension)
    _, _, pick_extent = get_object_pose("tape roll", return_bbox_extent=True)
    
    # Get the grasp pose for the object (top-down grasp)
    pick_pos, pick_quat = sample_grasp_pose(pick_pos)
    
    # Move to the grasp pose with a vertical approach of 10cm
    goto_pose(pick_pos, pick_quat, z_approach=0.1)
    
    # Close the gripper to grasp the object
    close_gripper()
    
    # Lift the object vertically by 10cm to avoid collisions
    lift_pos = pick_pos.copy()
    lift_pos[2] += 0.1
    goto_pose(lift_pos, pick_quat)
    
    # -------------------------------------------------------------------------
    # SEGMENT 2: Place the tape roll on top of "another tape roll"
    # -------------------------------------------------------------------------
    print("\n--- SEGMENT 2: PLACE TAPE ROLL ON TARGET ---")
    
    # Get the position and extent of the target object
    target_pos, _, target_extent = get_object_pose("another tape roll", return_bbox_extent=True)
    
    # Calculate the stacking position
    # We want the bottom of the held object to rest on the top of the target object.
    # Target Top Z = target_pos[2] + (target_extent[2] / 2)
    # Held Object Center Z = Target Top Z + (pick_extent[2] / 2)
    stack_z_height = (target_extent[2] / 2.0) + (pick_extent[2] / 2.0) + 0.002  # Added 2mm buffer
    place_pos = target_pos.copy()
    place_pos[2] += stack_z_height
    
    # Move horizontally to align with target (maintain lift height)
    align_pos = np.array([target_pos[0], target_pos[1], lift_pos[2]])
    goto_pose(align_pos, pick_quat)
    
    # Move to the placement pose using the original pick orientation
    # Using z_approach ensures we come down vertically onto the stack
    goto_pose(place_pos, pick_quat, z_approach=0.1)
    
    # Open the gripper to release the tape roll
    open_gripper()
    
    # Retreat vertically to clear the stack
    retreat_pos = place_pos.copy()
    retreat_pos[2] += 0.1
    goto_pose(retreat_pos, pick_quat)
    
    print("\n--- TASK COMPLETED SUCCESSFULLY ---")

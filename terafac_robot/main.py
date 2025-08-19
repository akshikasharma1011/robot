# main.py

import time
import cv2
import os
import math

from src.config import GOAL_CORNERS, GOAL_REACHED_THRESHOLD, MAX_STEPS_PER_RUN, GOAL_CORNER_NAMES, SIMULATOR_API_URL
from src.simulator_interface import reset_simulator, set_goal, capture_image, move_relative, get_collisions_count, stop_robot
from src.image_processor import process_frame # Import for vision processing
from src.path_planner import get_distance, get_next_move


def run_robot_mission(goal_position_world, display_vision_param=False): 
    """
    Executes a single mission for the robot to reach a specific goal.
    Args:
        goal_position_world (tuple): The (X, Z) coordinates of the target goal.
        display_vision_param (bool): If True, will show the debug vision window.
    Returns:
        int: Number of collisions during this mission, or -1 if mission failed/timed out.
    """
    print(f"\n--- Starting Mission to Goal: X={goal_position_world[0]:.1f}, Z={goal_position_world[1]:.1f} ---")

    # 1. Reset simulator and set new goal
    reset_simulator()
    time.sleep(1.0) # Give simulator a moment to reset
    
    set_goal(goal_position_world[0], goal_position_world[1])
    time.sleep(1.0) # Give simulator time to place goal

    initial_collisions = get_collisions_count() # Get baseline collision count for this run

    robot_at_goal = False
    steps_taken = 0
    current_robot_world_pos = (0, 0, 0) # (x, y, z), start at origin as per sim default
    collisions_this_run = 0

    # Main Sense -> Plan -> Act loop
    while not robot_at_goal and steps_taken < MAX_STEPS_PER_RUN:
        steps_taken += 1
        
        # --- Sense ---
        cv_image, simulator_robot_pos = capture_image()
        if cv_image is None or simulator_robot_pos is None:
            print("Error: Could not capture image or robot position. Is simulator running or reachable?")
            return -1 # Mission failed (Connection Error)

        # Get robot's current position from simulator feedback (more accurate than vision)
        current_robot_world_pos = simulator_robot_pos

        # Process image to find goal and obstacles
        vision_data = process_frame(cv_image)
        vision_goal_pos = vision_data['vision_goal_pos']
        vision_obstacle_positions = vision_data['vision_obstacle_positions']

        if display_vision_param: # Use the local parameter
            # Optionally display debug image from image_processor
            cv2.imshow("Robot Vision Debug", vision_data['debug_image'])
            cv2.waitKey(1) # Keep window updated

        # Ensure goal is detected by vision, otherwise log a warning
        if vision_goal_pos is None:
            # Fallback to direct goal_position_world if vision fails to detect goal.
            # This makes the robot continue to aim even if vision briefly misses it.
            goal_target_for_planner = goal_position_world 
            if steps_taken % 50 == 0: # Only print periodically to avoid spam
                print("Warning: Goal not detected by vision. Aiming blindly using configured goal position.")
        else:
            goal_target_for_planner = vision_goal_pos
            
        # Check if robot reached goal (using its API reported position as primary check)
        if get_distance(current_robot_world_pos, (goal_position_world[0], 0, goal_position_world[1])) < GOAL_REACHED_THRESHOLD:
            robot_at_goal = True
            print(f"Robot reached goal in {steps_taken} steps!")
            stop_robot()
            break # Exit loop

        # --- Plan ---
        turn_angle, move_distance = get_next_move(
            current_robot_world_pos,
            goal_target_for_planner, 
            vision_obstacle_positions
        )
        
        # --- Act ---
        if move_distance > 0: # Only move if distance is positive
            move_relative(turn_angle, move_distance)
        else:
            # Robot stopped, but not at goal. Maybe stuck or planned 0 move.
            pass

        # Get current total collisions from server for tracking this run
        current_total_collisions = get_collisions_count()
        collisions_this_run = current_total_collisions - initial_collisions
        
        # Add small delay to avoid overwhelming simulator and for visual smoothness
        time.sleep(0.1) # 100 ms delay

    if steps_taken >= MAX_STEPS_PER_RUN:
        print(f"Mission timed out after {MAX_STEPS_PER_RUN} steps.")
        stop_robot()
        # Verify if goal was reached just before timeout in the last step
        if get_distance(current_robot_world_pos, (goal_position_world[0], 0, goal_position_world[1])) < GOAL_REACHED_THRESHOLD:
             robot_at_goal = True 
        if not robot_at_goal: # Only mark as failed if genuinely not reached
            print("Goal not reached within max steps.")
        
    return collisions_this_run if robot_at_goal else -1


# --- MAIN PROGRAM EXECUTION ---
if __name__ == "__main__":
    print("Starting TERAFAC Robot Autonomous Navigation Mission!")
    print("Please ensure sim-1/server.py and sim-1/index.html (via http.server) are running and connected.")

    all_runs_collisions = [] 
    
    # Flag to control if vision debug window is shown
    global_display_vision_output = True # <-- Renamed to be global, referenced below

    # Ensure OpenCV windows are ready if displaying vision
    if global_display_vision_output:
        cv2.namedWindow("Robot Vision Debug", cv2.WINDOW_NORMAL)
        
    # --- Level 1: Four Runs with Goals in Different Corners ---
    for i, corner_name in enumerate(GOAL_CORNER_NAMES):
        goal_coords = GOAL_CORNERS[corner_name]
        print(f"\n--- Running Mission {i+1} to {corner_name} (X={goal_coords[0]:.1f}, Z={goal_coords[1]:.1f}) ---")
        
        # Corrected line: added a colon here!
        if goal_coords[0] == 0.0 and goal_coords[1] == 0.0:
            adjusted_goal_coords = (5.0, 5.0) # Small offset
            print("Warning: Goal is at origin (0,0). Adjusting target slightly to (5,5) for demo path.")
        else:
            adjusted_goal_coords = goal_coords
        
        collisions_result = run_robot_mission(adjusted_goal_coords, display_vision_param=global_display_vision_output) # Pass global flag
        
        if collisions_result != -1: 
            all_runs_collisions.append(collisions_result)
            print(f"Mission {i+1} to {corner_name} completed successfully with {collisions_result} collisions.")
        else:
            print(f"Mission {i+1} to {corner_name} FAILED or timed out.")

        time.sleep(2.0) # Pause between runs for clarity


    # --- Report Level 1 Results ---
    if all_runs_collisions:
        avg_collisions = sum(all_runs_collisions) / len(all_runs_collisions)
        print(f"\n--- Level 1 Performance Summary ---")
        print(f"All runs completed. Collisions per successful run: {all_runs_collisions}")
        print(f"Average collisions over {len(all_runs_collisions)} successful runs: {avg_collisions:.2f}")
    else:
        print("\n--- Level 1 Performance Summary ---")
        print("No successful runs to report average collisions.")
    
    # Ensure OpenCV debug window is closed cleanly if it was opened
    # IMPORTANT: Use the global variable here
    if global_display_vision_output: 
        print("Closing robot vision window. Press any key on 'Robot Vision Debug' window if it's still open to dismiss.")
        cv2.waitKey(0) # Wait indefinitely until a key is pressed to close the OpenCV window
        cv2.destroyAllWindows()
            
    print("\nTERAFAC Robot Project: Mission Complete!")
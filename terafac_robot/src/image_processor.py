# src/image_processor.py

import cv2
import numpy as np
from src.config import ROBOT_COLOR_HSV_LOWER, ROBOT_COLOR_HSV_UPPER, \
                       OBSTACLE_COLOR_HSV_LOWER, OBSTACLE_COLOR_HSV_UPPER, \
                       GOAL_COLOR_HSV_LOWER, GOAL_COLOR_HSV_UPPER, \
                       FLOOR_MIN_X, FLOOR_MAX_X, FLOOR_MIN_Z, FLOOR_MAX_Z

# --- IMAGE PROCESSING UTILITIES ---

def _get_center_of_mass(mask):
    """Calculates the (x, y) center of mass for a given binary mask."""
    M = cv2.moments(mask)
    if M["m00"] != 0:
        cX = int(M["m10"] / M["m00"])
        cY = int(M["m01"] / M["m00"])
    else:
        cX, cY = -1, -1 # Indicate no object found
    return cX, cY

def _get_filtered_contours(mask):
    """Finds and filters contours for better object detection."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    # Filter out very small contours (noise) or very large (background issues)
    filtered_contours = [c for c in contours if cv2.contourArea(c) > 50] # Area threshold, adjust as needed
    return filtered_contours

def _screen_to_world(screen_x, screen_y, image_width, image_height):
    """
    Converts 2D screen coordinates (pixels) to 3D world (X, Z) coordinates.
    This mapping is approximate and depends on the camera perspective.
    Needs calibration or heuristics based on observed simulator behavior.

    Assumptions based on simulator (100x100 floor centered at origin):
    - Image X-axis broadly maps to world X-axis.
    - Image Y-axis broadly maps to world Z-axis (inverted).
    - Camera is typically looking down. Robot is at (0,0,0) by default, and this point should map to image center.
    - Z-axis is "depth" into the screen from the top.
    """
    # Linear mapping (simplistic, for demo):
    # Image X: 0 to width  -> World X: FLOOR_MIN_X to FLOOR_MAX_X
    # Image Y: 0 to height -> World Z: FLOOR_MAX_Z to FLOOR_MIN_Z (inverted)

    # Scale and translate for X
    world_x = ((screen_x / image_width) * (FLOOR_MAX_X - FLOOR_MIN_X)) + FLOOR_MIN_X

    # Scale and translate for Z (y_axis is inverted from simulator's z-axis)
    # Objects appearing lower in the image (higher pixel Y) usually have a positive Z.
    # Objects appearing higher in the image (lower pixel Y) usually have a negative Z.
    world_z = ((1 - (screen_y / image_height)) * (FLOOR_MAX_Z - FLOOR_MIN_Z)) + FLOOR_MIN_Z

    # Clip to floor bounds (useful for robustness against out-of-bounds readings)
    world_x = np.clip(world_x, FLOOR_MIN_X, FLOOR_MAX_X)
    world_z = np.clip(world_z, FLOOR_MIN_Z, FLOOR_MAX_Z)

    return float(world_x), float(world_z)


# --- MAIN IMAGE PROCESSING FUNCTION ---

def process_frame(cv_image):
    """
    Processes an OpenCV image to find robot, goal, and obstacles.
    Returns their approximate world (X,Z) coordinates.
    """
    image_height, image_width, _ = cv_image.shape
    
    # Convert BGR (OpenCV default) to HSV color space
    hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

    robot_pos = None
    goal_pos = None
    obstacle_positions = [] # List to hold (X,Z) tuples for each obstacle

    # 1. Detect Robot (Red Color)
    # Note: Red in HSV often spans two ranges (0-10 and 170-180) due to hue wrapping.
    # For simplicity and robust demo, let's allow for either main red range.
    lower_red1 = (0, ROBOT_COLOR_HSV_LOWER[1], ROBOT_COLOR_HSV_LOWER[2])
    upper_red1 = (10, ROBOT_COLOR_HSV_UPPER[1], ROBOT_COLOR_HSV_UPPER[2])
    mask_red1 = cv2.inRange(hsv_image, lower_red1, upper_red1)

    lower_red2 = (170, ROBOT_COLOR_HSV_LOWER[1], ROBOT_COLOR_HSV_LOWER[2])
    upper_red2 = (180, ROBOT_COLOR_HSV_UPPER[1], ROBOT_COLOR_HSV_UPPER[2])
    mask_red2 = cv2.inRange(hsv_image, lower_red2, upper_red2)
    
    robot_mask = cv2.bitwise_or(mask_red1, mask_red2)

    # Apply morphological operations to clean up mask (optional but helpful)
    robot_mask = cv2.erode(robot_mask, None, iterations=2)
    robot_mask = cv2.dilate(robot_mask, None, iterations=2)

    robot_center_x, robot_center_y = _get_center_of_mass(robot_mask)
    if robot_center_x != -1:
        # We already get robot position from capture endpoint, this is more for verification
        # robot_pos = _screen_to_world(robot_center_x, robot_center_y, image_width, image_height)
        pass # We rely on direct simulator feedback for robot_pos, but vision can verify


    # 2. Detect Obstacles (Green Color)
    obstacle_mask = cv2.inRange(hsv_image, OBSTACLE_COLOR_HSV_LOWER, OBSTACLE_COLOR_HSV_UPPER)
    obstacle_mask = cv2.erode(obstacle_mask, None, iterations=2)
    obstacle_mask = cv2.dilate(obstacle_mask, None, iterations=2)

    obstacle_contours = _get_filtered_contours(obstacle_mask)
    for c in obstacle_contours:
        center_x, center_y = _get_center_of_mass(c)
        if center_x != -1:
            world_x, world_z = _screen_to_world(center_x, center_y, image_width, image_height)
            obstacle_positions.append((world_x, world_z))


    # 3. Detect Goal Post (White/Light Grey)
    goal_mask = cv2.inRange(hsv_image, GOAL_COLOR_HSV_LOWER, GOAL_COLOR_HSV_UPPER)
    goal_mask = cv2.erode(goal_mask, None, iterations=2)
    goal_mask = cv2.dilate(goal_mask, None, iterations=2)

    goal_center_x, goal_center_y = _get_center_of_mass(goal_mask)
    if goal_center_x != -1:
        goal_pos = _screen_to_world(goal_center_x, goal_center_y, image_width, image_height)


    # --- Visualization (for debugging and video proof, disable for speed in final product) ---
    # Draw detected objects on the image (for visual debugging/video proof)
    display_image = cv_image.copy() # Work on a copy

    # Draw robot
    if robot_center_x != -1:
        cv2.circle(display_image, (robot_center_x, robot_center_y), 5, (255, 0, 0), -1) # Blue dot for robot's centroid

    # Draw obstacles
    for obs_x, obs_y in [(_get_center_of_mass(c)) for c in obstacle_contours if _get_center_of_mass(c)[0] != -1]:
         cv2.circle(display_image, (obs_x, obs_y), 5, (0, 255, 255), -1) # Yellow dot for obstacles
         cv2.putText(display_image, f"({obs_x}, {obs_y})", (obs_x + 10, obs_y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)

    # Draw goal
    if goal_pos is not None:
        # We don't have screen_x,y directly for goal_pos, but for visual debugging purposes.
        # If we were relying only on vision, we'd use goal_center_x, goal_center_y
        cv2.circle(display_image, (goal_center_x, goal_center_y), 7, (0, 0, 255), -1) # Red dot for goal
        cv2.putText(display_image, f"Goal ({goal_pos[0]:.1f}, {goal_pos[1]:.1f})", (goal_center_x + 10, goal_center_y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)

    # Display the image (optional, can be slow in real-time)
    # cv2.imshow("Robot Vision", display_image)
    # cv2.waitKey(1) # Refresh display for 1ms


    # Return processed info (note: robot_pos from simulator API is usually more accurate than vision's)
    return {
        "vision_robot_pos_screen": (robot_center_x, robot_center_y), # For internal debugging only
        "vision_goal_pos": goal_pos,
        "vision_obstacle_positions": obstacle_positions,
        "debug_image": display_image # Can be displayed later in main.py if needed
    }

# --- TEST BLOCK (for local module testing) ---
if __name__ == "__main__":
    print("--- Testing Image Processor ---")
    print("NOTE: This test requires a 'captured_test_image.png' generated by simulator_interface.py test.")

    try:
        # Load a test image (replace with a path to a test image if needed)
        test_image_path = "captured_test_image.png" # Assuming this was saved by simulator_interface test
        if not os.path.exists(test_image_path):
             print(f"Test image not found at {test_image_path}. Please run simulator_interface.py test to generate one.")
             exit()

        test_image = cv2.imread(test_image_path)
        
        if test_image is None:
            print(f"Failed to load image from {test_image_path}. Check path and file integrity.")
            exit()

        # Process the test image
        processed_info = process_frame(test_image)

        print(f"\nVision Results for test image:")
        print(f"  Vision Goal Position: {processed_info['vision_goal_pos']}")
        print(f"  Vision Obstacle Positions: {processed_info['vision_obstacle_positions']}")
        
        # Display the debug image (if uncommented)
        # cv2.imshow("Image Processor Debug Output", processed_info["debug_image"])
        # cv2.waitKey(0) # Wait indefinitely for a key press
        # cv2.destroyAllWindows()

    except Exception as e:
        print(f"An error occurred during Image Processor test: {e}")
        import traceback
        traceback.print_exc()

    print("\n--- Image Processor Test Complete ---")
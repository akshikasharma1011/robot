# src/path_planner.py

import math
from src.config import MOVE_STEP_DISTANCE, TURN_STEP_ANGLE, GOAL_REACHED_THRESHOLD, OBSTACLE_AVOIDANCE_DISTANCE, AVOIDANCE_TURN_ANGLE_BIAS, FLOOR_MIN_X, FLOOR_MAX_X, FLOOR_MIN_Z, FLOOR_MAX_Z

def get_distance(pos1, pos2):
    """Calculates Euclidean distance between two (x, z) points."""
    if pos1 is None or pos2 is None:
        return float('inf') # Treat as infinitely far if one pos is invalid
    # The simulator uses (X, Y, Z) where Y is typically 0. We're concerned with (X, Z).
    # Ensure pos1 and pos2 are tuples/lists of at least 2 elements for (x, z)
    return math.sqrt((pos1[0] - pos2[0])**2 + (pos1[2] - pos2[2])**2)


def get_angle_to_target(current_robot_x, current_robot_z, target_x, target_z, robot_orientation_angle_rad=0.0):
    """
    Calculates the angle (in degrees) to turn from robot's current orientation
    to face the target (goal or clear path).

    robot_orientation_angle_rad is NOT given by simulator. We have to assume
    robot always faces positive Z-axis or has 0 initial orientation
    or rely on its absolute position changing for direction.
    For simplicity of Level 1 reactive, we often don't need absolute orientation,
    just vector to target and then collision avoidance.

    For this problem, robot has implicit 'orientation' towards where it last moved.
    The /move_rel endpoint's 'turn' is relative to current robot heading.
    Since we only start moving relative, we'll assume robot's 'initial heading' is 0 (positive Z).
    Subsequent moves reorient it.

    Let's refine: Robot is facing initial XZ direction. Its position updates provide its X,Z.
    The `turn` parameter in `move_rel` is relative to current heading.
    We'll need to keep track of robot's heading.
    """
    # Calculate target vector
    dx = target_x - current_robot_x
    dz = target_z - current_robot_z
    
    # Calculate angle from robot's current (implied) positive Z-axis heading
    # math.atan2(y, x) returns radians in range (-pi, pi]
    # Here, y is dz, x is dx
    angle_rad_to_target = math.atan2(dx, dz) # atan2(y, x) usually, but simulator X,Z can be weird, X maps left-right, Z front-back

    # Convert to degrees
    angle_deg_to_target = math.degrees(angle_rad_to_target)

    # Normalize angle to -180 to 180 degrees
    if angle_deg_to_target > 180:
        angle_deg_to_target -= 360
    elif angle_deg_to_target < -180:
        angle_deg_to_target += 360
        
    return angle_deg_to_target

def get_next_move(robot_pos_tuple, goal_pos_tuple, obstacle_positions):
    """
    Calculates the next relative movement (turn_angle, distance) for the robot.
    Implements a reactive obstacle avoidance heuristic for Level 1.

    Args:
        robot_pos_tuple (x,y,z tuple): Current position of the robot from simulator. (We use x, z)
        goal_pos_tuple (x,z tuple): Current position of the goal from image_processor.
        obstacle_positions (list of (x,z) tuples): Detected positions of obstacles from image_processor.

    Returns:
        (turn_angle, distance) for move_rel command.
        Or None, None if no valid move can be determined (e.g., already at goal).
    """
    current_robot_x, current_robot_z = robot_pos_tuple[0], robot_pos_tuple[2] # Unpack x and z
    goal_x, goal_z = goal_pos_tuple[0], goal_pos_tuple[1] # Unpack x and z

    # 1. Check if Goal Reached
    distance_to_goal = get_distance((current_robot_x, 0, current_robot_z), (goal_x, 0, goal_z))
    if distance_to_goal < GOAL_REACHED_THRESHOLD:
        return 0.0, 0.0 # Stop, goal reached

    # 2. Collision Avoidance Logic (Reactive)
    # Find the closest obstacle
    closest_obstacle_dist = float('inf')
    closest_obstacle_pos = None
    
    for obs_x, obs_z in obstacle_positions:
        dist = get_distance((current_robot_x, 0, current_robot_z), (obs_x, 0, obs_z))
        if dist < closest_obstacle_dist:
            closest_obstacle_dist = dist
            closest_obstacle_pos = (obs_x, obs_z)
    
    turn_angle = 0.0
    move_distance = MOVE_STEP_DISTANCE # Default move forward
    
    # If an obstacle is too close, trigger avoidance
    if closest_obstacle_dist < OBSTACLE_AVOIDANCE_DISTANCE:
        # Calculate vector from robot to closest obstacle
        vec_to_obstacle_x = closest_obstacle_pos[0] - current_robot_x
        vec_to_obstacle_z = closest_obstacle_pos[1] - current_robot_z

        # Determine a turn direction: bias to left or right of the obstacle's direct bearing
        # A simple way: check which side the goal is relative to the obstacle-avoidance path
        
        # Simple reactive avoidance: just turn hard away from obstacle.
        # Example: If obstacle is directly in front (along Z-axis from robot), turn left/right based on some heuristic
        
        # A more robust reactive approach: determine direction to obstacle.
        # Calculate angle to obstacle relative to robot's assumed forward (Z-axis).
        angle_to_obstacle_deg = math.degrees(math.atan2(vec_to_obstacle_x, vec_to_obstacle_z)) # atan2(dx,dz) in our coord system
        
        # Turn away from obstacle. If obstacle is slightly left of robot's path, turn right; if slightly right, turn left.
        # Avoidance turn direction logic: If obstacle is broadly ahead and to the right, turn left. If broadly ahead and to the left, turn right.
        if abs(angle_to_obstacle_deg) < 90: # Obstacle is broadly in front of robot
            if angle_to_obstacle_deg > 0: # Obstacle is to the right
                turn_angle = -AVOIDANCE_TURN_ANGLE_BIAS # Turn left
            else: # Obstacle is to the left
                turn_angle = AVOIDANCE_TURN_ANGLE_BIAS # Turn right
            move_distance = MOVE_STEP_DISTANCE * 0.5 # Take a shorter step while turning

        # Else if obstacle is very close but not directly ahead (e.g., beside), just keep distance.
        # Or turn a small amount in general goal direction, trying to also clear obstacle
        
        # Additional heuristic: check if turning towards goal causes collision
        # This is hard to do without robot's precise heading.
        # Simplest for MVP: just try to put obstacle on our side (by turning bias) and go forward
    
    # 3. Direct Goal Seeking (if no immediate obstacle threat or after avoidance turn)
    # Calculate turn needed to face the goal from current position (relative to fixed north=positive Z).
    # This will be refined as we refine robot orientation tracking.
    angle_to_goal_deg = get_angle_to_target(current_robot_x, current_robot_z, goal_x, goal_z)
    
    # Combine avoidance turn with goal-seeking turn.
    # If avoidance turn was applied, this will be our dominant turn for now.
    if turn_angle == 0.0: # No strong avoidance action, primarily aim for goal
        turn_angle = angle_to_goal_deg
    else: # Obstacle avoidance is active, so bias goal-seeking with it
          # We need to refine this to make smooth blend or prioritized state machine
        pass # Keep previous turn_angle if it was avoidance-based
    
    # Normalize turn angle to a step size
    if turn_angle > TURN_STEP_ANGLE:
        turn_angle = TURN_STEP_ANGLE
    elif turn_angle < -TURN_STEP_ANGLE:
        turn_angle = -TURN_STEP_ANGLE
    elif abs(turn_angle) < 1.0: # Prevent tiny jittering turns, just go straight if almost aligned
        turn_angle = 0.0

    # If goal is directly behind (180 deg) or near (approx >135 deg or < -135 deg), ensure we don't flip-flop
    # But this implies robot orientation.
    
    # Final sanity check: If turning toward goal (no obstacle threat), try a normal step.
    # If avoidance happened, the step might be smaller (already handled)
    final_distance = MOVE_STEP_DISTANCE if move_distance == MOVE_STEP_DISTANCE else move_distance


    return float(turn_angle), float(final_distance)


# --- TEST BLOCK (for local module testing) ---
if __name__ == "__main__":
    print("--- Testing Path Planner ---")

    # Define a mock robot position, goal, and some obstacles
    mock_robot_pos = (0, 0, 0) # X, Y, Z - robot starts at origin
    mock_goal_pos_far_NE = (45, -45) # X, Z - Goal in NE
    mock_goal_pos_close_SW = (-5, 5) # X, Z - Goal close in SW

    # No obstacles
    empty_obstacles = []

    # Obstacle directly in front
    obstacle_in_front = [(0, 10)] # X, Z - 10 units along positive Z
    
    # Obstacle to the right and slightly in front
    obstacle_right_front = [(10, 5)]

    # Obstacle to the left and slightly in front
    obstacle_left_front = [(-10, 5)]

    print(f"\nTest 1: Robot at {mock_robot_pos}, Goal at {mock_goal_pos_far_NE}, No Obstacles")
    turn, dist = get_next_move(mock_robot_pos, mock_goal_pos_far_NE, empty_obstacles)
    print(f"  Move: Turn={turn:.2f} deg, Distance={dist:.2f} m") # Should turn towards 45,-45, move forward

    print(f"\nTest 2: Robot at {mock_robot_pos}, Goal at {mock_goal_pos_close_SW}, No Obstacles")
    turn, dist = get_next_move(mock_robot_pos, mock_goal_pos_close_SW, empty_obstacles)
    print(f"  Move: Turn={turn:.2f} deg, Distance={dist:.2f} m") # Should aim towards -5,5 (small turn, full dist)


    print(f"\nTest 3: Robot at {mock_robot_pos}, Goal at {mock_goal_pos_far_NE}, Obstacle in Front {obstacle_in_front}")
    turn, dist = get_next_move(mock_robot_pos, mock_goal_pos_far_NE, obstacle_in_front)
    print(f"  Move: Turn={turn:.2f} deg, Distance={dist:.2f} m") # Should attempt to turn to avoid obstacle


    print(f"\nTest 4: Robot at {mock_robot_pos}, Goal at {mock_goal_pos_far_NE}, Obstacle Right Front {obstacle_right_front}")
    turn, dist = get_next_move(mock_robot_pos, mock_goal_pos_far_NE, obstacle_right_front)
    print(f"  Move: Turn={turn:.2f} deg, Distance={dist:.2f} m") # Should turn Left (negative angle)

    print(f"\nTest 5: Robot at {mock_robot_pos}, Goal at {mock_goal_pos_far_NE}, Obstacle Left Front {obstacle_left_front}")
    turn, dist = get_next_move(mock_robot_pos, mock_goal_pos_far_NE, obstacle_left_front)
    print(f"  Move: Turn={turn:.2f} deg, Distance={dist:.2f} m") # Should turn Right (positive angle)

    print("\n--- Path Planner Test Complete ---")
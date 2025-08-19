# src/config.py

# --- SIMULATOR ENDPOINTS ---
# Base URL for the Flask API server
SIMULATOR_API_URL = "http://localhost:5000"
CAPTURE_ENDPOINT = f"{SIMULATOR_API_URL}/capture"
MOVE_REL_ENDPOINT = f"{SIMULATOR_API_URL}/move_rel"
RESET_ENDPOINT = f"{SIMULATOR_API_URL}/reset"
SET_GOAL_ENDPOINT = f"{SIMULATOR_API_URL}/goal"
GET_COLLISIONS_ENDPOINT = f"{SIMULATOR_API_URL}/collisions"
OBSTACLES_MOTION_ENDPOINT = f"{SIMULATOR_API_URL}/obstacles/motion"
LATEST_IMAGE_ENDPOINT = f"{SIMULATOR_API_URL}/latest_image" # <--- NEW ENDPOINT

# --- ROBOT & MOVEMENT SETTINGS ---
# How much the robot moves in one step
MOVE_STEP_DISTANCE = 5.0 
TURN_STEP_ANGLE = 5.0    

# Threshold for deciding when the robot has "reached" the goal
GOAL_REACHED_THRESHOLD = 5.0 

# Threshold for collision avoidance reaction
OBSTACLE_AVOIDANCE_DISTANCE = 10.0 

# How much the avoidance turn biases (e.g., if collision imminent, turn 30 degrees instead of straight)
AVOIDANCE_TURN_ANGLE_BIAS = 30.0

# Max number of steps robot can take in one run before timeout (to prevent infinite loops)
MAX_STEPS_PER_RUN = 500

# --- IMAGE PROCESSING SETTINGS ---
# These are HSV color ranges found through experimentation for the simulator objects
# You might need to slightly adjust these if colors are not detected accurately on your screen.
# Format: [H_min, S_min, V_min, H_max, S_max, V_max]

# Robot Color (Red) - HSV Range
ROBOT_COLOR_HSV_LOWER = (0, 100, 100)
ROBOT_COLOR_HSV_UPPER = (10, 255, 255)
# Note: Red often wraps around HSV. An alternative approach might use two ranges
# for hue (0-10 and 170-180) and combine them, but this often works for demos.

# Obstacle Color (Green)
OBSTACLE_COLOR_HSV_LOWER = (40, 50, 50)
OBSTACLE_COLOR_HSV_UPPER = (80, 255, 255)

# Goal Post Color (White/Light Grey sphere on top)
GOAL_COLOR_HSV_LOWER = (0, 0, 180)  # Very low saturation, high value for white/grey
GOAL_COLOR_HSV_UPPER = (255, 20, 255) # Any hue, low sat, high value (broad range)

# --- SIMULATION BOUNDS & GOAL CORNERS (For Level 1 Multiple Runs) ---
# The floor is 100x100 centered at (0,0,0) in 3D space (X, Y, Z).
# Goal is placed slightly inset (approx 5 units from edge) in the simulator.
# We use (X, Z) coordinates for our 2D navigation.
FLOOR_MIN_X = -50.0
FLOOR_MAX_X = 50.0
FLOOR_MIN_Z = -50.0
FLOOR_MAX_Z = 50.0

# These are target (X,Z) coordinates for goal posts in the 4 corners
# Adjusted to be slightly inside the boundaries, consistent with the README
# Values represent [X, Z]
GOAL_CORNERS = {
    "NE": (45.0, -45.0),  # North-East (Positive X, Negative Z)
    "NW": (-45.0, -45.0), # North-West (Negative X, Negative Z)
    "SE": (45.0, 45.0),   # South-East (Positive X, Positive Z)
    "SW": (-45.0, 45.0),  # South-West (Negative X, Positive Z)
}

# Names for iterating through corners
GOAL_CORNER_NAMES = ["NE", "NW", "SE", "SW"]
# src/simulator_interface.py

import requests
import base64
import numpy as np
import cv2
import json
import time
# Added LATEST_IMAGE_ENDPOINT to config import
from src.config import SIMULATOR_API_URL, CAPTURE_ENDPOINT, MOVE_REL_ENDPOINT, RESET_ENDPOINT, SET_GOAL_ENDPOINT, GET_COLLISIONS_ENDPOINT, OBSTACLES_MOTION_ENDPOINT, LATEST_IMAGE_ENDPOINT 

# --- HTTP CLIENT SESSION (for efficiency) ---
_session = requests.Session()

# --- HELPER FOR BASE64 DECODING ---
def _add_base64_padding(data):
    """
    Pads a Base64 string to a multiple of 4, if necessary.
    This resolves "Incorrect padding" errors during decoding.
    """
    missing_padding = len(data) % 4
    if missing_padding:
        data += '='* (4 - missing_padding)
    return data

# --- SIMULATOR CONTROL FUNCTIONS ---

def _send_post_request(url, payload=None):
    """Helper function to send a POST request to the simulator API."""
    headers = {'Content-Type': 'application/json'}
    try:
        response = _session.post(url, headers=headers, json=payload, timeout=10) # Increased timeout
        response.raise_for_status() # Raises HTTPError for bad responses (4xx or 5xx)
        return response.json()
    except requests.exceptions.HTTPError as e:
        print(f"Connection Error: HTTP Error for {url}: {e} - Response: {e.response.text}")
    except requests.exceptions.ConnectionError as e:
        print(f"Connection Error: Ensure simulator Flask server is running at {SIMULATOR_API_URL}. Details: {e}")
    except requests.exceptions.Timeout:
        print(f"Connection Error: Timeout Error for {url}. Request took too long. Check server responsiveness.")
    except Exception as e:
        print(f"An unexpected error occurred sending POST to {url}: {e}")
    return None

def _send_get_request(url):
    """Helper function to send a GET request to the simulator API."""
    try:
        response = _session.get(url, timeout=10) # Increased timeout
        response.raise_for_status()
        return response.json()
    except requests.exceptions.HTTPError as e:
        print(f"Connection Error: HTTP Error for {url}: {e} - Response: {e.text}")
    except requests.exceptions.ConnectionError as e:
        print(f"Connection Error: Ensure simulator Flask server is running at {SIMULATOR_API_URL}. Details: {e}")
    except requests.exceptions.Timeout:
        print(f"Connection Error: Timeout Error for {url}. Request took too long. Check server responsiveness.")
    except Exception as e:
        print(f"An unexpected error occurred sending GET to {url}: {e}")
    return None

def move_relative(turn_angle, distance):
    """Sends a relative movement command to the robot."""
    payload = {"turn": turn_angle, "distance": distance}
    return _send_post_request(MOVE_REL_ENDPOINT, payload)

def set_goal(x, z):
    """Sets the goal post position in the simulator."""
    payload = {"x": x, "z": z}
    return _send_post_request(SET_GOAL_ENDPOINT, payload)

def reset_simulator():
    """Resets the simulator robot pose and collision counter."""
    print("Resetting simulator...")
    return _send_post_request(RESET_ENDPOINT)

def stop_robot():
    """Sends a stop command to the robot."""
    print("Stopping robot...")
    return _send_post_request(f"{SIMULATOR_API_URL}/stop")

def capture_image():
    """
    1. Sends a POST request to /capture endpoint to trigger image capture in simulator.
    2. Then, retrieves the captured image data from the new /latest_image GET endpoint.
    Returns a decoded OpenCV image (numpy array) and robot's current position,
    or None if capture fails.
    """
    # Step 1: Trigger the image capture in the simulator
    capture_trigger_response = _send_post_request(CAPTURE_ENDPOINT)
    if not capture_trigger_response or capture_trigger_response.get("status") != "capture command sent":
        print(f"DEBUG (capture_image): Warning: Failed to trigger image capture command. Response: {capture_trigger_response}")
        return None, None
    
    # Give simulator/server a moment to process and store the image after trigger
    # This delay is CRITICAL to ensure the image has been received by server.py before we try to fetch it.
    time.sleep(0.1) # Increased delay slightly to be more robust (100 ms)

    # Step 2: Retrieve the latest captured image from the server's memory
    response_json = _send_get_request(LATEST_IMAGE_ENDPOINT) 
    
    # --- IMPORTANT DEBUG PRINTS ---
    print(f"DEBUG (capture_image): Raw response_json from /latest_image: {response_json}") 
    # --- END IMPORTANT DEBUG PRINTS ---

    if response_json and response_json.get("image"):
        try:
            padded_image_data = _add_base64_padding(response_json["image"])
            image_bytes = base64.b64decode(padded_image_data)
            
            np_array = np.frombuffer(image_bytes, np.uint8)
            cv_image = cv2.imdecode(np_array, cv2.IMREAD_COLOR) 
            
            robot_pos_data = response_json.get("position", {})
            robot_position = (robot_pos_data.get('x'), robot_pos_data.get('y',0), robot_pos_data.get('z'))
            return cv_image, robot_position
        except Exception as e:
            print(f"DEBUG (capture_image): Error decoding image or parsing position from {LATEST_IMAGE_ENDPOINT}: {e}")
            print(f"DEBUG (capture_image): Received image string length: {len(response_json.get('image', '')) if isinstance(response_json, dict) and 'image' in response_json else 'N/A'}. This indicates the base64 string was either empty or malformed.") 
            return None, None
    elif response_json and response_json.get("error"):
        print(f"DEBUG (capture_image): Server error during image retrieval from {LATEST_IMAGE_ENDPOINT}: {response_json['error']}")
    else:
        print(f"DEBUG (capture_image): Failed to retrieve image: No valid image data or 'image' field received from {LATEST_IMAGE_ENDPOINT}. Response was: {response_json}") 
    return None, None


def get_collisions_count():
    """Gets the current collision count from the simulator server."""
    response_json = _send_get_request(GET_COLLISIONS_ENDPOINT)
    if response_json and "count" in response_json:
        return response_json["count"]
    return 0

def set_obstacles_motion(enabled, speed=None, bounds=None, bounce=None, velocities=None):
    """Sets obstacle motion parameters in the simulator."""
    payload = {"enabled": enabled}
    if speed is not None: payload["speed"] = speed
    if bounds is not None: payload["bounds"] = bounds
    # Ensure velocities are formatted correctly if passed as tuples
    if velocities is not None: 
        payload_velocities = [{"x": v[0], "z": v[1]} for v in velocities]
        payload["velocities"] = payload_velocities
    if bounce is not None: payload["bounce"] = bounce
    return _send_post_request(OBSTACLES_MOTION_ENDPOINT, payload)

# --- TEST BLOCK (for local module testing) ---
if __name__ == "__main__":
    print("--- Testing Simulator Interface ---")
    print("Ensure server.py and http.server are running and index.html is open in browser.")
    print("NOTE: You will need to start/restart these manually first in separate terminals.")

    # Test Reset
    print("\nAttempting reset...")
    reset_response = reset_simulator()
    print(f"Reset Response: {reset_response}")
    time.sleep(1) 

    # Test Set Goal
    print("\nAttempting to set goal (45, -45)...")
    goal_response = set_goal(45, -45) # Set a goal in NE corner
    print(f"Set Goal Response: {goal_response}")
    time.sleep(1)

    # Test Capture Image
    print("\nAttempting to capture image...")
    image, position = capture_image()
    if image is not None:
        print(f"Image Captured Successfully! Shape: {image.shape}, Robot Position: {position}")
        # Optionally save image to verify (uncomment if you want to inspect)
        # cv2.imwrite("captured_test_image.png", image)
        # print("Saved captured_test_image.png")
    else:
        print("Failed to capture image in interface test. See debug prints above for details.")
    
    # Test Move Relative (e.g., small forward move)
    print("\nAttempting to move robot (0 turn, 10 distance)...")
    move_response = move_relative(0, 10) 
    print(f"Move Relative Response (forward): {move_response}")
    time.sleep(2) 

    # Test Get Collisions
    print("\nAttempting to get collision count...")
    collisions = get_collisions_count()
    print(f"Current Collisions Count: {collisions}")

    print("\n--- Simulator Interface Test Complete ---")
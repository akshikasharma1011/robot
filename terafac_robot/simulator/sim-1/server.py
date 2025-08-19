# simulator/sim-1/server.py

import asyncio
import json
import websockets
from flask import Flask, request, jsonify
from flask_cors import CORS # This needs to be installed (pip install flask_cors)
import base64
import threading 

# Initialize Flask app
app = Flask(__name__)
CORS(app)  

# Global list of connected WebSocket clients
connected_clients = set()

# Global counter for collisions
collision_count = 0

# Global variable to store the latest captured image data (Base64 string) and position
latest_captured_image = None
latest_robot_position = None

# WebSocket server handler
async def ws_handler(websocket): 
    global collision_count, latest_captured_image, latest_robot_position 
    connected_clients.add(websocket)
    print(f"WebSocket connected from: {websocket.remote_address}") 
    try:
        await websocket.send(json.dumps({"type": "connection", "message": "Robot simulator connected."}))
        
        async for message in websocket:
            data = json.loads(message)

            if data.get("type") == "collision":
                collision_count += 1
                print(f"Collision detected! Total: {collision_count}")
            
            elif data.get("type") == "capture_image_response":
                # print("Received capture image response from simulator.") # Debugging
                latest_captured_image = data.get("image")
                latest_robot_position = data.get("position")
                # print(f"Stored latest image from {latest_robot_position}") # More debugging
            
            elif data.get("type") == "goal_reached":
                print(f"Robot reached goal! Position: {data.get('position')}")

    except websockets.exceptions.ConnectionClosed as e:
        print(f"WebSocket connection closed from {websocket.remote_address} with code {e.code}: {e.reason}")
    except Exception as e:
        print(f"WebSocket error for {websocket.remote_address}: {e}")
    finally:
        connected_clients.remove(websocket)
        print(f"WebSocket disconnected from: {websocket.remote_address}")

# Function to broadcast messages from Flask to WebSocket clients
async def broadcast(message):
    if connected_clients:
        for client in list(connected_clients):
            try:
                await client.send(message)
            except websockets.exceptions.ConnectionClosed:
                print(f"Attempted to send to a closed WebSocket: {client.remote_address}")
                connected_clients.discard(client) 
            except Exception as e:
                print(f"Error broadcasting message to {client.remote_address}: {e}")


# Flask API endpoints (all views made async def)
@app.route('/move', methods=['POST'])
async def move_absolute():
    data = request.json
    await broadcast(json.dumps({"command": "move_absolute", "x": data["x"], "z": data["z"]}))
    return jsonify({"status": "move command sent", "target": {"x": data["x"], "z": data["z"]}})

@app.route('/move_rel', methods=['POST'])
async def move_relative():
    data = request.json
    await broadcast(json.dumps({"command": "move_relative", "turn": data["turn"], "distance": data["distance"]}))
    return jsonify({"status": "relative move command sent", "target": {"turn": data["turn"], "distance": data["distance"]}})

@app.route('/stop', methods=['POST'])
async def stop_robot_api(): 
    await broadcast(json.dumps({"command": "stop"}))
    return jsonify({"status": "stop command sent"})

@app.route('/reset', methods=['POST'])
async def reset_simulator_api(): 
    global collision_count 
    collision_count = 0
    await broadcast(json.dumps({"command": "reset"}))
    return jsonify({"status": "reset broadcast", "collisions": collision_count})

@app.route('/goal', methods=['POST'])
async def set_goal_post():
    data = request.json
    command = {"command": "set_goal"}
    if "corner" in data:
        command["corner"] = data["corner"]
    elif "x" in data and "z" in data:
        command["x"] = data["x"]
        command["z"] = data["z"]
        if "y" in data: 
            command["y"] = data["y"]
    else:
        return jsonify({"error": "Invalid payload for /goal. Specify 'corner' or 'x' and 'z'."}), 400
    
    await broadcast(json.dumps(command))
    return jsonify({"status": "goal set", "goal_command": command})

# The /capture endpoint must be async to use 'await broadcast'
@app.route('/capture', methods=['POST'])
async def trigger_image_capture(): # Renamed the view function to make it very specific for clarity
    """
    Triggers the simulator to send an image capture response via WebSocket.
    The actual image data will be received via WebSocket into latest_captured_image global.
    """
    await broadcast(json.dumps({"command": "capture_image"})) # Request capture from browser
    return jsonify({"status": "capture command sent", "command": {"command":"capture_image"}}) # Acknowledge command

@app.route('/latest_image', methods=['GET']) 
async def get_latest_captured_image():
    global latest_captured_image, latest_robot_position
    if latest_captured_image:
        return jsonify({
            "image": latest_captured_image,
            "position": latest_robot_position,
            "status": "image available"
        })
    else:
        # Give a specific error if not found, possibly hints
        return jsonify({"error": "No image captured yet or image data lost.", 
                        "hint": "Ensure simulator browser page is open and connected, and /capture POST was sent."}), 404

@app.route('/collisions', methods=['GET'])
def get_collisions_count_api(): # This one does NOT need to be async if it doesn't use 'await' or is not called by 'async def' code paths
    return jsonify({"count": collision_count})

@app.route('/obstacles/motion', methods=['POST'])
async def set_obstacle_motion():
    data = request.json
    command = {"command": "set_obstacle_motion"}
    command.update(data)
    await broadcast(json.dumps(command))
    return jsonify({"status": "obstacle motion updated", "config": command})

# Main entry point to start both Flask and WebSocket servers
def run_flask_app():
    """Runs the Flask application in a separate thread/context."""
    # Turn off reloader and debug when running in a multi-threaded asyncio environment
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)

async def main():
    # Start the Flask app in a separate thread
    flask_thread = threading.Thread(target=run_flask_app, daemon=True)
    flask_thread.start()
    
    print("Starting WebSocket server on ws://localhost:8080")
    print(f"Flask API started on http://0.0.0.0:5000 (debug=False, use_reloader=False)") # Updated print for clarity

    # Correctly run the WebSocket server within the asyncio loop
    ws_server = await websockets.serve(ws_handler, "localhost", 8080) 
    
    await ws_server.wait_closed()


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Servers stopped by user (Ctrl+C).")
    except Exception as e:
        print(f"An unexpected error occurred in server startup: {e}")
        import traceback
        traceback.print_exc()
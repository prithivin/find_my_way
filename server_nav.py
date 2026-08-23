import asyncio
import websockets
import json

# Keep a set of connected browser clients
connected_browsers = set()

async def echo(websocket):
    # Fixed for newer websockets versions: extract path from the handshake request
    path = websocket.request.path
    
    # CASE 1: The browser connects here to listen for updates
    if path == "/browser":
        connected_browsers.add(websocket)
        print(f"Browser connected from: {websocket.remote_address}. Total browsers: {len(connected_browsers)}")
        try:
            # Keep the connection alive until the browser closes or refreshes
            await websocket.wait_closed()
        finally:
            connected_browsers.remove(websocket)
            print(f"Browser disconnected. Total browsers: {len(connected_browsers)}")
            
    # CASE 2: The Arduino connects here to dump coordinate data
    elif path == "/arduino" or path == "/": 
        # (Keeping "/" as a fallback if your Arduino code defaults to the root path)
        print(f"Arduino connected from: {websocket.remote_address}")
        try:
            async for message in websocket:
                try:
                    # Convert text message into a python dictionary to validate it
                    data_packet = json.loads(message)

                    # Broadcast to all connected browsers simultaneously
                    if connected_browsers:
                        print(f"Broadcasting data to {len(connected_browsers)} browser(s)")
                        # Gather runs the sends concurrently for maximum speed
                        await asyncio.gather(*[browser.send(message) for browser in connected_browsers])

                    # Print JSON data to console
                    print(json.dumps(data_packet, indent=4))
                    
                except json.JSONDecodeError:
                    print("Received an invalid JSON format string from Arduino.")
                    
        except websockets.exceptions.ConnectionClosedOK:
            print("Arduino disconnected gracefully.")
        except Exception as e:
            print(f"Arduino Error: {e}")
            
    # CASE 3: Handle any unexpected connection paths safely
    else:
        print(f"Unknown connection attempt to path '{path}' from {websocket.remote_address}")
        await websocket.close()

async def main():
    # Listen on all network interfaces on port 8081
    async with websockets.serve(echo, "0.0.0.0", 8081):
        print("WebSocket Server started on ws://localhost:8081")
        print(" -> Arduino should connect to: ws://localhost:8081/arduino")
        print(" -> Browser should connect to: ws://localhost:8081/browser")
        await asyncio.Future()  # run forever

if __name__ == "__main__":
    asyncio.run(main())

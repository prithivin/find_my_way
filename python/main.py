import time
import sys
import os
import shutil
import websockets
import asyncio
import json

from arduino.app_utils import *

STORAGE_PATH = "bno_9axis_calibration.txt"

SERVER_URL = "ws://192.168.0.6:8081"

global_vars = {"is_initialized": False}

raw_value = {}

def echo(message):
    return message

Bridge.provide("echo", echo)

print("[Linux MPU] Initializing Python Setup System...")
time.sleep(3) # Await MCU initialization

def initialize_system():
    print("[Linux MPU] Awaiting communication channel indexing...")
    time.sleep(2)
    
    # Handshake block: Poll the microcontroller until functions match index
    mcu_ready = False
    while not mcu_ready:
        try:
            # Query one of the exposed integer channels to verify visibility
            test_response = Bridge.call("get_mcu_status")
            mcu_ready = True
            print(f"[Linux MPU] Handshake verified! (Test response code: {test_response})")
        except Exception:
            print("[Linux MPU] Waiting for C++ methods to become available...")
            time.sleep(1)

    # Automatically check the local workspace file system for a profile on startup
    if os.path.exists(STORAGE_PATH):
        print(f"[Linux MPU] Saved calibration matrix found at {STORAGE_PATH}. Loading...")
        with open(STORAGE_PATH, "r") as file:
            raw_data_string = file.read().strip()
            
            # Pass the raw string down to the C++ 'apply_stored_calibration' function
            # The C++ side splits the comma string manually into its 22-byte array
            response = Bridge.call("apply_stored_calibration", raw_data_string)
            if response:
                print("[Linux MPU] Complete 22-byte hardware register map restored successfully.")
            else:
                print("[Linux MPU] Calibration data was not stored.")
    else:
        print("[Linux MPU] No file profile found. Run the imu_calibration application to calibrate the imu.")
        
    global_vars["is_initialized"] = True

def handle_array_packet():
    # Convert raw binary payload directly into a clean Python list
    csv_string = Bridge.call("read_buffered_array")
    data_list = [float(x) for x in csv_string.split(",")]
    raw_value["step_count"] = data_list[0]
    raw_value["pos_x"] = data_list[1]
    raw_value["pos_y"] = data_list[2]
    raw_value["heading"] = data_list[3]

async def stream_sensor_data():
    async with websockets.connect(SERVER_URL) as websocket:
        payload = dict({"device": "Arduino Uno Q", "timestamp": time.time()})
        payload.update(raw_value)
        await websocket.send(json.dumps(payload))
        print(f"Sent: {payload}")

def user_loop_function():
    # Block the loop from running tracking commands until setup handshake finishes
    if not global_vars["is_initialized"]:
        initialize_system()
        return

    handle_array_packet()
    # Run the async function to completion exactly once inside this step
    asyncio.run(stream_sensor_data())
        
    #time.sleep(0.1) 

# Start App Lab loop container manager
App.run(user_loop=user_loop_function)

#!/usr/bin/env python3
"""
Robot Control Panel Server
===========================
A lightweight Python server that replaces Isaac Sim for basic robot control.
- Hosts the control panel HTML on http://localhost:9000
- Accepts WebSocket commands from the control panel on ws://localhost:9001
- Publishes ZMQ messages to lerobot_bridge.py (same format as Isaac Sim)

Usage:
    python robot_panel_server.py --bridge_ip 192.168.1.125
"""

import argparse
import asyncio
import json
import time
import os
import numpy as np

try:
    import zmq
except ImportError:
    print("❌ pyzmq not found. Install: pip install pyzmq")
    exit(1)

try:
    import websockets
except ImportError:
    print("❌ websockets not found. Install: pip install websockets")
    exit(1)

from http.server import SimpleHTTPRequestHandler, HTTPServer
import threading

# --- Configuration ---
HOME_Q_L = [-0.2, 1.0, -1.2, 0.0, 0.35, 0.0]
HOME_Q_R = [0.2, 1.0, -1.2, 0.0, 0.35, 0.0]
HOME_GRIP = -0.04
PIPER_DEG = 180.0 / np.pi * 1000

class RobotControlRelay:
    def __init__(self, zmq_port=5555):
        self.zmq_port = zmq_port
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.PUB)
        self.socket.bind(f"tcp://*:{zmq_port}")
        print(f"📡 ZMQ Publisher started on port {zmq_port}")
        
        # State
        self.real_active = False
        self.is_recording = False
        self.connected_clients = set()
        
        # Current joint targets (start at home)
        self.q_l = np.array(HOME_Q_L)
        self.q_r = np.array(HOME_Q_R)
        self.grip_l = HOME_GRIP
        self.grip_r = HOME_GRIP
        
    def _build_action(self):
        """Build the 14-DOF action array [L6 + gripL + R6 + gripR]"""
        return np.concatenate([self.q_l, [self.grip_l], self.q_r, [self.grip_r]]).tolist()
    
    def send_command(self, reset=False):
        """Send a ZMQ command to lerobot_bridge.py"""
        msg = {
            "action": self._build_action(),
            "real_active": self.real_active,
            "record": self.is_recording,
            "reset": reset,
            "time": time.time()
        }
        self.socket.send_json(msg)
        
    def go_home(self):
        """Move to home pose"""
        self.q_l = np.array(HOME_Q_L)
        self.q_r = np.array(HOME_Q_R)
        self.grip_l = HOME_GRIP
        self.grip_r = HOME_GRIP
        # Send multiple times for reliable delivery
        for _ in range(30):
            self.send_command()
            time.sleep(0.02)
        print("🏠 Home pose command sent")
        
    def reset_motors(self):
        """Send B-button reset sequence"""
        print("🔄 Reset command sent to bridge")
        for _ in range(30):
            self.socket.send_json({
                "action": self._build_action(),
                "real_active": self.real_active,
                "record": False,
                "reset": True,
                "time": time.time()
            })
            time.sleep(0.02)
        # Then stop sending reset
        self.real_active = False
        self.is_recording = False
        self.send_command(reset=False)
        
    def toggle_active(self):
        """Toggle X-button (real robot following)"""
        self.real_active = not self.real_active
        self.send_command()
        status = "ENABLED" if self.real_active else "DISABLED"
        print(f"{'🟢' if self.real_active else '🔴'} Real-World Following: {status}")
        
    def toggle_record(self):
        """Toggle Y-button (recording)"""
        self.is_recording = not self.is_recording
        self.send_command()
        status = "ON" if self.is_recording else "OFF"
        print(f"{'🔴' if self.is_recording else '⬛'} Recording: {status}")
        
    def open_gripper(self, side="both"):
        """Open grippers"""
        if side in ("left", "both"):
            self.grip_l = -0.09
        if side in ("right", "both"):
            self.grip_r = -0.09
        self.send_command()
        
    def close_gripper(self, side="both"):
        """Close grippers"""
        if side in ("left", "both"):
            self.grip_l = 0.0
        if side in ("right", "both"):
            self.grip_r = 0.0
        self.send_command()
    
    def get_state(self):
        return {
            "active": self.real_active,
            "recording": self.is_recording,
            "grip_l": self.grip_l,
            "grip_r": self.grip_r,
        }

    async def broadcast_state(self):
        """Send state to all connected WebSocket clients"""
        state = json.dumps({"type": "state", **self.get_state()})
        for ws in list(self.connected_clients):
            try:
                await ws.send(state)
            except:
                self.connected_clients.discard(ws)


relay = None

async def ws_handler(websocket):
    """Handle WebSocket connections from the control panel"""
    global relay
    relay.connected_clients.add(websocket)
    print(f"🌐 Control Panel connected ({len(relay.connected_clients)} clients)")
    
    try:
        # Send initial state
        await websocket.send(json.dumps({"type": "state", **relay.get_state()}))
        
        async for message in websocket:
            try:
                cmd = json.loads(message)
                action = cmd.get("action", "")
                
                if action == "home":
                    relay.go_home()
                elif action == "reset":
                    relay.reset_motors()
                elif action == "toggle_active":
                    relay.toggle_active()
                elif action == "toggle_record":
                    relay.toggle_record()
                elif action == "open_gripper":
                    relay.open_gripper(cmd.get("side", "both"))
                elif action == "close_gripper":
                    relay.close_gripper(cmd.get("side", "both"))
                elif action == "keepalive":
                    # Continuous ZMQ heartbeat while panel is open
                    relay.send_command()
                    
                # Broadcast updated state to all clients
                await relay.broadcast_state()
                    
            except Exception as e:
                print(f"⚠️ Command error: {e}")
                
    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        relay.connected_clients.discard(websocket)
        print(f"🌐 Control Panel disconnected ({len(relay.connected_clients)} clients)")


def run_http_server(port, directory):
    """Serve the HTML control panel"""
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=directory, **kwargs)
        def log_message(self, format, *args):
            pass  # Suppress logs
            
    server = HTTPServer(('0.0.0.0', port), Handler)
    print(f"🌐 Control Panel UI: http://localhost:{port}/robot_control_panel.html")
    server.serve_forever()


async def keepalive_loop():
    """Send periodic ZMQ heartbeat to keep lerobot_bridge.py responsive"""
    global relay
    while True:
        if relay.real_active:
            relay.send_command()
        await asyncio.sleep(0.05)  # 20Hz


async def main_async(ws_port):
    """Start WebSocket server and keepalive loop"""
    server = await websockets.serve(ws_handler, "0.0.0.0", ws_port)
    print(f"📡 WebSocket server on ws://localhost:{ws_port}")
    await asyncio.gather(server.wait_closed(), keepalive_loop())


def main():
    global relay
    
    parser = argparse.ArgumentParser(description="Robot Control Panel Server")
    parser.add_argument("--http_port", type=int, default=9000, help="HTTP server port for control panel UI")
    parser.add_argument("--ws_port", type=int, default=9001, help="WebSocket server port")
    parser.add_argument("--zmq_port", type=int, default=5555, help="ZMQ publisher port (same as Isaac Sim)")
    args = parser.parse_args()
    
    relay = RobotControlRelay(zmq_port=args.zmq_port)
    
    # Start HTTP server in background thread
    script_dir = os.path.dirname(os.path.abspath(__file__))
    http_thread = threading.Thread(target=run_http_server, args=(args.http_port, script_dir), daemon=True)
    http_thread.start()
    
    print("\n" + "="*60)
    print("  🎮 Robot Control Panel Server Ready!")
    print(f"  Open: http://localhost:{args.http_port}/robot_control_panel.html")
    print("="*60 + "\n")
    
    # Start WebSocket server (blocking)
    asyncio.run(main_async(args.ws_port))


if __name__ == "__main__":
    main()

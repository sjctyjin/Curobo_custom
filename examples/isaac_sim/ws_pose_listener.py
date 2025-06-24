# import asyncio
# import websockets
# import json

# class TargetPoseServer:
#     def __init__(self, host="0.0.0.0", port=8080):
#         self.host = host
#         self.port = port
#         self.latest_position = None
#         self.latest_orientation = None

#     async def handler(self, websocket):
#         print(f"🟢 有 ROS2 client 連線進來: {websocket.remote_address}")
#         try:
#             async for message in websocket:
#                 data = json.loads(message)
#                 if data.get("type") == "target_pose":
#                     pos = data["position"]
#                     ori = data["orientation"]
#                     self.latest_position = [pos["x"], pos["y"], pos["z"]]
#                     self.latest_orientation = [ori["w"], ori["x"], ori["y"], ori["z"]]
#                     print(f"📨 接收到 TF Pose: pos={self.latest_position}, ori={self.latest_orientation}")
#         except websockets.ConnectionClosed:
#             print("🔌 ROS2 client 斷線")

#     async def start_server(self):
#         print(f"🚀 WebSocket Server 啟動中: ws://{self.host}:{self.port}")
#         async with websockets.serve(self.handler, self.host, self.port):
#             await asyncio.Future()  # 等待直到手動中斷

#     def run(self):
#         asyncio.run(self.start_server())


# if __name__ == "__main__":
#     server = TargetPoseServer(host="0.0.0.0", port=8080)
#     server.run()

import websocket
import json
import threading
import time

class RosbridgePoseSubscriber:
    def __init__(self, host="localhost", port=9090, topic="/vr_right_hand" ,gripper_topic="/gripper_state"):
        self.url = f"ws://{host}:{port}"
        self.topic = topic
        self.gripper_topic = gripper_topic
        self.latest_position = None
        self.latest_orientation = None
        self.ws = None
        self.thread = None

    def start(self):
        self.ws = websocket.WebSocketApp(
            self.url,
            on_open=self.on_open,
            on_message=self.on_message,
            on_error=self.on_error,
            on_close=self.on_close
        )
        self.thread = threading.Thread(target=self.ws.run_forever)
        self.thread.start()

    def stop(self):
        if self.ws:
            self.ws.close()
        if self.thread:
            self.thread.join()

    def on_open(self, ws):
        print(f"✅ 已連線到 ROSBridge: {self.url}")

        subscribe_msg = {
            "op": "subscribe",
            "topic": self.topic,
            "type": "geometry_msgs/TransformStamped"
        }

        subscribe_gripper = {
            "op": "subscribe",
            "topic": self.gripper_topic,
            "type": "std_msgs/Bool"
        }

        ws.send(json.dumps(subscribe_msg))
        print(f"🟢 已訂閱 topic: {self.topic}")
        ws.send(json.dumps(subscribe_gripper))
        print(f"🟢 已訂閱 gripper topic: {self.gripper_topic}")

    def on_message(self, ws, message):
        try:
            data = json.loads(message)
            if data.get("op") == "publish" :#and data.get("topic") == self.topic:
                topic = data.get("topic")
                if topic == self.topic:
                    topic = data.get("topic")
                    transform = data["msg"]["transform"]
                    trans = transform["translation"]
                    rot = transform["rotation"]
                    self.latest_position = [trans["x"], trans["y"], trans["z"]]
                    self.latest_orientation = [rot["w"], rot["x"], rot["y"], rot["z"]]
                    print(f"📨 接收到 {self.topic}: pos={self.latest_position}, ori={self.latest_orientation}")
                elif topic == self.gripper_topic:
                    self.gripper_state = data["msg"]["data"]
                    #print(f"✊ 接收到夾爪狀態: {self.gripper_state}")
        except Exception as e:
            print(f"❌ 解碼錯誤: {e}")

    def on_error(self, ws, error):
        print(f"❌ WebSocket 錯誤: {error}")

    def on_close(self, ws, close_status_code, close_msg):
        print("🔌 ROSBridge 連線關閉")

    def get_pose(self):
        return self.latest_position, self.latest_orientation

    def get_gripper_state(self):
        return self.gripper_state

if __name__ == "__main__":
    subscriber = RosbridgePoseSubscriber(host="192.168.1.125", port=9090, topic="/vr_right_hand")
    subscriber.start()

    try:
        while True:
            pos, ori = subscriber.get_pose()
            if pos and ori:
                print(f"🎯 最新位置: {pos}, 姿態: {ori}")
            print("夾爪值 : ",subscriber.get_gripper_state())
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("🛑 中斷訂閱")
        subscriber.stop()

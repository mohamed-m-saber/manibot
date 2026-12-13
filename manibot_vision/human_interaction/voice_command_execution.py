#!/usr/bin/env python3
import socket
import struct
import threading
import time
import json

import numpy as np
import requests
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from faster_whisper import WhisperModel

from prompts import get_system_prompt

HOST = "0.0.0.0"
PORT = 65432
EMERGENCY_PORT = 65433

OLLAMA_URL = "http://localhost:11434/api/generate"
MODEL_NAME = "qwen2.5:3b"

SYSTEM_PROMPT = get_system_prompt()


def send_msg(conn, obj):
    payload = json.dumps(obj).encode("utf-8")
    conn.sendall(struct.pack(">I", len(payload)) + payload)


def recv_all(conn, size):
    buf = b""
    while len(buf) < size:
        chunk = conn.recv(size - len(buf))
        if not chunk:
            raise ConnectionError("Connection closed early")
        buf += chunk
    return buf


def recv_msg(conn):
    raw_len = recv_all(conn, 4)
    length = struct.unpack(">I", raw_len)[0]
    data = recv_all(conn, length)
    return json.loads(data.decode("utf-8"))


class VoiceCommandNode(Node):
    def __init__(self):
        super().__init__('voice_command_execution')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel_shim', 10)

        self.get_logger().info("Loading Whisper model (small.en)...")
        self.model = WhisperModel("small.en", device="cpu", compute_type="int8")

        self.get_logger().info("Warming up Ollama model (this can take ~30s on first run)...")
        try:
            requests.post(
                OLLAMA_URL,
                json={"model": MODEL_NAME, "prompt": "hello", "stream": False, "keep_alive": "30m"},
                timeout=60,
            )
            self.get_logger().info("Ollama ready.")
        except Exception as e:
            self.get_logger().warn(f"Ollama warmup failed: {e}")

        self.emergency_stop = threading.Event()

        self.get_logger().info(f"Ready. Main channel:{PORT}  Emergency channel:{EMERGENCY_PORT}")
        threading.Thread(target=self.run_main_server, daemon=True).start()
        threading.Thread(target=self.run_emergency_server, daemon=True).start()

    def run_emergency_server(self):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((HOST, EMERGENCY_PORT))
            s.listen(5)
            while rclpy.ok():
                conn, addr = s.accept()
                with conn:
                    try:
                        data = conn.recv(16)
                        if data == b"STOP":
                            self.get_logger().warn("🛑 EMERGENCY STOP received!")
                            self.emergency_stop.set()
                            self.publisher_.publish(Twist())
                    except Exception as e:
                        self.get_logger().error(f"Emergency channel error: {e}")

    def run_main_server(self):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((HOST, PORT))
            s.listen(1)
            while rclpy.ok():
                conn, addr = s.accept()
                with conn:
                    self.get_logger().info(f"Connected by {addr}")
                    try:
                        self.handle_session(conn)
                    except Exception as e:
                        self.get_logger().error(f"Session error: {e}")

    def handle_session(self, conn):
        raw_len = recv_all(conn, 4)
        length = struct.unpack(">I", raw_len)[0]
        raw_audio = recv_all(conn, length)
        audio = np.frombuffer(raw_audio, dtype=np.float32)

        self.get_logger().info("Transcribing...")
        segments, _ = self.model.transcribe(audio, beam_size=5, vad_filter=True)
        text = " ".join(seg.text for seg in segments).strip()
        self.get_logger().info(f"Heard: '{text}'")

        parsed = self.parse_command(text)
        self.get_logger().info(f"Parsed: {parsed}")

        is_command = parsed.get("is_command", False)
        steps = parsed.get("steps", [])

        send_msg(conn, {
            "heard": text,
            "reply": parsed.get("reply", ""),
            "is_command": is_command,
            "has_steps": len(steps) > 0,
        })

        if not is_command or not steps:
            return

        decision = recv_msg(conn)
        if decision.get("action") == "confirm":
            self.emergency_stop.clear()
            self.execute_steps(steps)
            send_msg(conn, {"status": "done"})
        else:
            self.get_logger().info("Command cancelled by user.")
            send_msg(conn, {"status": "cancelled"})

    def parse_command(self, text):
        if not text:
            return {"is_command": False, "reply": "I didn't catch anything, please try again.", "steps": []}
        prompt = f"{SYSTEM_PROMPT}\nUser said: \"{text}\"\nJSON:"
        try:
            resp = requests.post(
                OLLAMA_URL,
                json={"model": MODEL_NAME, "prompt": prompt, "stream": False, "keep_alive": "30m"},
                timeout=60,
            )
            raw = resp.json()["response"].strip()
            raw = raw.replace("```json", "").replace("```", "").strip()
            return json.loads(raw)
        except Exception as e:
            self.get_logger().warn(f"LLM parse failed: {e}")
            return {"is_command": False, "reply": "Sorry, I had trouble understanding that.", "steps": []}

    def execute_steps(self, steps):
        for i, step in enumerate(steps):
            if self.emergency_stop.is_set():
                self.get_logger().warn("Remaining steps skipped due to emergency stop.")
                break
            self.get_logger().info(f"Executing step {i+1}/{len(steps)}: {step}")
            self.execute_one(step)

    def execute_one(self, cmd):
        twist = Twist()
        c = cmd.get("command", "unknown")
        try:
            val = float(cmd.get("value", 2))
        except (TypeError, ValueError):
            val = 2.0

        if c == "move_forward":
            twist.linear.x = 0.2
        elif c == "move_backward":
            twist.linear.x = -0.2
        elif c == "turn_left":
            twist.angular.z = 1.0
        elif c == "turn_right":
            twist.angular.z = -1.0
        elif c == "stop":
            self.publisher_.publish(Twist())
            return
        else:
            return

        self.publisher_.publish(twist)

        elapsed = 0.0
        step_dt = 0.1
        while elapsed < val:
            if self.emergency_stop.is_set():
                self.get_logger().warn("Execution halted by emergency stop.")
                break
            time.sleep(step_dt)
            elapsed += step_dt

        self.publisher_.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = VoiceCommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

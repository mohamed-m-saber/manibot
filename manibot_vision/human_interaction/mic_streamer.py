#!/usr/bin/env python3
import socket
import struct
import json
import time
import threading

import numpy as np
import sounddevice as sd
import noisereduce as nr
import soundfile as sf
from pynput import keyboard

from tts_test import ModernVoiceOutput  # copy of the same file you already have on the Jetson

JETSON_IP = "manibot.local"  # the robot, found by name (mDNS) — its IP may change
PORT = 65432
EMERGENCY_PORT = 65433
SAMPLE_RATE = 16000

tts = ModernVoiceOutput()

# ---------- Emergency stop (spacebar, works anytime the script is running) ----------
_stop_cooldown = threading.Event()


def send_emergency_stop():
    if _stop_cooldown.is_set():
        return
    _stop_cooldown.set()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(1.0)
            s.connect((JETSON_IP, EMERGENCY_PORT))
            s.sendall(b"STOP")
        print("\n🛑 EMERGENCY STOP sent!")
    except Exception as e:
        print(f"\n❌ Could not send emergency stop: {e}")
    threading.Timer(1.0, _stop_cooldown.clear).start()  # 1s cooldown, avoids spamming


def on_press(key):
    if key == keyboard.Key.space:
        send_emergency_stop()


listener = keyboard.Listener(on_press=on_press)
listener.daemon = True
listener.start()


# ---------- Audio recording ----------
def reduce_noise(audio, sr):
    return nr.reduce_noise(y=audio, sr=sr, stationary=True, prop_decrease=0.5)


def listen_until_silence(sr=SAMPLE_RATE, silence_sec=1.5, threshold=0.03):
    input("\n⌨️  Press ENTER to start speaking (SPACE anytime = emergency stop)...")
    time.sleep(0.1)
    print("🎤 Listening...")
    chunks = []
    silence_chunks = 0
    speech_started = False
    max_silence = int(silence_sec * sr / 1024)

    def callback(indata, frames, time_info, status):
        nonlocal silence_chunks, speech_started
        chunks.append(indata.copy())
        energy = np.sqrt(np.mean(indata ** 2))
        if energy > threshold:
            speech_started = True
            silence_chunks = 0
            bars = min(int(energy * 50), 30)
            print(f"   🎤 {'█' * bars} {energy:.4f}   ", end="\r")
        elif speech_started:
            silence_chunks += 1

    with sd.InputStream(samplerate=sr, channels=1, dtype="float32", blocksize=1024, callback=callback):
        while not speech_started or silence_chunks < max_silence:
            sd.sleep(100)

    print("\n🔧 Cleaning audio...")
    audio = np.concatenate(chunks).flatten()
    cleaned = reduce_noise(audio, sr)

    sf.write("debug_raw.wav", audio, sr)
    sf.write("debug_cleaned.wav", cleaned, sr)

    return cleaned


# ---------- Networking helpers ----------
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


# ---------- Main session ----------
def run_session(audio):
    payload = audio.astype(np.float32).tobytes()
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.connect((JETSON_IP, PORT))
        s.sendall(struct.pack(">I", len(payload)) + payload)

        reply = recv_msg(s)
        heard = reply.get("heard", "")
        text_reply = reply.get("reply", "")
        is_command = reply.get("is_command", False)
        has_steps = reply.get("has_steps", False)

        print(f"✅ Jetson heard: {heard}")
        print(f"🤖 Robot: {text_reply}")
        tts.speak(text_reply, wait=True)

        if not is_command or not has_steps:
            # chit-chat or nothing actionable — session ends here, Jetson already returned
            return

        choice = input("👉 Confirm this action? [Y/n]: ").strip().lower()
        if choice in ("", "y", "yes"):
            send_msg(s, {"action": "confirm"})
            result = recv_msg(s)
            print(f"✔️  Robot status: {result.get('status')}")
        else:
            send_msg(s, {"action": "cancel"})
            result = recv_msg(s)
            print(f"✖️  Cancelled: {result.get('status')}")


if __name__ == "__main__":
    print("✓ Laptop mic client ready. Press SPACE anytime for emergency stop.")
    try:
        while True:
            audio = listen_until_silence()
            print("📡 Sending to Jetson...")
            run_session(audio)
    except KeyboardInterrupt:
        print("\nStopping...")

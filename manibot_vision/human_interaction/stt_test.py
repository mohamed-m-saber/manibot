#!/usr/bin/env python3
import io
import numpy as np
import sounddevice as sd
import noisereduce as nr
import time
from faster_whisper import WhisperModel

# 1. THE ENGINE (Offline Faster-Whisper)
print("Loading Local AI Engine...")
model = WhisperModel("tiny.en", device="cpu", compute_type="int8")

class RobotVoice:
    def __init__(self, sample_rate=16000):
        self.sr = sample_rate

    def _reduce_noise(self, audio):
        # Noise reduction logic optimized for mechatronics environments
        return nr.reduce_noise(y=audio, sr=self.sr, stationary=True, prop_decrease=0.8)

    def listen_until_silence(self, silence_sec=1.5, threshold=0.03):
        # NEW: Wait for user input before starting the stream
        input("\n⌨️ Press ENTER to start speaking...")
        time.sleep(0.1) # Brief pause to avoid capturing the 'Enter' key click
        
        print("🎤 Robot is listening...")
        chunks = []
        silence_chunks = 0
        speech_started = False
        max_silence = int(silence_sec * self.sr / 1024)

        def callback(indata, frames, time_info, status):
            nonlocal silence_chunks, speech_started
            chunks.append(indata.copy())
            energy = np.sqrt(np.mean(indata ** 2))

            if energy > threshold:
                speech_started = True
                silence_chunks = 0
                # Visual bar feedback
                bars = min(int(energy * 50), 30)
                print(f"   🎤 {'█' * bars} {energy:.4f}   ", end="\r")
            elif speech_started:
                silence_chunks += 1

        # The microphone only stays active while this block is running
        with sd.InputStream(samplerate=self.sr, channels=1, dtype="float32", blocksize=1024, callback=callback):
            while not speech_started or silence_chunks < max_silence:
                sd.sleep(100)

        print("\n🔧 Cleaning audio and transcribing...")
        audio = np.concatenate(chunks).flatten()
        return self._reduce_noise(audio)

    def transcribe(self, audio):
        # Transcribe using Faster-Whisper
        segments, _ = model.transcribe(audio, beam_size=1)
        
        text = " ".join([segment.text for segment in segments]).strip()
        print(f"🤖 Robot heard: {text}")
        return text

# --- RUN IT ---
if __name__ == "__main__":
    bot = RobotVoice()
    print("✓ Voice System Online.")
    try:
        while True:
            # This will now wait for your Enter key every time
            audio_data = bot.listen_until_silence()
            bot.transcribe(audio_data)
    except KeyboardInterrupt:
        print("\nStopping...")

#!/usr/bin/env python3
import os
import threading
import time
import sounddevice as sd
import sherpa_onnx
from queue import Queue

class ModernVoiceOutput:
    """
    Handles high-fidelity neural TTS using Sherpa-ONNX.
    Combines friend's threading logic with professional neural voices.
    """
    
    def __init__(self, model_dir="vits-piper-en_US-amy-low"):
        # 1. Setup paths to the model files
        model_path = os.path.join(model_dir, "en_US-amy-low.onnx")
        tokens_path = os.path.join(model_dir, "tokens.txt")
        data_dir = os.path.join(model_dir, "espeak-ng-data")
        
        if not os.path.exists(model_path):
            print(f"❌ Error: Model not found at {model_path}")
            self.tts = None
            return

        # 2. Configure the Engine
        tts_config = sherpa_onnx.OfflineTtsConfig(
            model=sherpa_onnx.OfflineTtsModelConfig(
                vits=sherpa_onnx.OfflineTtsVitsModelConfig(
                    model=model_path,
                    tokens=tokens_path,
                    data_dir=data_dir
                ),
                num_threads=4, # Optimized for Orin Nano CPU cores
                debug=False,
            )
        )
        
        self.tts = sherpa_onnx.OfflineTts(tts_config)
        self.is_speaking = False
        self.current_sid = 0  # Start with the first voice (Amy)
        
        print(f"✓ Sherpa-ONNX initialized with model: {model_dir}")
    
    def speak(self, text, wait=False, speed=1.0):
        """
        Speak the given text. Supports blocking or threaded operation.
        """
        if not text or not text.strip() or not self.tts:
            return
        
        if wait:
            # Blocking speech (Robot waits until done talking)
            self._execute_speech(text, speed)
        else:
            # Non-blocking speech (Friend's logic: Daemon thread)
            thread = threading.Thread(target=self._execute_speech, args=(text, speed))
            thread.daemon = True
            thread.start()
    
    def _execute_speech(self, text, speed):
        """Internal method to generate and play audio"""
        self.is_speaking = True
        try:
            # Generate waveform (VITS technology)
            audio = self.tts.generate(text, sid=self.current_sid, speed=speed)
            
            print(f"🤖 Robot: {text}")
            # Sounddevice handles the hardware mixer cleanly
            sd.play(audio.samples, audio.sample_rate)
            sd.wait() # Sync the hardware with Python
            
        except Exception as e:
            print(f"❌ Playback Error: {e}")
        finally:
            self.is_speaking = False
    
    def set_voice(self, sid):
        """
        Automatic Voice Selection logic.
        Change the Speaker ID (Some models have 0-100+ voices).
        """
        self.current_sid = sid
        print(f"✓ Speaker ID changed to: {sid}")

    def stop(self):
        """Stop current speech immediately"""
        if self.is_speaking:
            sd.stop()
            self.is_speaking = False

if __name__ == "__main__":
    # Test the integrated voice output
    print("Testing Pro Voice Output...")
    
    tts = ModernVoiceOutput()
    
    # 1. Test standard threaded speech
    tts.speak("Hello Nermeen. I am now using the high-fidelity Sherpa engine with the new threaded logic.")
    
    # Show that the main code continues immediately
    while tts.is_speaking:
        print("Checking robot sensors while talking...", end="\r")
        time.sleep(0.5)
    
    print("\n✓ Voice output test complete")

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from llm_bt_grasp.srv import Query
import time
import os


class SpeechTextSpeech(Node):
    """ROS2 node for Vosk Speech Recognition and text-to-speech"""
    
    def __init__(self):
        super().__init__('speech_text_speech')
        
        # Publisher for commands
        self.command_pub = self.create_publisher(String, '/llm/command', 10)
        
        # Service client for queries
        self.query_client = self.create_client(Query, '/bt/query')
        
        # Wait for query service
        while not self.query_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for query service...')
        
        # Speech recognition and TTS setup
        self.setup_speech()
        
        # Query handling state
        self.pending_query = None
        self.query_future = None
        
        self.get_logger().info("Speech-Text-Speech node started.")
        
        # Create timer for main loop
        self.timer = self.create_timer(1.0, self.main_loop)
    
    def setup_speech(self):
        """Vosk speech recognition and TTS setup"""
        try:
            import sounddevice as sd
            from vosk import Model, KaldiRecognizer
            import pyttsx3
            import json
            import queue
            
            # Load Vosk model - use environment variable or default location
            model_path = os.getenv('VOSK_MODEL_PATH', os.path.join(os.path.expanduser('~'), 'models', 'vosk'))
            self.get_logger().info(f"Loading Vosk model from: {model_path}")
            self.vosk_model = Model(model_path)
            self.vosk_rec = KaldiRecognizer(self.vosk_model, 16000)
            
            # Audio settings
            self.sample_rate = 16000
            self.audio_queue = queue.Queue()
            
            # Initialize TTS
            self.tts_engine = pyttsx3.init()
            self.tts_engine.setProperty('rate', 160)
            self.tts_engine.setProperty('volume', 0.9)
            
            self.speech_available = True
            self.get_logger().info("✅ Vosk speech recognition and TTS initialized successfully.")
            
        except ImportError as e:
            self.get_logger().warn(f"📦 Speech libraries not available: {e}")
            self.get_logger().warn("   Install with: pip install vosk sounddevice pyttsx3")
            self.speech_available = False
        except Exception as e:
            self.get_logger().error(f"🔧 Speech setup failed: {e}")
            self.speech_available = False
    
    def speak(self, text):
        """Convert text to speech"""
        if not self.speech_available:
            self.get_logger().info(f"TTS: {text}")
            return
        
        try:
            self.get_logger().info(f"TTS: {text}")
            self.tts_engine.say(text)
            self.tts_engine.runAndWait()
        except Exception as e:
            self.get_logger().error(f"TTS error: {e}")
    
    def listen(self):
        """Vosk streaming speech recognition"""
        if not self.speech_available:
            # Simulate speech input for testing
            return input("Enter command (or 'hey robbie' to start): ")
        
        try:
            import sounddevice as sd
            from vosk import KaldiRecognizer
            import json
            import time
            
            self.get_logger().info("🎤 Listening with Vosk using Jabra EVOLVE LINK MS headset...")
            
            # Clear the queue
            while not self.audio_queue.empty():
                self.audio_queue.get()
            
            # Reset recognizer for new session
            self.vosk_rec = KaldiRecognizer(self.vosk_model, self.sample_rate)
            
            # Callback to feed mic input into queue
            def callback(indata, frames, time, status):
                if status:
                    self.get_logger().debug(f"Audio status: {status}")
                self.audio_queue.put(bytes(indata))
            
            # Start microphone stream using Jabra EVOLVE LINK MS headset (device 1)
            try:
                with sd.RawInputStream(samplerate=self.sample_rate, blocksize=8000, 
                                     dtype="int16", channels=1, device=1, callback=callback):
                    
                    # Listen for up to 5 seconds
                    start_time = time.time()
                    timeout = 5.0
                    
                    while time.time() - start_time < timeout:
                        if not self.audio_queue.empty():
                            data = self.audio_queue.get()
                            
                            if self.vosk_rec.AcceptWaveform(data):
                                # Final result
                                result = json.loads(self.vosk_rec.Result())
                                text = result.get("text", "").strip()
                                if text:
                                    self.get_logger().info(f"✅ Recognized: '{text}'")
                                    return text.lower()
                            else:
                                # Partial result
                                partial = json.loads(self.vosk_rec.PartialResult())
                                partial_text = partial.get("partial", "").strip()
                                if partial_text:
                                    self.get_logger().debug(f"... {partial_text}")
                        
                        time.sleep(0.1)  # Small delay to prevent busy waiting
                    
                    # Get final result if no complete result was found
                    final_result = json.loads(self.vosk_rec.FinalResult())
                    text = final_result.get("text", "").strip()
                    if text:
                        self.get_logger().info(f"✅ Final recognized: '{text}'")
                        return text.lower()
                    else:
                        self.get_logger().debug("🤔 No speech recognized")
                        return ""
                        
            except Exception as jabra_error:
                self.get_logger().warn(f"⚠️ Jabra headset not available: {jabra_error}")
                self.get_logger().info("🔄 Falling back to default microphone...")
                
                # Fallback to default microphone
                with sd.RawInputStream(samplerate=self.sample_rate, blocksize=8000, 
                                     dtype="int16", channels=1, callback=callback):
                    
                    # Listen for up to 5 seconds
                    start_time = time.time()
                    timeout = 5.0
                    
                    while time.time() - start_time < timeout:
                        if not self.audio_queue.empty():
                            data = self.audio_queue.get()
                            
                            if self.vosk_rec.AcceptWaveform(data):
                                # Final result
                                result = json.loads(self.vosk_rec.Result())
                                text = result.get("text", "").strip()
                                if text:
                                    self.get_logger().info(f"✅ Recognized: '{text}'")
                                    return text.lower()
                            else:
                                # Partial result
                                partial = json.loads(self.vosk_rec.PartialResult())
                                partial_text = partial.get("partial", "").strip()
                                if partial_text:
                                    self.get_logger().debug(f"... {partial_text}")
                        
                        time.sleep(0.1)  # Small delay to prevent busy waiting
                    
                    # Get final result if no complete result was found
                    final_result = json.loads(self.vosk_rec.FinalResult())
                    text = final_result.get("text", "").strip()
                    if text:
                        self.get_logger().info(f"✅ Final recognized: '{text}'")
                        return text.lower()
                    else:
                        self.get_logger().debug("🤔 No speech recognized")
                        return ""
                
        except Exception as e:
            self.get_logger().error(f"🔊 Vosk listening error: {e}")
            return ""
    
    def detect_intent(self, text):
        """Detect if the input is a command or query"""
        query_keywords = [
            "how", "what", "why", "when", "where", "who", "which",
            "can", "could", "would", "should", "is", "are", "do", "does"
        ]
        words = text.lower().split()
        if any(word in words for word in query_keywords):
            return "query"
        else:
            return "command"
    
    def call_query_service(self, question_text):
        """Call the query service for status information (async)"""
        try:
            request = Query.Request()
            request.question = question_text
            
            self.query_future = self.query_client.call_async(request)
            self.pending_query = question_text
            self.query_start_time = time.time()
            
            self.get_logger().info(f"Sent query: '{question_text}'")
            
        except Exception as e:
            self.get_logger().error(f"Query service call failed: {e}")
            self.speak("Sorry, I couldn't send your question.")
    
    def check_query_response(self):
        """Check if query response is ready"""
        if self.query_future is None:
            return
        
        # Check for timeout (5 seconds)
        if time.time() - self.query_start_time > 5.0:
            self.get_logger().warn("Query service call timed out")
            self.speak("Sorry, I couldn't get an answer.")
            self.query_future = None
            self.pending_query = None
            return
        
        # Check if response is ready
        if self.query_future.done():
            try:
                result = self.query_future.result()
                if result is not None:
                    answer = result.answer
                    self.get_logger().info(f"Query response: '{answer}'")
                    self.speak(answer)
                else:
                    self.speak("Sorry, I couldn't get an answer.")
            except Exception as e:
                self.get_logger().error(f"Query service response error: {e}")
                self.speak("Sorry, I couldn't get an answer.")
            
            # Clear query state
            self.query_future = None
            self.pending_query = None
    
    def _is_wake_word(self, text):
        """Simple wake word detection"""
        if not text:
            return False
        
        text = text.lower().strip()
        
        # Wake words
        wake_words = [
            "hey robbie", "hey robby", "hi robbie", "hi robby", 
            "hello robbie", "hello robby", "robbie", "robby", "robot"
        ]
        
        # Check for wake words
        for wake_word in wake_words:
            if wake_word in text:
                return True
        
        return False
    
    def main_loop(self):
        """Main loop for speech interaction"""
        # Check for pending query responses first
        self.check_query_response()
        
        if not self.speech_available:
            # For testing without speech
            self.get_logger().warn("Speech not available - running in text input mode")
            return
        
        # Don't listen for new commands if we're waiting for a query response
        if self.query_future is not None:
            return
        
        try:
            self.get_logger().debug("🎧 Listening for wake word...")
            wake_text = self.listen()
            
            if self._is_wake_word(wake_text):
                self.get_logger().info(f"🎯 Wake word detected: '{wake_text}'")
                self.speak("Yes?")
                
                # Give user time to think and start speaking
                time.sleep(0.2)
                
                user_input = self.listen()
                
                if not user_input or len(user_input.strip()) == 0:
                    self.speak("I didn't hear anything. Try again.")
                    return
                
                self.get_logger().info(f"📝 Processing command: '{user_input}'")
                intent = self.detect_intent(user_input)
                
                if intent == "command":
                    # Publish command
                    command_msg = String()
                    command_msg.data = user_input
                    self.command_pub.publish(command_msg)
                    self.speak("I'll perform the task.")
                
                elif intent == "query":
                    # Handle query
                    self.get_logger().info("❓ Processing query...")
                    self.call_query_service(user_input)
                
                else:
                    self.speak("I didn't understand that. Please try again.")
            
            else:
                if wake_text:  # Only log if something was actually recognized
                    self.get_logger().debug(f"🔇 Not a wake word: '{wake_text}'")
        
        except Exception as e:
            self.get_logger().error(f"❌ Main loop error: {e}")


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        speech_node = SpeechTextSpeech()
        rclpy.spin(speech_node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
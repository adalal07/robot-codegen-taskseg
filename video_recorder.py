"""
Video recording functionality for robosuite simulations.
"""

import numpy as np
import cv2
from pathlib import Path

# Try to import imageio as fallback
try:
    import imageio
    IMAGEIO_AVAILABLE = True
except ImportError:
    IMAGEIO_AVAILABLE = False


class VideoRecorder:
    """
    Records video from robosuite simulation using camera observations.
    """
    
    def __init__(self, env, camera_name="frontview", output_path="robot_trajectory.mp4"):
        """
        Initialize video recorder.
        
        Args:
            env: robosuite environment
            camera_name: Name of the camera to record from
            output_path: Path to save the output video
        """
        self.env = env
        self.camera_name = camera_name
        self.output_path = Path(output_path)
        self.frames = []
        self.recording = False
        
        # Get camera dimensions from environment
        if hasattr(env, 'sim'):
            # Try to get camera dimensions
            try:
                # Get a test observation to determine frame size
                obs = env._get_observations()
                if camera_name in obs:
                    frame = obs[camera_name]
                    self.height, self.width = frame.shape[:2]
                else:
                    # Default dimensions
                    self.height, self.width = 256, 256
            except:
                # Default dimensions
                self.height, self.width = 256, 256
        else:
            self.height, self.width = 256, 256
        
        print(f"Video recorder initialized: {self.width}x{self.height}, camera: {camera_name}")
    
    def start_recording(self):
        """Start recording frames."""
        self.recording = True
        self.frames = []
        print("Video recording started...")
    
    def capture_frame(self):
        """Capture current frame from the environment."""
        if not self.recording:
            return
        
        try:
            # Get observation from environment
            obs = self.env._get_observations()
            
            if self.camera_name in obs:
                frame = obs[self.camera_name]
                # Make a copy to avoid reference issues
                frame = np.array(frame).copy()
                
                # Ensure frame is in correct format
                # Robosuite typically provides RGB images
                if len(frame.shape) == 3:
                    # Check if it's RGB and convert to BGR for OpenCV
                    if frame.shape[2] == 3:
                        # Assume RGB, convert to BGR
                        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    elif frame.shape[2] == 4:
                        # RGBA, convert to BGR
                        frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
                elif len(frame.shape) == 2:
                    # Grayscale, convert to BGR
                    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                
                # Ensure values are in [0, 255] range
                if frame.dtype != np.uint8:
                    if frame.max() <= 1.0:
                        frame = (frame * 255).astype(np.uint8)
                    else:
                        frame = frame.astype(np.uint8)
                
                self.frames.append(frame)
            else:
                # Try to get frame from renderer
                if hasattr(self.env, 'sim') and hasattr(self.env.sim, 'render'):
                    try:
                        frame = self.env.sim.render(
                            width=self.width,
                            height=self.height,
                            camera_name=self.camera_name,
                            mode='offscreen'
                        )
                        if frame is not None:
                            frame = np.array(frame).copy()
                            # Convert RGB to BGR
                            if len(frame.shape) == 3 and frame.shape[2] == 3:
                                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                            # Ensure uint8
                            if frame.dtype != np.uint8:
                                if frame.max() <= 1.0:
                                    frame = (frame * 255).astype(np.uint8)
                                else:
                                    frame = frame.astype(np.uint8)
                            self.frames.append(frame)
                    except Exception as render_error:
                        print(f"Warning: Could not render frame: {render_error}")
        except Exception as e:
            # Don't print every frame error to avoid spam, only occasionally
            if len(self.frames) % 100 == 0:
                print(f"Warning: Could not capture frame {len(self.frames)}: {e}")
    
    def stop_and_save(self):
        """Stop recording and save video to file."""
        if not self.recording:
            return
        
        self.recording = False
        
        if len(self.frames) == 0:
            print("Warning: No frames captured. Video not saved.")
            return
        
        print(f"Saving {len(self.frames)} frames to {self.output_path}...")
        
        # Determine codec and file extension
        output_path_str = str(self.output_path)
        
        # Get frame dimensions
        if len(self.frames) > 0:
            frame_shape = self.frames[0].shape
            height, width = frame_shape[:2]
        else:
            width, height = self.width, self.height
        
        # Try using imageio if available (more reliable for MP4)
        if IMAGEIO_AVAILABLE and output_path_str.endswith('.mp4'):
            try:
                print(f"Using imageio to save video (more reliable for MP4)...")
                # Convert frames to RGB for imageio
                rgb_frames = []
                for frame in self.frames:
                    # Ensure frame is uint8
                    if frame.dtype != np.uint8:
                        if frame.max() <= 1.0:
                            frame = (frame * 255).astype(np.uint8)
                        else:
                            frame = frame.astype(np.uint8)
                    
                    # Convert BGR to RGB for imageio
                    if len(frame.shape) == 3 and frame.shape[2] == 3:
                        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    else:
                        frame_rgb = frame
                    
                    # Resize if necessary
                    if frame_rgb.shape[:2] != (height, width):
                        frame_rgb = cv2.resize(frame_rgb, (width, height))
                    
                    rgb_frames.append(frame_rgb)
                
                # Save using imageio
                imageio.mimwrite(output_path_str, rgb_frames, fps=30, codec='libx264', quality=8)
                print(f"Video saved successfully to {output_path_str} using imageio ({len(rgb_frames)} frames)")
                return
            except Exception as e:
                print(f"Warning: imageio failed, falling back to OpenCV: {e}")
        
        # Fallback to OpenCV
        fps = 30  # Frames per second
        
        # Try different codecs - use simpler ones first
        codecs_to_try = [
            ('mp4v', 'MPEG-4'),  # Most compatible
            ('XVID', 'XVID'),     # Good fallback
        ]
        
        # If AVI extension, prefer XVID
        if output_path_str.endswith('.avi'):
            codecs_to_try = [('XVID', 'XVID'), ('mp4v', 'MPEG-4')]
        
        out = None
        used_codec = None
        for codec_str, codec_name in codecs_to_try:
            try:
                fourcc = cv2.VideoWriter_fourcc(*codec_str)
                out = cv2.VideoWriter(
                    output_path_str,
                    fourcc,
                    fps,
                    (width, height),
                    True  # isColor=True for color video
                )
                if out.isOpened():
                    # Test write a dummy frame to verify it works
                    test_frame = np.zeros((height, width, 3), dtype=np.uint8)
                    test_write = out.write(test_frame)
                    if test_write:
                        used_codec = codec_name
                        print(f"Using codec: {codec_name} ({codec_str})")
                        break
                    else:
                        out.release()
                        out = None
                else:
                    if out is not None:
                        out.release()
                        out = None
            except Exception as e:
                if out is not None:
                    out.release()
                    out = None
                continue
        
        if out is None or not out.isOpened():
            print(f"Error: Could not open video writer for {output_path_str}")
            print(f"Tried codecs: {[c[0] for c in codecs_to_try]}")
            if IMAGEIO_AVAILABLE:
                print("Attempting to use imageio as fallback...")
                try:
                    # Convert to RGB and save with imageio
                    rgb_frames = [cv2.cvtColor(f, cv2.COLOR_BGR2RGB) if len(f.shape) == 3 and f.shape[2] == 3 else f 
                                 for f in self.frames]
                    # Ensure uint8
                    rgb_frames = [(f * 255).astype(np.uint8) if f.dtype != np.uint8 and f.max() <= 1.0 
                                 else f.astype(np.uint8) for f in rgb_frames]
                    imageio.mimwrite(output_path_str, rgb_frames, fps=30)
                    print(f"Video saved successfully using imageio fallback")
                    return
                except Exception as e2:
                    print(f"imageio fallback also failed: {e2}")
            return
        
        # Write frames
        frames_written = 0
        for i, frame in enumerate(self.frames):
            try:
                # Ensure frame is uint8
                if frame.dtype != np.uint8:
                    # Check if values are in [0, 1] range or [0, 255] range
                    if frame.max() <= 1.0:
                        frame = (frame * 255).astype(np.uint8)
                    else:
                        frame = frame.astype(np.uint8)
                
                # Ensure frame has 3 channels (BGR)
                if len(frame.shape) == 2:
                    # Grayscale, convert to BGR
                    frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                elif len(frame.shape) == 3:
                    if frame.shape[2] == 4:
                        # RGBA, convert to BGR
                        frame = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
                    elif frame.shape[2] == 1:
                        # Single channel, convert to BGR
                        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                    # If already 3 channels, assume it's BGR
                
                # Resize if necessary
                if frame.shape[:2] != (height, width):
                    frame = cv2.resize(frame, (width, height))
                
                # Write frame
                success = out.write(frame)
                if success:
                    frames_written += 1
                elif i < 5:  # Only warn for first few frames
                    print(f"Warning: Frame {i} write returned False")
            except Exception as e:
                if i < 5:  # Only warn for first few frames
                    print(f"Warning: Error writing frame {i}: {e}")
        
        # Properly release the video writer
        out.release()
        
        if frames_written == 0:
            print(f"Error: No frames were written to video file")
            # Try imageio as last resort
            if IMAGEIO_AVAILABLE:
                print("Attempting to save with imageio as last resort...")
                try:
                    rgb_frames = []
                    for frame in self.frames:
                        # Convert to RGB
                        if len(frame.shape) == 3 and frame.shape[2] == 3:
                            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                        else:
                            frame_rgb = frame
                        if frame_rgb.dtype != np.uint8:
                            if frame_rgb.max() <= 1.0:
                                frame_rgb = (frame_rgb * 255).astype(np.uint8)
                            else:
                                frame_rgb = frame_rgb.astype(np.uint8)
                        if frame_rgb.shape[:2] != (height, width):
                            frame_rgb = cv2.resize(frame_rgb, (width, height))
                        rgb_frames.append(frame_rgb)
                    imageio.mimwrite(output_path_str, rgb_frames, fps=30, codec='libx264', quality=8)
                    print(f"Video saved successfully using imageio ({len(rgb_frames)} frames)")
                    return
                except Exception as e2:
                    print(f"imageio also failed: {e2}")
            return
        
        print(f"Video saved successfully to {output_path_str} ({frames_written}/{len(self.frames)} frames written)")


class AutoCaptureVideoRecorder(VideoRecorder):
    """
    Video recorder that automatically captures frames on each environment step.
    """
    
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._original_step = None
        self._hook_installed = False
    
    def _hook_step(self, original_step):
        """Create a wrapper around env.step() that captures frames."""
        def step_wrapper(action):
            result = original_step(action)
            # Capture frame after step
            try:
                self.capture_frame()
            except Exception as e:
                # Don't fail if frame capture fails
                pass
            return result
        return step_wrapper
    
    def start_recording(self):
        """Start recording and install hook."""
        super().start_recording()
        
        if not self._hook_installed:
            # Hook into the environment's step function
            self._original_step = self.env.step
            self.env.step = self._hook_step(self._original_step)
            self._hook_installed = True
    
    def stop_and_save(self):
        """Stop recording, remove hook, and save."""
        if self._hook_installed and self._original_step is not None:
            self.env.step = self._original_step
            self._hook_installed = False
        
        super().stop_and_save()


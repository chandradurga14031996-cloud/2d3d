#!/usr/bin/env python3
"""Three-option PYNQ-Z2 video suite. Uses the standard PYNQ-Z2 Base Overlay."""
import argparse
import os
import shutil
import subprocess
import tempfile
import threading
import time
import wave

import cv2
import numpy as np

from pynq.overlays.base import BaseOverlay
from pynq.lib.video import VideoMode

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
import sys
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from core.realtime_depth import RealTimeDepthEngine
from core.stereo import depth_to_disparity, create_stereo_pair
from core.anaglyph import create_anaglyph
from core.temporal_smoothing import TemporalSmoother
from core.settings import load_settings
from neuro.neuromorphic_depth import NeuromorphicDepthEngine


def _audio_extract(video_path, wav_path):
    """Extract 48 kHz stereo signed 16-bit PCM, supported by PYNQ-Z2 WAV playback."""
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError(
            "FFmpeg is required for audio playback. On the board run:\n"
            "sudo apt update && sudo apt install -y ffmpeg"
        )
    cmd = [
        ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error", "-y",
        "-i", video_path, "-vn", "-map", "0:a:0?", "-ac", "2",
        "-ar", "48000", "-c:a", "pcm_s16le", wav_path
    ]
    result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            universal_newlines=True)
    if result.returncode != 0:
        raise RuntimeError("FFmpeg audio extraction failed: " + result.stderr.strip())
    if not os.path.isfile(wav_path) or os.path.getsize(wav_path) <= 44:
        return None
    with wave.open(wav_path, "rb") as wf:
        if wf.getnchannels() != 2 or wf.getframerate() != 48000 or wf.getsampwidth() != 2:
            raise RuntimeError("Audio WAV format check failed (expected stereo 48 kHz, 16-bit PCM).")
        return wf.getnframes() / float(wf.getframerate())


def _fit_frame(hdmi_out, image):
    frame = hdmi_out.newframe()
    frame[:] = 0
    fh, fw = frame.shape[:2]
    ih, iw = image.shape[:2]
    scale = min(float(fw) / iw, float(fh) / ih)
    nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))
    resized = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    x, y = (fw - nw) // 2, (fh - nh) // 2
    frame[y:y+nh, x:x+nw, :3] = resized
    return frame


def _depth_preview(frame, depth):
    depth_u8 = np.clip(depth * 255.0, 0, 255).astype(np.uint8)
    heat = cv2.applyColorMap(depth_u8, cv2.COLORMAP_TURBO)
    h, w = frame.shape[:2]
    return np.hstack((cv2.resize(frame, (w // 2, h)), cv2.resize(heat, (w - w // 2, h))))


def _process_frame(mode, frame, engine, smoother, settings, elapsed):
    if mode == 1:
        depth = smoother.apply(engine.estimate(frame))
        disp = depth_to_disparity(
            depth,
            maximum_disparity=int(settings.get("maximum_disparity", 15)),
            strength=float(settings.get("3d_strength", 1.0)),
            invert=bool(settings.get("depth_inversion", False)),
        )
        left, right = create_stereo_pair(frame, disp)
        output = create_anaglyph(left, right)
        label = "OPTION 1 | REAL-TIME 3D + AUDIO"
    else:
        result = engine.process_frame(frame, timestamp_sec=elapsed)
        depth = smoother.apply(result["depth"])
        if mode == 2:
            disp = depth_to_disparity(
                depth,
                maximum_disparity=int(settings.get("maximum_disparity", 15)),
                strength=float(settings.get("3d_strength", 1.0)),
                invert=bool(settings.get("depth_inversion", False)),
            )
            left, right = create_stereo_pair(frame, disp)
            output = create_anaglyph(left, right)
            label = "OPTION 2 | NEUROMORPHIC 3D + AUDIO"
        else:
            output = _depth_preview(frame, depth)
            label = "OPTION 3 | LIVE DEPTH MODEL PREVIEW"
    cv2.putText(output, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return output


def play_video(mode, video_path, max_width=320):
    video_path = os.path.abspath(video_path)
    if not os.path.isfile(video_path):
        raise FileNotFoundError("Video file does not exist: " + video_path)
    if max_width < 160:
        raise ValueError("Processing width must be at least 160 pixels.")

    settings = load_settings(os.path.join(PROJECT_ROOT, "settings.json"))
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError("OpenCV could not open this video. Check codec/file support.")

    fps = cap.get(cv2.CAP_PROP_FPS)
    if not np.isfinite(fps) or fps < 1 or fps > 120:
        fps = 25.0
    src_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    src_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    if src_w <= 0 or src_h <= 0:
        cap.release()
        raise RuntimeError("Video reports invalid dimensions.")

    proc_w = min(max_width, src_w)
    proc_h = max(1, int(src_h * proc_w / float(src_w)))
    if mode == 1:
        engine = RealTimeDepthEngine(height=proc_h, width=proc_w)
    else:
        engine = NeuromorphicDepthEngine(height=proc_h, width=proc_w)
    smoother = TemporalSmoother(alpha=float(settings.get("temporal_smoothing", 0.7)))

    tmpdir = tempfile.mkdtemp(prefix="pynq3d_")
    wav_path = os.path.join(tmpdir, "audio.wav")
    base = hdmi_out = audio = None
    audio_thread = None
    audio_done = threading.Event()
    audio_errors = []
    audio_duration = None

    try:
        if mode in (1, 2):
            print("Preparing audio track (if present)...")
            audio_duration = _audio_extract(video_path, wav_path)
        print("Loading PYNQ-Z2 Base Overlay. This can take a few seconds...")
        base = BaseOverlay("base.bit")
        hdmi_out = base.video.hdmi_out
        hdmi_out.configure(VideoMode(640, 480, 24, 60))
        hdmi_out.start()

        if mode in (1, 2) and audio_duration is not None:
            audio = base.audio
            audio.load(wav_path)

            def _audio_worker():
                try:
                    audio.play()
                except Exception as exc:
                    audio_errors.append(exc)
                finally:
                    audio_done.set()

            audio_thread = threading.Thread(target=_audio_worker, name="pynq-audio", daemon=True)
            audio_thread.start()
            # Give the codec thread a moment to enter playback before starting the video clock.
            time.sleep(0.15)
        elif mode in (1, 2):
            print("NOTICE: No audio stream found; playing video silently.")

        print("\nStarting Option {}.".format(mode))
        print("Input: {} | Source: {}x{} @ {:.2f} FPS".format(os.path.basename(video_path), src_w, src_h, fps))
        print("CPU processing: {}x{} | HDMI output: 640x480".format(proc_w, proc_h))
        print("The ARM CPU may drop frames if processing cannot keep up.")
        print("Press Ctrl+C in the board terminal to stop.\n")

        duration = count / fps if count > 0 else None
        if audio_duration is not None:
            duration = min(duration, audio_duration) if duration else audio_duration

        clock_start = time.monotonic()
        frame_index = -1
        while True:
            if audio_errors:
                raise RuntimeError("Audio playback failed: {}".format(audio_errors[0]))
            elapsed = time.monotonic() - clock_start
            if duration is not None and elapsed >= duration:
                break
            if audio_done.is_set() and mode in (1, 2) and audio_duration is not None:
                break

            target = int(elapsed * fps)
            if count > 0:
                target = min(target, count - 1)
            if target <= frame_index:
                time.sleep(0.002)
                continue
            if target > frame_index + 1:
                cap.set(cv2.CAP_PROP_POS_FRAMES, target)
            ok, frame = cap.read()
            if not ok or frame is None:
                break
            frame_index = target
            small = cv2.resize(frame, (proc_w, proc_h),
                               interpolation=cv2.INTER_AREA)
            processed = _process_frame(mode, small, engine, smoother, settings, elapsed)
            hdmi_out.writeframe(_fit_frame(hdmi_out, processed))

        print("Playback ended.")
    finally:
        cap.release()
        if hdmi_out is not None:
            try:
                hdmi_out.stop()
            except Exception:
                pass
        if audio is not None and audio_thread is not None and audio_thread.is_alive():
            # PYNQ Audio.play is blocking; stopping is driver-version dependent.
            # Do not block program exit waiting indefinitely on that thread.
            pass
        shutil.rmtree(tmpdir, ignore_errors=True)


def _choose_video(default_path):
    value = input("Video path [Enter for {}]: ".format(default_path)).strip()
    return value.strip('"').strip("'") if value else default_path


def main():
    parser = argparse.ArgumentParser(description="PYNQ-Z2 2D-to-3D three-option suite")
    parser.add_argument("--video", default=None, help="Video file path (skip interactive path prompt)")
    parser.add_argument("--max-width", type=int, default=320,
                        help="Maximum CPU processing width; lower values reduce lag (default 320)")
    args = parser.parse_args()
    default_video = os.path.join(PROJECT_ROOT, "videos", "sample.mp4")
    while True:
        print("\n" + "=" * 54)
        print("       PYNQ-Z2 2D TO 3D VIDEO SUITE")
        print("=" * 54)
        print("1. Real-Time 3D Video Player + Audio [MAIN OPTION]")
        print("2. Neuromorphic 3D Conversion + Audio [CPU]")
        print("3. Live Depth Model Preview [video depth view]")
        print("4. Exit")
        choice = input("Select option (1-4): ").strip()
        if choice == "4":
            print("Exiting.")
            return
        if choice not in ("1", "2", "3"):
            print("Invalid selection. Please enter 1, 2, 3 or 4.")
            continue
        try:
            video = args.video or _choose_video(default_video)
            play_video(int(choice), video, args.max_width)
        except KeyboardInterrupt:
            print("\nPlayback stopped by user.")
        except Exception as exc:
            print("\nOPTION {} ERROR: {}".format(choice, exc))
            print("Check the board setup instructions in PYNQ_BOARD_README.md.")
        if args.video:
            again = input("Return to menu? [Y/n]: ").strip().lower()
            if again == "n":
                return


if __name__ == "__main__":
    main()

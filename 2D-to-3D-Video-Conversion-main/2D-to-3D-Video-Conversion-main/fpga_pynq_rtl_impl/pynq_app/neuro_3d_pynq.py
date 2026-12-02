"""
PYNQ-Z2 Real-Time Jupyter Runtime for Pure-RTL Neuromorphic 2D-to-3D Accelerator
(Vivado 2018.2, No HLS).

Features:
  - Zero-shift little-endian uint8 DMA buffer view (fast ARM -> FPGA -> ARM)
  - Monotonic clock sync with cap.grab() frame skipping (no slow-motion lag)
  - In-memory FFmpeg audio extraction -> Jupyter HTML5 <audio> (no files saved)
  - Live inline video display in Jupyter (no output video file saved)
"""

import argparse
import base64
import shutil
import subprocess
import time
import numpy as np
import cv2
from pynq import Overlay, allocate, Clocks


class Neuro3DRTL:
    """Hardware driver for the pure-RTL Neuromorphic 2D-to-3D IP on PYNQ-Z2."""

    REG_CTRL             = 0x00
    REG_FRAME_WIDTH      = 0x04
    REG_FRAME_HEIGHT     = 0x08
    REG_DVS_PARAM        = 0x0C
    REG_LIF_PARAM        = 0x10
    REG_STEREO_PARAM     = 0x14
    REG_STATUS           = 0x18
    REG_STAT_PIXELS      = 0x1C
    REG_STAT_ON_SPIKES   = 0x20
    REG_STAT_OFF_SPIKES  = 0x24
    REG_STAT_SNN_SPIKES  = 0x28
    REG_STAT_GATED       = 0x2C
    REG_STAT_BRAM_WRITES = 0x30
    REG_VERSION_ID       = 0x34

    MODES = {"anaglyph": 0, "depth": 1, "dvs": 2}

    def __init__(self, bitstream="neuro_3d.bit", fclk_mhz=None):
        if fclk_mhz is not None:
            Clocks.fclk0_mhz = float(fclk_mhz)

        self.ol = Overlay(bitstream)
        self.ip = self.ol.neuro_3d_ip_0
        self.dma = self.ol.axi_dma_0

        version = self.ip.read(self.REG_VERSION_ID)
        print(f"Loaded {bitstream} | IP VERSION_ID = 0x{version:08X}")

        self.in_buf = None
        self.out_buf = None
        self.in_u8 = None
        self.out_u8 = None
        self.width = 0
        self.height = 0

    def configure(
        self,
        width=480,
        height=270,
        dvs_threshold=6,
        noise_floor=1,
        tau_shift=3,
        lif_vth=12,
        beta_shift=3,
        syn_weight=8,
        max_disparity=16,
        strength_shift=0,
        mode="anaglyph",
        invert_depth=False,
        bypass=False,
    ):
        self.width = int(width)
        self.height = int(height)

        self.ip.write(self.REG_FRAME_WIDTH, self.width)
        self.ip.write(self.REG_FRAME_HEIGHT, self.height)

        dvs_reg = ((int(tau_shift) & 0x7) << 16) | ((int(noise_floor) & 0x3F) << 8) | (int(dvs_threshold) & 0x3F)
        self.ip.write(self.REG_DVS_PARAM, dvs_reg)

        lif_reg = ((int(syn_weight) & 0x1F) << 16) | ((int(beta_shift) & 0x7) << 8) | (int(lif_vth) & 0x1F)
        self.ip.write(self.REG_LIF_PARAM, lif_reg)

        mode_id = self.MODES.get(mode, 0)
        stereo_reg = ((mode_id & 0x3) << 16) | ((int(strength_shift) & 0x3) << 8) | (int(max_disparity) & 0x1F)
        self.ip.write(self.REG_STEREO_PARAM, stereo_reg)

        ctrl = (
            (1 << 0)  # enable
            | ((1 if bypass else 0) << 1)
            | ((1 if invert_depth else 0) << 2)
            | (1 << 3)  # low-power event gating enabled
            | (1 << 4)  # DMA frame-counter mode
            | (1 << 5)  # soft_reset
            | (1 << 6)  # clear_stats
        )
        self.ip.write(self.REG_CTRL, ctrl)

        if self.in_buf is not None:
            self.in_buf.freebuffer()
        if self.out_buf is not None:
            self.out_buf.freebuffer()

        self.in_buf = allocate(shape=(self.height, self.width), dtype=np.uint32)
        self.out_buf = allocate(shape=(self.height, self.width), dtype=np.uint32)
        self.in_buf[:] = 0
        # Zero-shift little-endian BGRA view directly over physical CMA memory
        self.in_u8 = self.in_buf.view(np.uint8).reshape(self.height, self.width, 4)
        self.out_u8 = self.out_buf.view(np.uint8).reshape(self.height, self.width, 4)

    def process_frame(self, bgr_frame):
        if bgr_frame.shape[1] != self.width or bgr_frame.shape[0] != self.height:
            bgr_frame = cv2.resize(bgr_frame, (self.width, self.height), interpolation=cv2.INTER_LINEAR)

        self.in_u8[:, :, :3] = bgr_frame

        self.dma.recvchannel.transfer(self.out_buf)
        self.dma.sendchannel.transfer(self.in_buf)
        self.dma.sendchannel.wait()
        self.dma.recvchannel.wait()

        return self.out_u8[:, :, :3]

    def read_telemetry(self):
        px = self.ip.read(self.REG_STAT_PIXELS)
        on_spk = self.ip.read(self.REG_STAT_ON_SPIKES)
        off_spk = self.ip.read(self.REG_STAT_OFF_SPIKES)
        snn_spk = self.ip.read(self.REG_STAT_SNN_SPIKES)
        gated = self.ip.read(self.REG_STAT_GATED)
        bram_wr = self.ip.read(self.REG_STAT_BRAM_WRITES)
        return {
            "pixels": px,
            "on_spikes": on_spk,
            "off_spikes": off_spk,
            "snn_spikes": snn_spk,
            "sparsity_pct": (100.0 * gated / px) if px else 0.0,
            "bram_writes": bram_wr,
        }

    def close(self):
        if self.in_buf is not None:
            self.in_buf.freebuffer()
        if self.out_buf is not None:
            self.out_buf.freebuffer()


def _extract_audio_bytes_in_memory(video_path):
    """Extract audio bytes in RAM via FFmpeg, or fall back to raw MP4 for browser <audio>."""
    if not isinstance(video_path, str):
        return None, None
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        for fmt, mime, extra in [
            ("mp3", "audio/mpeg", ["-ac", "2", "-ar", "44100", "-b:a", "128k"]),
            ("wav", "audio/wav", ["-ac", "2", "-ar", "22050", "-c:a", "pcm_s16le"]),
        ]:
            cmd = [
                ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error",
                "-i", video_path, "-vn", "-map", "0:a:0?", *extra, "-f", fmt, "pipe:1"
            ]
            res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            if res.returncode == 0 and len(res.stdout) > 64:
                return res.stdout, mime

    # Offline/no-ffmpeg fallback: Chrome/Edge <audio> can decode MP4 audio natively
    if video_path.lower().endswith(".mp4"):
        try:
            import os
            if os.path.getsize(video_path) <= 25 * 1024 * 1024:
                with open(video_path, "rb") as f:
                    return f.read(), "video/mp4"
        except OSError:
            pass

    print("Audio notice: could not load audio track. Playing silently.")
    return None, None


def run_realtime(
    bitstream="neuro_3d.bit",
    source="sample.mp4",
    width=360,
    height=202,
    display_width=640,
    threshold=6,
    disparity=16,
    mode="anaglyph",
    fclk=None,
    loop=True,
    audio=True,
    max_frames=None,
    jpeg_quality=55,
):
    """
    Real-time clock-synced FPGA neuromorphic 2D-to-3D streaming inside PYNQ Jupyter.
    - Never writes output video or audio files to disk.
    - Uses monotonic clock synchronization and skips late frames to prevent lag.
    - Plays source audio in-browser via HTML5 <audio> when FFmpeg is available.
    """
    from IPython.display import display, clear_output, Image as IPyImage, HTML
    try:
        import ipywidgets as widgets
        has_widgets = True
    except ImportError:
        has_widgets = False

    # Ensure even dimensions for clean video/color formatting
    width = int(width) & ~1
    height = int(height) & ~1

    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise FileNotFoundError(f"Cannot open video/camera source: {source}")

    src_fps = cap.get(cv2.CAP_PROP_FPS)
    if not np.isfinite(src_fps) or src_fps < 1 or src_fps > 120:
        src_fps = 25.0
    total_src_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) if isinstance(source, str) else 0

    audio_bytes, audio_mime = (None, None)
    if audio and isinstance(source, str):
        audio_bytes, audio_mime = _extract_audio_bytes_in_memory(source)

    drv = Neuro3DRTL(bitstream, fclk_mhz=fclk)
    drv.configure(
        width=width,
        height=height,
        dvs_threshold=threshold,
        max_disparity=disparity,
        mode=mode,
    )

    display_height = int(display_width * height / width)
    audio_widget = None
    if has_widgets:
        img_widget = widgets.Image(format="jpeg", width=display_width, height=display_height)
        info_widget = widgets.HTML(value="<b>Starting real-time FPGA stream...</b>")
        children = [info_widget, img_widget]
        if audio_bytes is not None:
            b64 = base64.b64encode(audio_bytes).decode("ascii")
            loop_attr = "loop" if loop else ""
            audio_widget = widgets.HTML(
                value=f'<audio autoplay controls {loop_attr} src="data:{audio_mime};base64,{b64}"></audio>'
            )
            children.append(audio_widget)
        display(widgets.VBox(children))
    elif audio_bytes is not None:
        b64 = base64.b64encode(audio_bytes).decode("ascii")
        loop_attr = "loop" if loop else ""
        display(HTML(f'<audio autoplay controls {loop_attr} src="data:{audio_mime};base64,{b64}"></audio>'))

    rendered = 0
    dropped = 0
    t_start = time.perf_counter()
    clock_start = time.monotonic()
    frame_idx = -1
    encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)]

    try:
        while True:
            if isinstance(source, str):
                elapsed = time.monotonic() - clock_start
                target = int(elapsed * src_fps)

                if total_src_frames > 0 and target >= total_src_frames:
                    if loop:
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        clock_start = time.monotonic()
                        frame_idx = -1
                        continue
                    break

                if target <= frame_idx:
                    time.sleep(0.002)
                    continue

                # Fast-skip late frames without full decoding to eliminate lag
                while frame_idx + 1 < target:
                    if not cap.grab():
                        break
                    frame_idx += 1
                    dropped += 1

            ret, frame = cap.read()
            if not ret:
                if loop and isinstance(source, str):
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    clock_start = time.monotonic()
                    frame_idx = -1
                    continue
                break
            frame_idx += 1

            t_f0 = time.perf_counter()
            out_bgr = drv.process_frame(frame)
            fpga_ms = (time.perf_counter() - t_f0) * 1000.0
            rendered += 1

            ok, jpg = cv2.imencode(".jpg", out_bgr, encode_params)
            if ok:
                jpg_bytes = jpg.tobytes()
                wall = time.perf_counter() - t_start
                fps = rendered / wall if wall > 0 else 0.0

                if has_widgets:
                    img_widget.value = jpg_bytes
                    if rendered % 8 == 0 or rendered == 1:
                        st = drv.read_telemetry()
                        info_widget.value = (
                            f"<b>Real-Time FPGA RTL ({mode})</b> | "
                            f"{width}x{height} | {fps:.1f} FPS (FPGA+DMA: {fpga_ms:.2f} ms) | "
                            f"Skipped: {dropped} | Sparsity: {st['sparsity_pct']:.1f}% gated"
                        )
                else:
                    clear_output(wait=True)
                    display(IPyImage(data=jpg_bytes))

            if max_frames is not None and rendered >= max_frames:
                break
    except KeyboardInterrupt:
        print("Stopped by user.")
    finally:
        if audio_widget is not None:
            audio_widget.value = ""
        stats = drv.read_telemetry()
        cap.release()
        drv.close()

    dt = time.perf_counter() - t_start
    print(f"Ended: {rendered} displayed, {dropped} skipped in {dt:.2f}s ({rendered/dt if dt else 0:.2f} display FPS)")
    print(f"Sparsity: {stats['sparsity_pct']:.2f}% gated | ON={stats['on_spikes']} OFF={stats['off_spikes']} SNN={stats['snn_spikes']} | BRAM writes={stats['bram_writes']}")
    return stats


def main():
    parser = argparse.ArgumentParser(description="PYNQ-Z2 Real-Time Neuromorphic 2D-to-3D Runner")
    parser.add_argument("--bitstream", default="neuro_3d.bit")
    parser.add_argument("--source", default="sample.mp4", help="Video file path or camera index (e.g. 0)")
    parser.add_argument("--width", type=int, default=360)
    parser.add_argument("--height", type=int, default=202)
    parser.add_argument("--threshold", type=int, default=6)
    parser.add_argument("--disparity", type=int, default=16)
    parser.add_argument("--mode", choices=["anaglyph", "depth", "dvs"], default="anaglyph")
    parser.add_argument("--fclk", type=float, default=None)
    parser.add_argument("--no-loop", action="store_true")
    parser.add_argument("--no-audio", action="store_true")
    parser.add_argument("--max-frames", type=int, default=None)
    args, _ = parser.parse_known_args()

    src = int(args.source) if str(args.source).isdigit() else args.source
    run_realtime(
        bitstream=args.bitstream,
        source=src,
        width=args.width,
        height=args.height,
        threshold=args.threshold,
        disparity=args.disparity,
        mode=args.mode,
        fclk=args.fclk,
        loop=not args.no_loop,
        audio=not args.no_audio,
        max_frames=args.max_frames,
    )


if __name__ == "__main__":
    main()

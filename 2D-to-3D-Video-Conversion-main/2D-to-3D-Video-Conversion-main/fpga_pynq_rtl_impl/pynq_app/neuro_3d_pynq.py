"""
PYNQ-Z2 Real-Time Jupyter Runtime & Interactive Player for Pure-RTL
Neuromorphic 2D-to-3D Accelerator (Vivado 2018.2, No HLS).

Features:
  - Interactive Play / Stop buttons (non-blocking background thread)
  - Runtime File Browser (auto-lists board videos + custom path + PC FileUpload)
  - Live FPGA controls (Mode: Anaglyph/Depth/DVS/Bypass, Disparity, DVS Threshold)
  - Zero-shift little-endian uint8 DMA view + monotonic clock sync (no lag)
  - In-memory FFmpeg / MP4 browser audio (no output video file saved)
"""

import argparse
import base64
import glob
import os
import shutil
import subprocess
import tempfile
import threading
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
        self._lock = threading.Lock()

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
        width=360,
        height=202,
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

        with self._lock:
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
        self.in_u8 = self.in_buf.view(np.uint8).reshape(self.height, self.width, 4)
        self.out_u8 = self.out_buf.view(np.uint8).reshape(self.height, self.width, 4)

    def update_live_params(self, mode=None, max_disparity=None, dvs_threshold=None, bypass=None):
        """Update FPGA RTL parameters live without stopping the stream."""
        with self._lock:
            if dvs_threshold is not None:
                cur = self.ip.read(self.REG_DVS_PARAM)
                self.ip.write(self.REG_DVS_PARAM, (cur & ~0x3F) | (int(dvs_threshold) & 0x3F))
            if mode is not None or max_disparity is not None:
                cur = self.ip.read(self.REG_STEREO_PARAM)
                if mode is not None:
                    mode_id = self.MODES.get(mode, 0)
                    cur = (cur & ~(0x3 << 16)) | ((mode_id & 0x3) << 16)
                if max_disparity is not None:
                    cur = (cur & ~0x1F) | (int(max_disparity) & 0x1F)
                self.ip.write(self.REG_STEREO_PARAM, cur)
            if bypass is not None:
                cur = self.ip.read(self.REG_CTRL) & ~(1 << 5) & ~(1 << 6)
                if bypass:
                    cur |= (1 << 1)
                else:
                    cur &= ~(1 << 1)
                self.ip.write(self.REG_CTRL, cur)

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
        with self._lock:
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
            self.in_buf = None
        if self.out_buf is not None:
            self.out_buf.freebuffer()
            self.out_buf = None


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
            if os.path.getsize(video_path) <= 25 * 1024 * 1024:
                with open(video_path, "rb") as f:
                    return f.read(), "video/mp4"
        except OSError:
            pass

    return None, None


def _find_board_videos():
    """Scan common PYNQ directories for video files."""
    exts = ("*.mp4", "*.avi", "*.mov", "*.mkv", "*.MP4", "*.AVI")
    search_dirs = [
        os.getcwd(),
        os.path.join(os.getcwd(), "videos"),
        "/home/xilinx/jupyter_notebooks",
        "/home/xilinx",
    ]
    found = []
    seen = set()
    for d in search_dirs:
        if not os.path.isdir(d):
            continue
        for ext in exts:
            for p in sorted(glob.glob(os.path.join(d, ext))):
                ap = os.path.abspath(p)
                if ap not in seen:
                    seen.add(ap)
                    found.append(ap)
            for p in sorted(glob.glob(os.path.join(d, "*", ext))):
                ap = os.path.abspath(p)
                if ap not in seen:
                    seen.add(ap)
                    found.append(ap)
    return found


def launch_player(
    bitstream="neuro_3d.bit",
    width=360,
    height=202,
    display_width=640,
    fclk=None,
    jpeg_quality=55,
):
    """
    Launch interactive Jupyter UI with:
      - Working Play / Stop buttons (non-blocking background thread)
      - Video file dropdown + custom path box + Browse/Upload from PC
      - Live FPGA controls (Mode, Disparity, DVS Threshold, Audio toggle)
      - Real-time clock-synced streaming (no output file saved)
    """
    import ipywidgets as widgets
    from IPython.display import display

    width = int(width) & ~1
    height = int(height) & ~1
    display_height = int(display_width * height / width)

    drv = Neuro3DRTL(bitstream, fclk_mhz=fclk)

    state = {
        "thread": None,
        "stop_event": threading.Event(),
        "uploaded_tmp": None,
        "mode": "anaglyph",
        "bypass": False,
    }

    videos = _find_board_videos()
    options = [(os.path.basename(p) + f" ({os.path.dirname(p)})", p) for p in videos]
    if not options:
        options = [("sample.mp4 (enter path below)", "sample.mp4")]

    dd_file = widgets.Dropdown(
        options=options,
        description="Board Video:",
        layout=widgets.Layout(width="420px"),
    )
    txt_path = widgets.Text(
        value=options[0][1],
        description="Path / Cam:",
        placeholder="Path to video or 0 for USB webcam",
        layout=widgets.Layout(width="420px"),
    )
    btn_refresh = widgets.Button(description="Refresh", icon="refresh", layout=widgets.Layout(width="95px"))

    FileUploadCls = getattr(widgets, "FileUpload", None)
    uploader = (
        FileUploadCls(accept=".mp4,.avi,.mov,.mkv,video/*", multiple=False, description="Browse PC")
        if FileUploadCls is not None
        else None
    )

    btn_play = widgets.Button(description="Play", icon="play", button_style="success", layout=widgets.Layout(width="100px"))
    btn_stop = widgets.Button(description="Stop", icon="stop", button_style="danger", layout=widgets.Layout(width="100px"))
    chk_loop = widgets.Checkbox(value=True, description="Loop", indent=False, layout=widgets.Layout(width="75px"))
    chk_audio = widgets.Checkbox(value=True, description="Audio", indent=False, layout=widgets.Layout(width="80px"))

    tgl_mode = widgets.ToggleButtons(
        options=[("3D Anaglyph", "anaglyph"), ("Depth Map", "depth"), ("DVS Spikes", "dvs"), ("2D Bypass", "bypass")],
        value="anaglyph",
        description="Mode:",
    )
    sld_disp = widgets.IntSlider(value=16, min=0, max=31, description="Disparity:")
    sld_thr = widgets.IntSlider(value=6, min=1, max=30, description="DVS Thr:")

    info_html = widgets.HTML(value="<b>Ready.</b> Select a video or browse a file, then press <b>Play</b>.")
    img_widget = widgets.Image(format="jpeg", width=display_width, height=display_height)
    audio_html = widgets.HTML(value="")

    def _stop_stream():
        state["stop_event"].set()
        audio_html.value = ""
        th = state["thread"]
        if th is not None and th.is_alive():
            th.join(timeout=2.0)
        state["thread"] = None

    def _on_dd_change(change):
        if change["new"]:
            txt_path.value = str(change["new"])

    def _on_refresh(_):
        vids = _find_board_videos()
        if vids:
            dd_file.options = [(os.path.basename(p) + f" ({os.path.dirname(p)})", p) for p in vids]
            txt_path.value = vids[0]
            info_html.value = f"Found {len(vids)} video(s) on board."
        else:
            info_html.value = "No videos found automatically. Enter a path or use Browse PC."

    def _on_upload(change):
        val = change["new"]
        if not val:
            return
        fname, raw = None, None
        if isinstance(val, dict):
            item = next(iter(val.values()))
            fname = item.get("metadata", {}).get("name") or next(iter(val.keys()))
            raw = item.get("content")
        elif isinstance(val, (tuple, list)) and len(val) > 0:
            item = val[0]
            fname = item.get("name", "uploaded.mp4")
            raw = bytes(item.get("content", b""))

        if raw:
            if state["uploaded_tmp"] and os.path.isdir(state["uploaded_tmp"]):
                shutil.rmtree(state["uploaded_tmp"], ignore_errors=True)
            tmpdir = tempfile.mkdtemp(prefix="pynq_upload_")
            state["uploaded_tmp"] = tmpdir
            out_path = os.path.join(tmpdir, os.path.basename(fname))
            with open(out_path, "wb") as f:
                f.write(raw)
            txt_path.value = out_path
            info_html.value = f"<b>Loaded from PC:</b> {os.path.basename(fname)} ({len(raw)/1e6:.2f} MB). Press <b>Play</b>."

    def _on_mode_change(change):
        val = change["new"]
        if val == "bypass":
            state["bypass"] = True
            drv.update_live_params(bypass=True)
        else:
            state["bypass"] = False
            state["mode"] = val
            drv.update_live_params(mode=val, bypass=False)

    def _on_disp_change(change):
        drv.update_live_params(max_disparity=change["new"])

    def _on_thr_change(change):
        drv.update_live_params(dvs_threshold=change["new"])

    def _worker(src, loop_flag, audio_flag):
        cap = cv2.VideoCapture(src)
        if not cap.isOpened():
            info_html.value = f"<span style='color:red'><b>Error:</b> Cannot open '{src}'</span>"
            return

        src_fps = cap.get(cv2.CAP_PROP_FPS)
        if not np.isfinite(src_fps) or src_fps < 1 or src_fps > 120:
            src_fps = 25.0
        total_src = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) if isinstance(src, str) else 0

        if audio_flag and isinstance(src, str):
            a_bytes, a_mime = _extract_audio_bytes_in_memory(src)
            if a_bytes is not None and not state["stop_event"].is_set():
                b64 = base64.b64encode(a_bytes).decode("ascii")
                loop_attr = "loop" if loop_flag else ""
                audio_html.value = (
                    f'<audio autoplay controls {loop_attr} src="data:{a_mime};base64,{b64}"></audio>'
                )

        drv.configure(
            width=width,
            height=height,
            dvs_threshold=sld_thr.value,
            max_disparity=sld_disp.value,
            mode=state["mode"],
            bypass=state["bypass"],
        )

        rendered = 0
        dropped = 0
        t_start = time.perf_counter()
        clock_start = time.monotonic()
        frame_idx = -1
        enc = [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)]

        try:
            while not state["stop_event"].is_set():
                if isinstance(src, str):
                    elapsed = time.monotonic() - clock_start
                    target = int(elapsed * src_fps)

                    if total_src > 0 and target >= total_src:
                        if loop_flag:
                            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                            clock_start = time.monotonic()
                            frame_idx = -1
                            continue
                        break

                    if target <= frame_idx:
                        time.sleep(0.002)
                        continue

                    while frame_idx + 1 < target and not state["stop_event"].is_set():
                        if not cap.grab():
                            break
                        frame_idx += 1
                        dropped += 1

                if state["stop_event"].is_set():
                    break

                ret, frame = cap.read()
                if not ret:
                    if loop_flag and isinstance(src, str):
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

                ok, jpg = cv2.imencode(".jpg", out_bgr, enc)
                if ok and not state["stop_event"].is_set():
                    img_widget.value = jpg.tobytes()
                    if rendered % 8 == 0 or rendered == 1:
                        wall = time.perf_counter() - t_start
                        fps = rendered / wall if wall > 0 else 0.0
                        st = drv.read_telemetry()
                        info_html.value = (
                            f"<b>Playing ({tgl_mode.value})</b> | {width}x{height} | "
                            f"{fps:.1f} FPS (FPGA+DMA: {fpga_ms:.2f} ms) | Skipped: {dropped} | "
                            f"Sparsity: {st['sparsity_pct']:.1f}% gated | "
                            f"ON={st['on_spikes']} OFF={st['off_spikes']} SNN={st['snn_spikes']}"
                        )
        finally:
            cap.release()
            audio_html.value = ""
            st = drv.read_telemetry()
            info_html.value = (
                f"<b>Stopped.</b> Frames: {rendered} (Skipped: {dropped}) | "
                f"Sparsity: {st['sparsity_pct']:.1f}% gated | BRAM writes: {st['bram_writes']}"
            )

    def _on_play(_):
        _stop_stream()
        state["stop_event"].clear()
        raw_src = txt_path.value.strip()
        src = int(raw_src) if raw_src.isdigit() else raw_src
        th = threading.Thread(target=_worker, args=(src, chk_loop.value, chk_audio.value), daemon=True)
        state["thread"] = th
        th.start()

    def _on_stop(_):
        _stop_stream()

    dd_file.observe(_on_dd_change, names="value")
    btn_refresh.on_click(_on_refresh)
    if uploader is not None:
        uploader.observe(_on_upload, names="value")
    btn_play.on_click(_on_play)
    btn_stop.on_click(_on_stop)
    tgl_mode.observe(_on_mode_change, names="value")
    sld_disp.observe(_on_disp_change, names="value")
    sld_thr.observe(_on_thr_change, names="value")

    file_row = [dd_file, btn_refresh]
    if uploader is not None:
        file_row.append(uploader)

    ui = widgets.VBox([
        widgets.HBox(file_row),
        txt_path,
        widgets.HBox([btn_play, btn_stop, chk_loop, chk_audio]),
        tgl_mode,
        widgets.HBox([sld_disp, sld_thr]),
        info_html,
        img_widget,
        audio_html,
    ])
    display(ui)
    return {"driver": drv, "stop": _stop_stream}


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
    """CLI / simple non-interactive real-time runner (use launch_player() in Jupyter)."""
    from IPython.display import display, clear_output, Image as IPyImage, HTML

    width = int(width) & ~1
    height = int(height) & ~1

    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise FileNotFoundError(f"Cannot open video/camera source: {source}")

    src_fps = cap.get(cv2.CAP_PROP_FPS)
    if not np.isfinite(src_fps) or src_fps < 1 or src_fps > 120:
        src_fps = 25.0
    total_src = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) if isinstance(source, str) else 0

    if audio and isinstance(source, str):
        a_bytes, a_mime = _extract_audio_bytes_in_memory(source)
        if a_bytes is not None:
            b64 = base64.b64encode(a_bytes).decode("ascii")
            loop_attr = "loop" if loop else ""
            display(HTML(f'<audio autoplay controls {loop_attr} src="data:{a_mime};base64,{b64}"></audio>'))

    drv = Neuro3DRTL(bitstream, fclk_mhz=fclk)
    drv.configure(width=width, height=height, dvs_threshold=threshold, max_disparity=disparity, mode=mode)

    rendered = 0
    clock_start = time.monotonic()
    frame_idx = -1
    enc = [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)]

    try:
        while True:
            if isinstance(source, str):
                elapsed = time.monotonic() - clock_start
                target = int(elapsed * src_fps)
                if total_src > 0 and target >= total_src:
                    if loop:
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        clock_start = time.monotonic()
                        frame_idx = -1
                        continue
                    break
                if target <= frame_idx:
                    time.sleep(0.002)
                    continue
                while frame_idx + 1 < target:
                    if not cap.grab():
                        break
                    frame_idx += 1

            ret, frame = cap.read()
            if not ret:
                if loop and isinstance(source, str):
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    clock_start = time.monotonic()
                    frame_idx = -1
                    continue
                break
            frame_idx += 1

            out_bgr = drv.process_frame(frame)
            rendered += 1
            ok, jpg = cv2.imencode(".jpg", out_bgr, enc)
            if ok:
                clear_output(wait=True)
                display(IPyImage(data=jpg.tobytes()))
            if max_frames is not None and rendered >= max_frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        stats = drv.read_telemetry()
        cap.release()
        drv.close()
    return stats


def main():
    parser = argparse.ArgumentParser(description="PYNQ-Z2 Real-Time Neuromorphic 2D-to-3D Runner")
    parser.add_argument("--bitstream", default="neuro_3d.bit")
    parser.add_argument("--source", default="sample.mp4")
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

"""
PYNQ-Z2 Real-Time Jupyter Runtime for Pure-RTL Neuromorphic 2D-to-3D Accelerator
(Vivado 2018.2, No HLS).

Streams frames in real time through the FPGA RTL via AXI DMA and displays
live output directly in PYNQ Jupyter without saving any output video file.

Deploy these files to the PYNQ-Z2 Jupyter folder:
  - deploy/neuro_3d.bit
  - deploy/neuro_3d.hwh
  - pynq_app/neuro_3d_pynq.py
  - pynq_app/neuro_3d_pynq.ipynb
  - videos/sample.mp4 (or use source=0 for live USB camera)
"""

import argparse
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
        self.width = 0
        self.height = 0

    def configure(
        self,
        width=640,
        height=360,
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

    def process_frame(self, bgr_frame):
        if bgr_frame.shape[1] != self.width or bgr_frame.shape[0] != self.height:
            bgr_frame = cv2.resize(bgr_frame, (self.width, self.height), interpolation=cv2.INTER_AREA)

        b = bgr_frame[:, :, 0].astype(np.uint32)
        g = bgr_frame[:, :, 1].astype(np.uint32)
        r = bgr_frame[:, :, 2].astype(np.uint32)
        self.in_buf[:] = (r << 16) | (g << 8) | b

        self.dma.recvchannel.transfer(self.out_buf)
        self.dma.sendchannel.transfer(self.in_buf)
        self.dma.sendchannel.wait()
        self.dma.recvchannel.wait()

        out_u32 = self.out_buf
        out_bgr = np.empty((self.height, self.width, 3), dtype=np.uint8)
        out_bgr[:, :, 2] = (out_u32 >> 16) & 0xFF
        out_bgr[:, :, 1] = (out_u32 >> 8) & 0xFF
        out_bgr[:, :, 0] = out_u32 & 0xFF
        return out_bgr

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


def run_realtime(
    bitstream="neuro_3d.bit",
    source="sample.mp4",
    width=640,
    height=360,
    threshold=6,
    disparity=16,
    mode="anaglyph",
    fclk=None,
    loop=True,
    max_frames=None,
    jpeg_quality=75,
):
    """
    Real-time FPGA neuromorphic 2D-to-3D streaming inside PYNQ Jupyter.
    Does NOT write any output video file to disk.
    Press the Jupyter Interrupt (Stop) button to stop streaming.
    """
    from IPython.display import display, clear_output, Image as IPyImage
    try:
        import ipywidgets as widgets
        has_widgets = True
    except ImportError:
        has_widgets = False

    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise FileNotFoundError(f"Cannot open video/camera source: {source}")

    drv = Neuro3DRTL(bitstream, fclk_mhz=fclk)
    drv.configure(
        width=width,
        height=height,
        dvs_threshold=threshold,
        max_disparity=disparity,
        mode=mode,
    )

    if has_widgets:
        img_widget = widgets.Image(format="jpeg", width=width, height=height)
        info_widget = widgets.HTML(value="<b>Starting real-time FPGA stream...</b>")
        display(widgets.VBox([info_widget, img_widget]))

    frames = 0
    t_start = time.perf_counter()
    encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)]

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                if loop and isinstance(source, str):
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                break

            t_f0 = time.perf_counter()
            out_bgr = drv.process_frame(frame)
            fpga_ms = (time.perf_counter() - t_f0) * 1000.0
            frames += 1

            ok, jpg = cv2.imencode(".jpg", out_bgr, encode_params)
            if ok:
                jpg_bytes = jpg.tobytes()
                elapsed = time.perf_counter() - t_start
                fps = frames / elapsed if elapsed > 0 else 0.0

                if has_widgets:
                    img_widget.value = jpg_bytes
                    if frames % 5 == 0 or frames == 1:
                        st = drv.read_telemetry()
                        info_widget.value = (
                            f"<b>Real-Time FPGA RTL ({mode})</b> | "
                            f"Frame: {frames} | {fps:.1f} FPS ({fpga_ms:.2f} ms/frame) | "
                            f"Sparsity: {st['sparsity_pct']:.1f}% gated | "
                            f"ON={st['on_spikes']} OFF={st['off_spikes']} SNN={st['snn_spikes']}"
                        )
                else:
                    clear_output(wait=True)
                    display(IPyImage(data=jpg_bytes))

            if max_frames is not None and frames >= max_frames:
                break
    except KeyboardInterrupt:
        print("Stopped by user.")
    finally:
        stats = drv.read_telemetry()
        cap.release()
        drv.close()

    dt = time.perf_counter() - t_start
    print(f"Real-time session ended: {frames} frames in {dt:.2f}s ({frames/dt if dt else 0:.2f} FPS)")
    print(f"Sparsity: {stats['sparsity_pct']:.2f}% gated | ON={stats['on_spikes']} OFF={stats['off_spikes']} SNN={stats['snn_spikes']} | BRAM writes={stats['bram_writes']}")
    return stats


def main():
    parser = argparse.ArgumentParser(description="PYNQ-Z2 Real-Time Neuromorphic 2D-to-3D Runner")
    parser.add_argument("--bitstream", default="neuro_3d.bit")
    parser.add_argument("--source", default="sample.mp4", help="Video file path or camera index (e.g. 0)")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument("--threshold", type=int, default=6)
    parser.add_argument("--disparity", type=int, default=16)
    parser.add_argument("--mode", choices=["anaglyph", "depth", "dvs"], default="anaglyph")
    parser.add_argument("--fclk", type=float, default=None)
    parser.add_argument("--no-loop", action="store_true")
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
        max_frames=args.max_frames,
    )


if __name__ == "__main__":
    main()

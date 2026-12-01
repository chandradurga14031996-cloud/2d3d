"""
PYNQ-Z2 Python Driver & Low-Power Neuromorphic Benchmark
for Pure-RTL Neuromorphic 2D-to-3D Accelerator (Vivado 2018.2, No HLS).

Deploy files to PYNQ-Z2 board:
  - deploy/neuro_3d_dma.bit
  - deploy/neuro_3d_dma.hwh
  - pynq_app/neuro_3d_dma_pynq.py
  - videos/sample.mp4
"""

import argparse
import time
import numpy as np
import cv2

try:
    from pynq import Overlay, allocate, Clocks
    PYNQ_AVAILABLE = True
except ImportError:
    PYNQ_AVAILABLE = False


class Neuro3DRTLDriver:
    """Driver for the Pure-RTL Neuromorphic 2D-to-3D IP + AXI DMA on PYNQ-Z2."""

    # AXI4-Lite Register Map (matches neuro_axi_lite_ctrl.v)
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

    DEPTH_MODE_MAP = {"anaglyph": 0, "depth": 1, "dvs": 2}

    def __init__(self, bitstream_path="neuro_3d_dma.bit", fclk_mhz=None):
        if not PYNQ_AVAILABLE:
            raise RuntimeError("pynq package not found. Run this script on the PYNQ-Z2 board.")

        if fclk_mhz is not None:
            Clocks.fclk0_mhz = float(fclk_mhz)
            print(f"[INFO] FCLK_CLK0 set to {Clocks.fclk0_mhz:.1f} MHz")

        print(f"[INFO] Loading overlay: {bitstream_path}")
        self.ol = Overlay(bitstream_path)
        self.ip = self.ol.neuro_3d_ip_0
        self.dma = self.ol.axi_dma_0

        version = self.ip.read(self.REG_VERSION_ID)
        print(f"[INFO] Connected to Neuro3D RTL IP (VERSION_ID=0x{version:08X})")
        if version != 0x4E330100:
            print("[WARN] Unexpected VERSION_ID! Verify correct bitstream/HWH.")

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
        depth_mode="anaglyph",
        invert_depth=False,
        bypass=False,
        power_gate_en=True,
    ):
        """Configure neuromorphic RTL parameters and allocate contiguous DMA buffers."""
        self.width = int(width)
        self.height = int(height)

        self.ip.write(self.REG_FRAME_WIDTH, self.width)
        self.ip.write(self.REG_FRAME_HEIGHT, self.height)

        dvs_reg = ((int(tau_shift) & 0x7) << 16) | ((int(noise_floor) & 0x3F) << 8) | (int(dvs_threshold) & 0x3F)
        self.ip.write(self.REG_DVS_PARAM, dvs_reg)

        lif_reg = ((int(syn_weight) & 0x1F) << 16) | ((int(beta_shift) & 0x7) << 8) | (int(lif_vth) & 0x1F)
        self.ip.write(self.REG_LIF_PARAM, lif_reg)

        mode_id = self.DEPTH_MODE_MAP.get(depth_mode, 0)
        stereo_reg = ((mode_id & 0x3) << 16) | ((int(strength_shift) & 0x3) << 8) | (int(max_disparity) & 0x1F)
        self.ip.write(self.REG_STEREO_PARAM, stereo_reg)

        ctrl = (
            (1 << 0)  # enable
            | ((1 if bypass else 0) << 1)
            | ((1 if invert_depth else 0) << 2)
            | ((1 if power_gate_en else 0) << 3)
            | (1 << 4)  # stream_mode = 1 (DMA frame-counter TLAST)
            | (1 << 5)  # soft_reset pulse
            | (1 << 6)  # clear_stats pulse
        )
        self.ip.write(self.REG_CTRL, ctrl)

        # Allocate/reallocate DMA frame buffers
        if self.in_buf is not None:
            self.in_buf.freebuffer()
        if self.out_buf is not None:
            self.out_buf.freebuffer()
        self.in_buf = allocate(shape=(self.height, self.width), dtype=np.uint32)
        self.out_buf = allocate(shape=(self.height, self.width), dtype=np.uint32)

    def clear_stats(self):
        ctrl = self.ip.read(self.REG_CTRL)
        self.ip.write(self.REG_CTRL, ctrl | (1 << 6))

    def read_stats(self):
        total_px = self.ip.read(self.REG_STAT_PIXELS)
        on_spk = self.ip.read(self.REG_STAT_ON_SPIKES)
        off_spk = self.ip.read(self.REG_STAT_OFF_SPIKES)
        snn_spk = self.ip.read(self.REG_STAT_SNN_SPIKES)
        gated = self.ip.read(self.REG_STAT_GATED)
        bram_wr = self.ip.read(self.REG_STAT_BRAM_WRITES)
        sparsity_pct = (100.0 * gated / total_px) if total_px > 0 else 0.0
        return {
            "total_pixels": total_px,
            "on_spikes": on_spk,
            "off_spikes": off_spk,
            "snn_spikes": snn_spk,
            "gated_cycles": gated,
            "bram_writes": bram_wr,
            "sparsity_pct": sparsity_pct,
        }

    def process_frame(self, bgr_frame):
        """Send one BGR frame through FPGA RTL via AXI DMA and return processed BGR frame."""
        if bgr_frame.shape[1] != self.width or bgr_frame.shape[0] != self.height:
            bgr_frame = cv2.resize(bgr_frame, (self.width, self.height), interpolation=cv2.INTER_AREA)

        # Pack BGR -> 0x00RRGGBB uint32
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
        out_bgr[:, :, 2] = (out_u32 >> 16) & 0xFF  # R
        out_bgr[:, :, 1] = (out_u32 >> 8) & 0xFF   # G
        out_bgr[:, :, 0] = out_u32 & 0xFF          # B
        return out_bgr

    def close(self):
        if self.in_buf is not None:
            self.in_buf.freebuffer()
        if self.out_buf is not None:
            self.out_buf.freebuffer()


def run_video(args):
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise FileNotFoundError(f"Could not open video: {args.video}")

    src_fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    drv = Neuro3DRTLDriver(args.bitstream, fclk_mhz=args.fclk)
    drv.configure(
        width=args.width,
        height=args.height,
        dvs_threshold=args.threshold,
        max_disparity=args.disparity,
        depth_mode=args.mode,
        power_gate_en=not args.no_power_gate,
    )

    writer = None
    if args.out:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(args.out, fourcc, src_fps, (args.width, args.height))

    frame_count = 0
    t_start = time.perf_counter()

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            out_frame = drv.process_frame(frame)
            if writer is not None:
                writer.write(out_frame)
            frame_count += 1
            if args.max_frames and frame_count >= args.max_frames:
                break
    finally:
        elapsed = time.perf_counter() - t_start
        stats = drv.read_stats()
        cap.release()
        if writer is not None:
            writer.release()
        drv.close()

    fps = frame_count / elapsed if elapsed > 0 else 0.0
    print("\n" + "=" * 64)
    print(f"Processed {frame_count} frames ({args.width}x{args.height}) in {elapsed:.2f}s -> {fps:.2f} FPS")
    print(f"Power Gate Enabled : {not args.no_power_gate}")
    print(f"Hardware Sparsity  : {stats['sparsity_pct']:.2f}% gated ({stats['gated_cycles']} / {stats['total_pixels']} px)")
    print(f"Retinal DVS Spikes : ON={stats['on_spikes']}, OFF={stats['off_spikes']}")
    print(f"LIF SNN Spikes     : {stats['snn_spikes']}")
    print(f"BRAM State Writes  : {stats['bram_writes']}")
    print("=" * 64)


def run_benchmark(args):
    """Compare Event-Gated Neuromorphic Mode vs Dense Baseline Mode on PYNQ-Z2."""
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise FileNotFoundError(f"Could not open video: {args.video}")

    frames = []
    while len(frames) < args.max_frames:
        ret, frame = cap.read()
        if not ret:
            break
        frames.append(cv2.resize(frame, (args.width, args.height)))
    cap.release()

    if not frames:
        raise RuntimeError("No frames loaded from video.")

    drv = Neuro3DRTLDriver(args.bitstream, fclk_mhz=args.fclk)
    try:
        for label, pg_en in [("DENSE BASELINE (power_gate_en=0)", False),
                             ("NEUROMORPHIC EVENT-GATED (power_gate_en=1)", True)]:
            drv.configure(
                width=args.width,
                height=args.height,
                dvs_threshold=args.threshold,
                max_disparity=args.disparity,
                depth_mode="anaglyph",
                power_gate_en=pg_en,
            )
            t0 = time.perf_counter()
            for f in frames:
                _ = drv.process_frame(f)
            dt = time.perf_counter() - t0
            st = drv.read_stats()
            print(f"\n--- {label} ---")
            print(f"  Throughput  : {len(frames)/dt:.2f} FPS ({1000*dt/len(frames):.2f} ms/frame)")
            print(f"  Gated Cycles: {st['sparsity_pct']:.2f}% ({st['gated_cycles']}/{st['total_pixels']})")
            print(f"  BRAM Writes : {st['bram_writes']}")
            print(f"  Spikes      : ON={st['on_spikes']}, OFF={st['off_spikes']}, SNN={st['snn_spikes']}")
    finally:
        drv.close()


def main():
    parser = argparse.ArgumentParser(description="PYNQ-Z2 Pure-RTL Neuromorphic 2D-to-3D Runner")
    parser.add_argument("--bitstream", default="neuro_3d_dma.bit", help="Path to .bit file")
    parser.add_argument("--video", default="videos/sample.mp4", help="Input video path")
    parser.add_argument("--out", default="out_neuro_3d.mp4", help="Output video path (empty to skip)")
    parser.add_argument("--width", type=int, default=640, help="Frame width")
    parser.add_argument("--height", type=int, default=360, help="Frame height")
    parser.add_argument("--threshold", type=int, default=6, help="DVS log contrast threshold (0..63)")
    parser.add_argument("--disparity", type=int, default=16, help="Max stereo disparity in pixels (0..31)")
    parser.add_argument("--mode", choices=["anaglyph", "depth", "dvs"], default="anaglyph")
    parser.add_argument("--fclk", type=float, default=None, help="Optional PL FCLK0 MHz (e.g. 50 or 100)")
    parser.add_argument("--max-frames", type=int, default=150, help="Max frames to process")
    parser.add_argument("--no-power-gate", action="store_true", help="Disable event gating (dense baseline)")
    parser.add_argument("--benchmark", action="store_true", help="Run dense vs sparse A/B benchmark")
    args = parser.parse_args()

    if args.benchmark:
        run_benchmark(args)
    else:
        run_video(args)


if __name__ == "__main__":
    main()

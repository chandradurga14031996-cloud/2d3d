"""
PYNQ-Z2 Runtime Application for Pure-RTL Neuromorphic 2D-to-3D Accelerator
(Vivado 2018.2, No HLS).

Deploy these files to the PYNQ-Z2 board (e.g. /home/xilinx/neuro_3d/):
  - deploy/neuro_3d.bit
  - deploy/neuro_3d.hwh
  - pynq_app/neuro_3d_pynq.py
  - videos/sample.mp4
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


def main():
    parser = argparse.ArgumentParser(description="PYNQ-Z2 Neuromorphic 2D-to-3D Runner")
    parser.add_argument("--bitstream", default="neuro_3d.bit")
    parser.add_argument("--video", default="sample.mp4")
    parser.add_argument("--out", default="sample_3d.mp4")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument("--threshold", type=int, default=6)
    parser.add_argument("--disparity", type=int, default=16)
    parser.add_argument("--mode", choices=["anaglyph", "depth", "dvs"], default="anaglyph")
    parser.add_argument("--fclk", type=float, default=None, help="Optional PL clock MHz (e.g. 50 or 100)")
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        raise FileNotFoundError(f"Cannot open video: {args.video}")

    src_fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    drv = Neuro3DRTL(args.bitstream, fclk_mhz=args.fclk)
    drv.configure(
        width=args.width,
        height=args.height,
        dvs_threshold=args.threshold,
        max_disparity=args.disparity,
        mode=args.mode,
    )

    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), src_fps, (args.width, args.height))
    frames = 0
    t0 = time.perf_counter()

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            writer.write(drv.process_frame(frame))
            frames += 1
    finally:
        dt = time.perf_counter() - t0
        stats = drv.read_telemetry()
        cap.release()
        writer.release()
        drv.close()

    print(f"Processed {frames} frames in {dt:.2f}s ({frames/dt:.2f} FPS)")
    print(f"Sparsity: {stats['sparsity_pct']:.2f}% gated | ON={stats['on_spikes']} OFF={stats['off_spikes']} SNN={stats['snn_spikes']} | BRAM writes={stats['bram_writes']}")


if __name__ == "__main__":
    main()

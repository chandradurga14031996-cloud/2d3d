# Pure-RTL Low-Power Neuromorphic 2D-to-3D IP for PYNQ-Z2 (Vivado 2018.2, No HLS)

This folder implements the neuromorphic 2D-to-3D pipeline (`neuro/`) as a **pure Verilog RTL hardware accelerator** built exclusively with **Xilinx Vivado 2018.2** (zero Vitis/Vivado HLS) targeting the **PYNQ-Z2 (`xc7z020clg400-1`)**.

---

## Architecture & Low-Power Neuromorphic Features

1. **True Temporal On-Chip State in BRAM (Zero External DDR3 Neuron Traffic):**
   - Stores a `320 x 180` neuromorphic receptive-field grid in **~26 BRAM36k blocks** (`57,600 x 16-bit` packed state: `6-bit log_prev`, `5-bit time_surface`, `5-bit LIF V_mem`).
   - Automatically maps `320x180`, `640x360`, `1280x720`, or `1920x1080` frames using bit-shift receptive fields and updates each macro-cell once per frame.
2. **Zero-DSP Multiplier-Free Arithmetic:**
   - Shift-add luminance (`77*R + 150*G + 29*B >> 8`), 256x6 Log-LUT ROM, bit-shift exponential time-surface decay, bit-shift LIF neuron membrane leak, Manhattan time-surface gradient, and serial Q8.8 perspective divider.
3. **Activity-Gated Datapath & BRAM Write Suppression (`power_gate_en`):**
   - Static/quiescent pixels (`|log_curr - log_prev| <= threshold` and `time_surface == 0` and `V_mem == 0`) isolate downstream operands, hold SNN registers, and suppress BRAM writes.
   - Built-in hardware telemetry counters (`STAT_TOTAL_PIXELS`, `STAT_ON_SPIKES`, `STAT_OFF_SPIKES`, `STAT_SNN_SPIKES`, `STAT_GATED_CYCLES`, `STAT_BRAM_WRITES`) let Python read exact hardware sparsity % directly from the FPGA.

---

## Directory Layout

| Path | Purpose |
| :--- | :--- |
| `rtl/log_lut_rom.v` | 256 x 6-bit retinal logarithmic photoreceptor LUT |
| `rtl/neuro_axi_lite_ctrl.v` | AXI4-Lite control & telemetry register slave |
| `rtl/neuro_3d_core_rtl.v` | 5-stage stall-safe neuromorphic DVS + Time-Surface + LIF SNN + Stereo core |
| `rtl/neuro_3d_rtl_top.v` | Vivado IP Packager top-level wrapper (`s_axi_ctrl`, `s_axis`, `m_axis`) |
| `sim/tb_neuro_3d_rtl.v` | Self-checking Verilog testbench (`xsim`) |
| `vivado/package_ip.tcl` | Vivado 2018.2 `ipx::package_project` script |
| `vivado/build_dma_overlay_2018_2.tcl` | Builds `neuro_3d_dma.bit` & `neuro_3d_dma.hwh` with `power_opt_design` |
| `pynq_app/neuro_3d_dma_pynq.py` | PYNQ-Z2 Python driver, video runner & dense-vs-sparse benchmark |

---

## Quick Start

### 1. Run RTL Simulation (`Vivado 2018.2 xsim`)
```powershell
cd fpga_pynq_rtl\sim\work
C:\Xilinx\Vivado\2018.2\bin\xvlog.bat ..\..\rtl\log_lut_rom.v ..\..\rtl\neuro_axi_lite_ctrl.v ..\..\rtl\neuro_3d_core_rtl.v ..\..\rtl\neuro_3d_rtl_top.v ..\tb_neuro_3d_rtl.v
C:\Xilinx\Vivado\2018.2\bin\xelab.bat -debug typical tb_neuro_3d_rtl -s sim_snap
C:\Xilinx\Vivado\2018.2\bin\xsim.bat sim_snap -runall
```

### 2. Build Bitstream & Reports (`Vivado 2018.2`)
```powershell
cd fpga_pynq_rtl\vivado
C:\Xilinx\Vivado\2018.2\bin\vivado.bat -mode batch -source build_dma_overlay_2018_2.tcl
```
Outputs:
- `deploy/neuro_3d_dma.bit` & `deploy/neuro_3d_dma.hwh`
- `reports/utilization.rpt`, `reports/timing_summary.rpt`, `reports/power_vectorless.rpt`

### 3. Test & Benchmark on PYNQ-Z2 Board
Copy `deploy/neuro_3d_dma.bit`, `deploy/neuro_3d_dma.hwh`, `pynq_app/neuro_3d_dma_pynq.py`, and `videos/sample.mp4` to `/home/xilinx/neuro_3d_rtl/` on your PYNQ-Z2, then run:
```bash
sudo python3 neuro_3d_dma_pynq.py --video sample.mp4 --out sample_3d.mp4
sudo python3 neuro_3d_dma_pynq.py --video sample.mp4 --benchmark
sudo python3 neuro_3d_dma_pynq.py --video sample.mp4 --benchmark --fclk 50
```

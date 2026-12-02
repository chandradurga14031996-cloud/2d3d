# PYNQ-Z2 Pure-RTL Neuromorphic 2D-to-3D Implementation (Vivado 2018.2, No HLS)

Clean implementation-only package targeting **PYNQ-Z2 (`xc7z020clg400-1`)** using **Vivado 2018.2** (pure Verilog RTL, no HLS, no simulation/SAIF scripts).

## Contents

| File | Description |
| :--- | :--- |
| `rtl/log_lut_rom.v` | 256 x 6-bit retinal logarithmic LUT |
| `rtl/neuro_axi_lite_ctrl.v` | AXI4-Lite control & telemetry registers |
| `rtl/neuro_3d_core_rtl.v` | Zero-DSP, event-gated DVS + Time-Surface + LIF SNN + Stereo core |
| `rtl/neuro_3d_rtl_top.v` | Top-level IP wrapper (`s_axi_ctrl`, `s_axis`, `m_axis`) |
| `vivado/package_ip.tcl` | Vivado 2018.2 IP Packager script |
| `vivado/build_overlay_2018_2.tcl` | Vivado 2018.2 build script (`neuro_3d.bit` + `neuro_3d.hwh`) |
| `pynq_app/neuro_3d_pynq.py` | PYNQ-Z2 Python runtime application |

## Build Bitstream (Vivado 2018.2)

```powershell
cd fpga_pynq_rtl_impl\vivado
C:\Xilinx\Vivado\2018.2\bin\vivado.bat -mode batch -nojournal -nolog -source build_overlay_2018_2.tcl
```

Outputs:
- `deploy/neuro_3d.bit`
- `deploy/neuro_3d.hwh`
- `reports/utilization.rpt`
- `reports/timing_summary.rpt`

## Run on PYNQ-Z2

Copy `deploy/neuro_3d.bit`, `deploy/neuro_3d.hwh`, `pynq_app/neuro_3d_pynq.py`, and `videos/sample.mp4` to `/home/xilinx/neuro_3d/` on your PYNQ-Z2 board, then run:

```bash
sudo python3 neuro_3d_pynq.py --video sample.mp4 --out sample_3d.mp4
```

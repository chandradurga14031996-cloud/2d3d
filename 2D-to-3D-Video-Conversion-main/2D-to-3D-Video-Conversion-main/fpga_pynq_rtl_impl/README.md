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
| `pynq_app/neuro_3d_pynq.py` | PYNQ-Z2 Python driver (CLI & Jupyter-safe) |
| `pynq_app/neuro_3d_pynq.ipynb` | PYNQ-Z2 Jupyter Notebook ready to upload and run |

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

## Run on PYNQ-Z2 (Jupyter Notebook)

1. Upload `deploy/neuro_3d.bit`, `deploy/neuro_3d.hwh`, `pynq_app/neuro_3d_pynq.py`, `pynq_app/neuro_3d_pynq.ipynb`, and `videos/sample.mp4` into `/home/xilinx/jupyter_notebooks/neuro_3d/` on your PYNQ-Z2.
2. Open `neuro_3d_pynq.ipynb` in PYNQ Jupyter (`http://pynq:9090`) and run all cells.

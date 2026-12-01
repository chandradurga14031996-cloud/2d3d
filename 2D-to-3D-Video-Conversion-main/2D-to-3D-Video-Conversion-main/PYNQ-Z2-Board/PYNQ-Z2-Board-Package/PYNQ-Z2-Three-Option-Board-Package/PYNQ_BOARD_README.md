# PYNQ-Z2 Three-Option Video Suite

This is a **board deployment package** for the PYNQ-Z2. It is separate from the original desktop project. It deliberately excludes PyTorch, TorchVision, Hugging Face, Transformers, PySide6 and the unfinished custom FPGA overlay.

## Menu
1. **Real-Time 3D Video Player + Audio (main option)** — lightweight OpenCV/NumPy depth approximation, stereo remapping, red/cyan anaglyph output and optional source audio through the board's ADAU1761 headphone output.
2. **Neuromorphic 3D + Audio** — the project's pure-Python/OpenCV/NumPy DVS + time-surface + LIF spiking simulation, stereo/anaglyph output and optional audio. This is a bio-inspired algorithmic model, **not a trained deep-learning neural network**.
3. **Live Depth Model Preview** — plays a video through the same neuromorphic engine and displays original video beside a colour depth visualization on HDMI. It is a live preview from a video file, not a camera capture application.
4. Exit.

## Important hardware truth
The PYNQ-Z2 is an ARM-based embedded board. These options run their processing on the ARM CPU and use the standard PYNQ-Z2 Base Overlay for HDMI/audio. Processing may be slow and frames may be skipped. Option 1 is configured as the primary, lower-cost processing path. Option 2 and 3 are included as runnable CPU algorithms, not guaranteed real-time AI accelerators.

**No software ZIP can be truthfully guaranteed as hardware-tested without running it on the actual board.** The package has been syntax-checked and its imports/algorithms can be checked on a desktop, but `pynq` hardware APIs, board image version, codec support, HDMI monitor and headphone output must be verified on the target board. No further code changes should be necessary if the installed PYNQ image/API matches the documented Base Overlay interfaces, but hardware-specific troubleshooting may still be needed.

## Board prerequisites
- PYNQ-Z2 with a working PYNQ image and standard `base.bit` Base Overlay.
- Python packages available in the board image: `pynq`, `opencv-python`/OpenCV, `numpy`.
- FFmpeg for audio extraction (Options 1 and 2): `sudo apt update && sudo apt install -y ffmpeg`
- HDMI monitor connected to HDMI OUT.
- Headphones/speakers connected to the board's headphone output for audio.

Do not install desktop-only packages or PyTorch/Hugging Face for this deployment.

## Copy and run
1. Extract this ZIP on the board, for example in `/home/xilinx/`.
2. Open a terminal in the extracted `PYNQ-Z2-Three-Option-Board-Package` folder.
3. Run:
   `python3 run_pynq_suite.py`
4. Select 1, 2, or 3. Press Enter to use `videos/sample.mp4`, or enter another video path.
5. Use MP4/H.264 or another video codec supported by the board's OpenCV/FFmpeg build. For audio, the source must contain a decodable audio stream.

You can also run:
`python3 run_pynq_suite.py --video videos/sample.mp4 --max-width 240`

## Performance settings
- Default processing width: 320 pixels. Try `--max-width 240` or `--max-width 160` if Option 1 drops too many frames.
- A smaller width reduces CPU load but also reduces 3D detail.
- Source audio is extracted to 48 kHz, stereo, 16-bit PCM WAV before playback. If a video has no audio track, video playback continues silently.
- Playback follows a monotonic software clock and may skip late frames. This is practical synchronization, not sample-accurate hardware genlock.

## 3D viewing
Option 1 and 2 output red/cyan anaglyph video; use red/cyan anaglyph glasses. Option 3 shows a side-by-side original/depth visualization and is for preview/debugging, not anaglyph glasses.

## Troubleshooting
- `No module named pynq`: the script is being run on a normal PC or a non-PYNQ environment. Run it on the PYNQ-Z2 image.
- `FFmpeg is required`: install FFmpeg with the apt command above.
- No HDMI image: check HDMI OUT (not HDMI IN), monitor input selection, and that the board booted with its Base Overlay.
- No sound: check headphones are connected to the headphone jack, system/codec volume, and that the source file has an audio stream.
- Very slow playback: lower `--max-width` to 240 or 160; skipped frames are expected when the ARM CPU cannot meet the source FPS.

## Package contents
Only the files required by the three board options, their core algorithms, sample video, settings and documentation are included. The original desktop project remains untouched and should be kept as a separate backup.

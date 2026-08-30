# GBA Color Correction Lab

A standalone web app that reproduces the Gamebub handheld's GBA color
correction pipeline in the browser, including its fixed-point precision, so
banding/quantization artifacts can be inspected directly.

Reproduces:
- `gamebub/firmware/handheld/src/bitstream/util/color_correction.rs` (presets, gamma table + matrix quantization)
- `gamebub/fpga/src/main/scala/lib/video/ColorCorrection.scala` (per-pixel hardware math: input gamma LUT -> Q10 3x3 matrix -> output gamma LUT)

## Running

Browsers block reading pixel data (`getImageData`) from images loaded over
`file://`, so serve the folder over local HTTP instead of double-clicking
`index.html`:

```sh
cd gba-color-correction-lab
python3 -m http.server 8000
```

Then open http://localhost:8000.

## Usage

- Load a PNG screenshot (or use the bundled `default.png` gradient/step test
  pattern, which is designed to make banding obvious).
- Pick a preset (None/GBA/GBA SP/NDS/NDS Lite/NSO GBA) to load its gamma,
  luminance, and 3x3 matrix — all fields remain editable afterward.
- The "Fixed-point precision" section exposes the same bit depths as the
  hardware module (5-bit input, 10-bit internal, Q10 matrix, 6-bit output
  table/output) — lower them to exaggerate banding, or raise them to see how
  much precision would eliminate it.
- "Save corrected PNG" exports the image at the same pixel scale currently
  shown in the preview.

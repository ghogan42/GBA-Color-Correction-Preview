"use strict";

/*
 * Reproduces the Gamebub handheld GBA color correction pipeline:
 *   firmware: gamebub/firmware/handheld/src/bitstream/util/color_correction.rs
 *   hardware: gamebub/fpga/src/main/scala/lib/video/ColorCorrection.scala
 *
 * Pipeline per pixel, per channel:
 *   1. quantize source 8-bit channel down to `inputDepth` bits (native RGB framebuffer depth)
 *   2. look up input gamma table -> `internalDepth`-bit linear-ish value
 *   3. 3x3 fixed-point (Q`matrixDepth`) matrix multiply-accumulate across R,G,B
 *   4. arithmetic shift right by matrixDepth (floor division), clamp to internalDepth range
 *   5. shift down to outputTableDepth to index the output gamma table
 *   6. look up output gamma table -> `outputDepth`-bit final value
 *
 * All rounding/truncation choices mirror the Rust `as` casts (truncate toward zero)
 * and the Chisel SInt arithmetic right shift (floor division), since those are the
 * source of the real hardware's banding behavior.
 */

const PRESETS = [
  {
    name: "None",
    inGamma: 1.0,
    outGamma: 1.0,
    luminance: 1.0,
    matrix: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
  },
  {
    name: "GBA",
    inGamma: 2.2,
    outGamma: 2.2,
    luminance: 0.91,
    matrix: [0.905, 0.195, -0.1, 0.1, 0.65, 0.25, 0.1575, 0.1425, 0.7],
  },
  {
    name: "GBA SP",
    inGamma: 2.2,
    outGamma: 2.2,
    luminance: 0.935,
    matrix: [0.96, 0.11, -0.07, 0.0325, 0.89, 0.0775, 0.001, -0.03, 1.029],
  },
  {
    name: "NDS",
    inGamma: 2.2,
    outGamma: 2.2,
    luminance: 0.905,
    matrix: [0.835, 0.27, -0.105, 0.10, 0.6375, 0.2625, 0.105, 0.175, 0.72],
  },
  {
    name: "NDS Lite",
    inGamma: 2.2,
    outGamma: 2.2,
    luminance: 0.935,
    matrix: [0.93, 0.14, -0.07, 0.025, 0.90, 0.075, 0.008, -0.03, 1.022],
  },
  {
    name: "NSO GBA",
    inGamma: 2.2 + 0.8,
    outGamma: 2.2,
    luminance: 1.0,
    matrix: [0.865, 0.1225, 0.0125, 0.0575, 0.925, 0.0125, 0.0575, 0.1225, 0.82],
  },
  {
    // Average of GBA, NDS, NDS Lite, NSO GBA (None and GBA SP excluded).
    // Coefficients computed with a Python script averaging each matrix
    // cell and luminance across those 4 presets; gamma fixed at 2.2 in / 2.0 out.
    name: "Unused AVG",
    inGamma: 2.2,
    outGamma: 2.0,
    luminance: 0.9375,
    matrix: [0.88375, 0.181875, -0.065625, 0.070625, 0.778125, 0.15, 0.082, 0.1025, 0.8155],
  },
];

const DEFAULT_DEPTHS = {
  inputDepth: 5,
  internalDepth: 10,
  matrixDepth: 10,
  outputTableDepth: 6,
  outputDepth: 6,
};

// ---- Fixed point helpers, matching Rust `as` cast semantics ------------

// Rust `f32 as u16` / `f32 as i16`: saturate to the target range, then
// truncate toward zero (NOT floor, NOT round).
function toIntSaturating(x, min, max) {
  if (Number.isNaN(x)) return 0;
  const clamped = Math.min(max, Math.max(min, x));
  return Math.trunc(clamped);
}

function clampInt(x, min, max) {
  return Math.min(max, Math.max(min, x));
}

// Wrap a value into an N-bit two's complement signed register, matching what
// happens if a quantized coefficient doesn't fit the hardware's matrix
// register width (matrixDepth + 2 bits).
function wrapSigned(x, bits) {
  const range = 1 << bits;
  const half = range >> 1;
  let v = ((x % range) + range) % range;
  if (v >= half) v -= range;
  return v;
}

function makeGammaTable(length, gamma, luminance, depth) {
  const table = new Int32Array(length);
  const maxVal = (1 << depth) - 1;
  for (let i = 0; i < length; i++) {
    const normal = i / (length - 1);
    const linear = Math.pow(normal, gamma);
    const screen = linear * luminance;
    // Rust: ((screen * (1<<depth) as f32) as u16).clamp(0, (1<<depth)-1)
    const raw = toIntSaturating(screen * (1 << depth), 0, 65535);
    table[i] = clampInt(raw, 0, maxVal);
  }
  return table;
}

function quantizeMatrix(matrix9, matrixDepth) {
  const scale = 1 << matrixDepth;
  const regBits = matrixDepth + 2;
  return matrix9.map((x) => {
    // Rust: (x * scale) as i16 as u16
    const q = toIntSaturating(x * scale, -32768, 32767);
    // Hardware register is only (matrixDepth+2) bits wide.
    return wrapSigned(q, Math.min(regBits, 16));
  });
}

// ---- Core pixel pipeline -------------------------------------------------

function buildPipeline(params) {
  const { inGamma, outGamma, luminance, matrix, depths, simulateInputQuant } = params;
  const { inputDepth, internalDepth, matrixDepth, outputTableDepth, outputDepth } = depths;

  const inputTable = makeGammaTable(1 << inputDepth, inGamma, luminance, internalDepth);
  const outputTable = makeGammaTable(1 << outputTableDepth, 1.0 / outGamma, 1.0, outputDepth);
  const qMatrix = quantizeMatrix(matrix, matrixDepth);

  const internalMax = (1 << internalDepth) - 1;
  const shiftToIndex = Math.max(0, internalDepth - outputTableDepth);
  const outMaxLevel = (1 << outputDepth) - 1;
  const inputShift = Math.max(0, 8 - inputDepth);

  function quantizeIn8(v8) {
    if (!simulateInputQuant) {
      // Still must map into the table's index domain.
      return Math.min((1 << inputDepth) - 1, Math.round((v8 / 255) * ((1 << inputDepth) - 1)));
    }
    return v8 >> inputShift;
  }

  function to8bit(vOut) {
    if (outputDepth === 8) return vOut;
    if (outputDepth > 8) return vOut >> (outputDepth - 8);
    // Bit replication, matching how the panel/DAC widens a narrow value
    // (top bits repeated into the low bits) rather than plain scaling.
    const shift = 8 - outputDepth;
    let v = vOut << shift;
    let filled = outputDepth;
    let src = vOut;
    while (filled < 8) {
      const take = Math.min(filled, 8 - filled);
      v |= src >> (filled - take);
      filled += take;
    }
    return v & 0xff;
  }

  function transformPixel(r8, g8, b8) {
    const rIn = quantizeIn8(r8);
    const gIn = quantizeIn8(g8);
    const bIn = quantizeIn8(b8);

    const r = inputTable[rIn];
    const g = inputTable[gIn];
    const b = inputTable[bIn];

    const sumR = r * qMatrix[0] + g * qMatrix[1] + b * qMatrix[2];
    const sumG = r * qMatrix[3] + g * qMatrix[4] + b * qMatrix[5];
    const sumB = r * qMatrix[6] + g * qMatrix[7] + b * qMatrix[8];

    // Chisel `sum >> matrixDepth` on an SInt is an arithmetic (floor) shift.
    const scale = 1 << matrixDepth;
    const cR = Math.floor(sumR / scale);
    const cG = Math.floor(sumG / scale);
    const cB = Math.floor(sumB / scale);

    const clR = clampInt(cR, 0, internalMax);
    const clG = clampInt(cG, 0, internalMax);
    const clB = clampInt(cB, 0, internalMax);

    const idxScale = 1 << shiftToIndex;
    const idxR = Math.floor(clR / idxScale);
    const idxG = Math.floor(clG / idxScale);
    const idxB = Math.floor(clB / idxScale);

    const outR = outputTable[Math.min(idxR, outputTable.length - 1)];
    const outG = outputTable[Math.min(idxG, outputTable.length - 1)];
    const outB = outputTable[Math.min(idxB, outputTable.length - 1)];

    return [to8bit(outR), to8bit(outG), to8bit(outB)];
  }

  return { transformPixel, inputTable, outputTable, qMatrix, outMaxLevel };
}

function applyToImageData(srcData, params) {
  const { transformPixel } = buildPipeline(params);
  const out = new ImageData(srcData.width, srcData.height);
  const s = srcData.data;
  const d = out.data;
  for (let i = 0; i < s.length; i += 4) {
    const [r, g, b] = transformPixel(s[i], s[i + 1], s[i + 2]);
    d[i] = r;
    d[i + 1] = g;
    d[i + 2] = b;
    d[i + 3] = s[i + 3];
  }
  return out;
}

// ---- UI wiring ------------------------------------------------------------

const els = {
  fileInput: document.getElementById("fileInput"),
  resetImageBtn: document.getElementById("resetImageBtn"),
  presetSelect: document.getElementById("presetSelect"),
  inGamma: document.getElementById("inGamma"),
  outGamma: document.getElementById("outGamma"),
  luminance: document.getElementById("luminance"),
  matrixGrid: document.getElementById("matrixGrid"),
  inputDepth: document.getElementById("inputDepth"),
  internalDepth: document.getElementById("internalDepth"),
  matrixDepth: document.getElementById("matrixDepth"),
  outputTableDepth: document.getElementById("outputTableDepth"),
  outputDepth: document.getElementById("outputDepth"),
  simulateInputQuant: document.getElementById("simulateInputQuant"),
  fitWidth: document.getElementById("fitWidth"),
  scaleInput: document.getElementById("scaleInput"),
  showOriginal: document.getElementById("showOriginal"),
  saveBtn: document.getElementById("saveBtn"),
  previewCanvas: document.getElementById("previewCanvas"),
  previewWrap: document.getElementById("previewWrap"),
  dimsInfo: document.getElementById("dimsInfo"),
};

const matrixInputs = [];
for (let i = 0; i < 9; i++) {
  const input = document.createElement("input");
  input.type = "number";
  input.step = "0.0001";
  input.dataset.idx = String(i);
  els.matrixGrid.appendChild(input);
  matrixInputs.push(input);
}

const sourceCanvas = document.createElement("canvas");
const sourceCtx = sourceCanvas.getContext("2d", { willReadFrequently: true });
let correctedCanvas = document.createElement("canvas");
let correctedCtx = correctedCanvas.getContext("2d");

function loadPreset(idx) {
  const preset = PRESETS[idx];
  els.inGamma.value = preset.inGamma;
  els.outGamma.value = preset.outGamma;
  els.luminance.value = preset.luminance;
  preset.matrix.forEach((v, i) => (matrixInputs[i].value = v));
}

function currentParams() {
  return {
    inGamma: parseFloat(els.inGamma.value) || 0,
    outGamma: parseFloat(els.outGamma.value) || 1,
    luminance: parseFloat(els.luminance.value) || 0,
    matrix: matrixInputs.map((el) => parseFloat(el.value) || 0),
    depths: {
      inputDepth: clampInt(parseInt(els.inputDepth.value, 10) || 1, 1, 12),
      internalDepth: clampInt(parseInt(els.internalDepth.value, 10) || 1, 1, 16),
      matrixDepth: clampInt(parseInt(els.matrixDepth.value, 10) || 1, 1, 16),
      outputTableDepth: clampInt(parseInt(els.outputTableDepth.value, 10) || 1, 1, 12),
      outputDepth: clampInt(parseInt(els.outputDepth.value, 10) || 1, 1, 12),
    },
    simulateInputQuant: els.simulateInputQuant.checked,
  };
}

function initDepthInputs() {
  els.inputDepth.value = DEFAULT_DEPTHS.inputDepth;
  els.internalDepth.value = DEFAULT_DEPTHS.internalDepth;
  els.matrixDepth.value = DEFAULT_DEPTHS.matrixDepth;
  els.outputTableDepth.value = DEFAULT_DEPTHS.outputTableDepth;
  els.outputDepth.value = DEFAULT_DEPTHS.outputDepth;
}

function computeScale(srcW) {
  if (els.fitWidth.checked) {
    const available = els.previewWrap.clientWidth || srcW;
    const scale = Math.max(1, Math.floor(available / srcW));
    els.scaleInput.value = scale;
    return scale;
  }
  return Math.max(1, parseInt(els.scaleInput.value, 10) || 1);
}

function render() {
  if (!sourceCanvas.width || !sourceCanvas.height) return;

  const srcData = sourceCtx.getImageData(0, 0, sourceCanvas.width, sourceCanvas.height);

  let resultData;
  if (els.showOriginal.checked) {
    resultData = srcData;
  } else {
    resultData = applyToImageData(srcData, currentParams());
  }

  correctedCanvas.width = resultData.width;
  correctedCanvas.height = resultData.height;
  correctedCtx.putImageData(resultData, 0, 0);

  const scale = computeScale(resultData.width);
  const outW = resultData.width * scale;
  const outH = resultData.height * scale;

  els.previewCanvas.width = outW;
  els.previewCanvas.height = outH;
  const pctx = els.previewCanvas.getContext("2d");
  pctx.imageSmoothingEnabled = false;
  pctx.clearRect(0, 0, outW, outH);
  pctx.drawImage(correctedCanvas, 0, 0, outW, outH);

  els.dimsInfo.textContent =
    `Source: ${resultData.width}×${resultData.height}px  →  ` +
    `Preview/export: ${outW}×${outH}px (${scale}x)`;
}

function loadImage(src) {
  const img = new Image();
  img.onload = () => {
    sourceCanvas.width = img.naturalWidth;
    sourceCanvas.height = img.naturalHeight;
    sourceCtx.imageSmoothingEnabled = false;
    sourceCtx.clearRect(0, 0, sourceCanvas.width, sourceCanvas.height);
    sourceCtx.drawImage(img, 0, 0);
    render();
  };
  img.onerror = () => {
    console.error("Failed to load image", src);
  };
  img.src = src;
}

els.fileInput.addEventListener("change", (e) => {
  const file = e.target.files[0];
  if (!file) return;
  const url = URL.createObjectURL(file);
  loadImage(url);
});

els.resetImageBtn.addEventListener("click", () => loadImage("default.png"));

els.presetSelect.addEventListener("change", (e) => {
  loadPreset(parseInt(e.target.value, 10));
  render();
});

[
  els.inGamma,
  els.outGamma,
  els.luminance,
  els.inputDepth,
  els.internalDepth,
  els.matrixDepth,
  els.outputTableDepth,
  els.outputDepth,
  els.simulateInputQuant,
  els.showOriginal,
  els.scaleInput,
  els.fitWidth,
  ...matrixInputs,
].forEach((el) => {
  el.addEventListener("input", render);
  el.addEventListener("change", render);
});

window.addEventListener("resize", () => {
  if (els.fitWidth.checked) render();
});

els.saveBtn.addEventListener("click", () => {
  els.previewCanvas.toBlob((blob) => {
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    const presetName = PRESETS[parseInt(els.presetSelect.value, 10)].name.replace(/\s+/g, "-");
    a.download = `gba-color-correction-${presetName}.png`;
    a.click();
    URL.revokeObjectURL(a.href);
  }, "image/png");
});

// ---- Init ------------------------------------------------------------------

initDepthInputs();
loadPreset(1); // "GBA" preset, matches firmware default (gba-colors key default = 1)
loadImage("default.png");

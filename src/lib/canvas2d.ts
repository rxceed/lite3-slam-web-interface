import type { OccupancyGridMessage } from "./rvizConfig";

export interface Viewport2D {
  scale: number;
  offsetX: number;
  offsetY: number;
  fitted: boolean;
}

export function fitCanvasViewport(
  canvas: HTMLCanvasElement,
  imgW: number,
  imgH: number,
  pad = 24
): Viewport2D {
  const sx = (canvas.width - pad) / imgW;
  const sy = (canvas.height - pad) / imgH;
  const scale = Math.max(0.1, Math.min(sx, sy));
  return {
    scale,
    offsetX: (canvas.width - imgW * scale) / 2,
    offsetY: (canvas.height - imgH * scale) / 2,
    fitted: true,
  };
}

export function zoomCanvasViewport(
  prev: Viewport2D,
  canvas: HTMLCanvasElement,
  clientX: number,
  clientY: number,
  deltaY: number
): Viewport2D {
  const rect = canvas.getBoundingClientRect();
  const mx = clientX - rect.left;
  const my = clientY - rect.top;
  const factor = deltaY < 0 ? 1.15 : 1 / 1.15;
  const nextScale = Math.max(0.05, Math.min(40, prev.scale * factor));
  const ratio = nextScale / prev.scale;
  return {
    scale: nextScale,
    offsetX: mx - (mx - prev.offsetX) * ratio,
    offsetY: my - (my - prev.offsetY) * ratio,
    fitted: true,
  };
}

export function observeCanvasSize(
  canvas: HTMLCanvasElement,
  onResize: () => void
): () => void {
  const parent = canvas.parentElement;
  if (!parent) return () => {};
  const resize = () => {
    canvas.width = Math.max(1, parent.clientWidth);
    canvas.height = Math.max(1, parent.clientHeight);
    onResize();
  };
  resize();
  const ro = new ResizeObserver(resize);
  ro.observe(parent);
  return () => ro.disconnect();
}

export function renderOccupancyGridToCanvas(
  msg: OccupancyGridMessage,
  existing: HTMLCanvasElement | null
): { canvas: HTMLCanvasElement; resized: boolean } | null {
  const w = msg.info?.width ?? 0;
  const h = msg.info?.height ?? 0;
  if (w <= 0 || h <= 0 || !Array.isArray(msg.data)) return null;

  const canvas = existing ?? document.createElement("canvas");
  const resized = canvas.width !== w || canvas.height !== h;
  if (resized) {
    canvas.width = w;
    canvas.height = h;
  }

  const ctx = canvas.getContext("2d");
  if (!ctx) return null;
  const img = ctx.createImageData(w, h);
  const out = img.data;
  const data = msg.data;

  for (let y = 0; y < h; y++) {
    const srcRow = y * w;
    // Flip Y so ROS +Y points upward in the 2D canvas
    const dstRow = (h - 1 - y) * w;
    for (let x = 0; x < w; x++) {
      const val = data[srcRow + x];
      let r = 75;
      let g = 85;
      let b = 99;
      if (val === 0) {
        r = 244;
        g = 244;
        b = 245;
      } else if (val >= 100) {
        r = 15;
        g = 23;
        b = 42;
      } else if (val > 0) {
        const shade = Math.round(244 - (val / 100) * 229);
        r = shade;
        g = shade;
        b = shade;
      }
      const idx = (dstRow + x) * 4;
      out[idx] = r;
      out[idx + 1] = g;
      out[idx + 2] = b;
      out[idx + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  return { canvas, resized };
}

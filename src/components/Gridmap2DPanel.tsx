"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import { Ros, Topic } from "roslib";
import type { LogEntry } from "@/lib/rvizConfig";

interface OccupancyGridMessage {
  header?: { frame_id?: string };
  info: {
    resolution: number;
    width: number;
    height: number;
    origin?: {
      position?: { x: number; y: number; z: number };
    };
  };
  data: number[];
}

interface Gridmap2DPanelProps {
  rosbridgeUrl: string;
  onLog: (level: LogEntry["level"], message: string) => void;
}

const GRIDMAP_TOPICS = ["/projected_map", "/map"] as const;

export function Gridmap2DPanel({ rosbridgeUrl, onLog }: Gridmap2DPanelProps) {
  const [topicName, setTopicName] = useState<string>("/projected_map");
  const [mapInfo, setMapInfo] = useState<{
    width: number;
    height: number;
    resolution: number;
    frameId: string;
  } | null>(null);

  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const offscreenRef = useRef<HTMLCanvasElement | null>(null);
  const viewRef = useRef({ scale: 1, offsetX: 0, offsetY: 0, fitted: false });
  const dragRef = useRef<{ active: boolean; x: number; y: number }>({
    active: false,
    x: 0,
    y: 0,
  });

  const onLogRef = useRef(onLog);
  useEffect(() => {
    onLogRef.current = onLog;
  }, [onLog]);

  const drawFrame = useCallback(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    ctx.fillStyle = "#1e1e1e";
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    const offscreen = offscreenRef.current;
    if (!offscreen || offscreen.width === 0 || offscreen.height === 0) {
      ctx.fillStyle = "#71717a";
      ctx.font = "12px monospace";
      ctx.textAlign = "center";
      ctx.fillText(
        `Waiting for ${topicName} (nav_msgs/OccupancyGrid)...`,
        canvas.width / 2,
        canvas.height / 2
      );
      return;
    }

    if (!viewRef.current.fitted) {
      const pad = 24;
      const sx = (canvas.width - pad) / offscreen.width;
      const sy = (canvas.height - pad) / offscreen.height;
      const scale = Math.max(0.1, Math.min(sx, sy));
      viewRef.current = {
        scale,
        offsetX: (canvas.width - offscreen.width * scale) / 2,
        offsetY: (canvas.height - offscreen.height * scale) / 2,
        fitted: true,
      };
    }

    const { scale, offsetX, offsetY } = viewRef.current;
    ctx.save();
    ctx.translate(offsetX, offsetY);
    ctx.scale(scale, scale);
    ctx.imageSmoothingEnabled = scale < 2;
    ctx.drawImage(offscreen, 0, 0);
    ctx.restore();
  }, [topicName]);

  const resetView = useCallback(() => {
    viewRef.current.fitted = false;
    drawFrame();
  }, [drawFrame]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !canvas.parentElement) return;

    const resize = () => {
      const parent = canvas.parentElement;
      if (!parent) return;
      canvas.width = Math.max(1, parent.clientWidth);
      canvas.height = Math.max(1, parent.clientHeight);
      drawFrame();
    };
    resize();

    const ro = new ResizeObserver(resize);
    ro.observe(canvas.parentElement);
    return () => ro.disconnect();
  }, [drawFrame]);

  useEffect(() => {
    offscreenRef.current = null;
    viewRef.current.fitted = false;

    const ros = new Ros({ url: rosbridgeUrl });
    let topic: Topic<OccupancyGridMessage> | null = null;

    ros.on("connection", () => {
      topic = new Topic<OccupancyGridMessage>({
        ros,
        name: topicName,
        messageType: "nav_msgs/OccupancyGrid",
        queue_length: 1,
      });

      topic.subscribe((msg) => {
        const w = msg.info?.width ?? 0;
        const h = msg.info?.height ?? 0;
        if (w <= 0 || h <= 0 || !Array.isArray(msg.data)) return;

        let offscreen = offscreenRef.current;
        if (!offscreen) {
          offscreen = document.createElement("canvas");
          offscreenRef.current = offscreen;
        }
        if (offscreen.width !== w || offscreen.height !== h) {
          offscreen.width = w;
          offscreen.height = h;
          viewRef.current.fitted = false;
        }

        const octx = offscreen.getContext("2d");
        if (!octx) return;
        const img = octx.createImageData(w, h);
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

        octx.putImageData(img, 0, 0);
        setMapInfo({
          width: w,
          height: h,
          resolution: msg.info.resolution ?? 0.05,
          frameId: msg.header?.frame_id || "map",
        });
        drawFrame();
      });
    });

    ros.on("error", () => {
      onLogRef.current("warn", `2D Gridmap subscriber error on ${topicName}.`);
    });

    return () => {
      if (topic) {
        try {
          topic.unsubscribe();
        } catch {
          // ignore
        }
      }
      try {
        ros.close();
      } catch {
        // ignore
      }
    };
  }, [rosbridgeUrl, topicName, drawFrame]);

  const handleWheel = (e: React.WheelEvent<HTMLCanvasElement>) => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    const factor = e.deltaY < 0 ? 1.15 : 1 / 1.15;
    const prev = viewRef.current;
    const nextScale = Math.max(0.05, Math.min(40, prev.scale * factor));
    const ratio = nextScale / prev.scale;
    viewRef.current = {
      scale: nextScale,
      offsetX: mx - (mx - prev.offsetX) * ratio,
      offsetY: my - (my - prev.offsetY) * ratio,
      fitted: true,
    };
    drawFrame();
  };

  return (
    <div className="flex h-full flex-col border-l border-zinc-800 bg-zinc-900">
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800 px-3 py-1.5 text-xs">
        <div className="flex items-center gap-2">
          <span className="font-semibold text-zinc-200">2D Gridmap</span>
          <select
            value={topicName}
            onChange={(e) => {
              setMapInfo(null);
              setTopicName(e.target.value);
            }}
            className="rounded border border-zinc-700 bg-zinc-950 px-2 py-0.5 font-mono text-[11px] text-zinc-200 focus:border-sky-500 focus:outline-none"
          >
            {GRIDMAP_TOPICS.map((t) => (
              <option key={t} value={t}>
                {t}
              </option>
            ))}
          </select>
        </div>
        <div className="flex items-center gap-2">
          {mapInfo && (
            <span className="font-mono text-[11px] text-zinc-400">
              {mapInfo.width}×{mapInfo.height} ({mapInfo.resolution.toFixed(3)}m/px)
            </span>
          )}
          <button
            type="button"
            onClick={resetView}
            className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] text-zinc-200 hover:bg-zinc-700"
          >
            Fit
          </button>
        </div>
      </div>

      <div className="relative min-h-0 flex-1 bg-[#1e1e1e]">
        <canvas
          ref={canvasRef}
          onWheel={handleWheel}
          onMouseDown={(e) => {
            dragRef.current = { active: true, x: e.clientX, y: e.clientY };
          }}
          onMouseMove={(e) => {
            if (!dragRef.current.active) return;
            const dx = e.clientX - dragRef.current.x;
            const dy = e.clientY - dragRef.current.y;
            dragRef.current = { active: true, x: e.clientX, y: e.clientY };
            viewRef.current.offsetX += dx;
            viewRef.current.offsetY += dy;
            viewRef.current.fitted = true;
            drawFrame();
          }}
          onMouseUp={() => {
            dragRef.current.active = false;
          }}
          onMouseLeave={() => {
            dragRef.current.active = false;
          }}
          className="h-full w-full cursor-grab active:cursor-grabbing"
        />
      </div>

      <div className="flex items-center gap-4 border-t border-zinc-800 bg-zinc-950 px-3 py-1 text-[10px] text-zinc-400">
        <span className="flex items-center gap-1">
          <span className="inline-block h-2.5 w-2.5 rounded-sm bg-[#f4f4f5]" />
          Free
        </span>
        <span className="flex items-center gap-1">
          <span className="inline-block h-2.5 w-2.5 rounded-sm border border-zinc-600 bg-[#0f172a]" />
          Occupied
        </span>
        <span className="flex items-center gap-1">
          <span className="inline-block h-2.5 w-2.5 rounded-sm bg-[#4b5563]" />
          Unknown
        </span>
        <span className="ml-auto text-zinc-500">Scroll: zoom • Drag: pan</span>
      </div>
    </div>
  );
}

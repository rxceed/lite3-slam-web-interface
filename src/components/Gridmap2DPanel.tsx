"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import { Topic, type Ros } from "roslib";
import {
  fitCanvasViewport,
  observeCanvasSize,
  renderOccupancyGridToCanvas,
  zoomCanvasViewport,
  type Viewport2D,
} from "@/lib/canvas2d";
import type { OccupancyGridMessage } from "@/lib/rvizConfig";

interface Gridmap2DPanelProps {
  ros: Ros | null;
}

const GRIDMAP_TOPICS = ["/projected_map", "/map"] as const;

export function Gridmap2DPanel({ ros }: Gridmap2DPanelProps) {
  const [topicName, setTopicName] = useState<string>("/projected_map");
  const [mapInfo, setMapInfo] = useState<{
    width: number;
    height: number;
    resolution: number;
    frameId: string;
  } | null>(null);

  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const offscreenRef = useRef<HTMLCanvasElement | null>(null);
  const viewRef = useRef<Viewport2D>({ scale: 1, offsetX: 0, offsetY: 0, fitted: false });
  const dragRef = useRef({ active: false, x: 0, y: 0 });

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
      viewRef.current = fitCanvasViewport(canvas, offscreen.width, offscreen.height);
    }

    const { scale, offsetX, offsetY } = viewRef.current;
    ctx.save();
    ctx.translate(offsetX, offsetY);
    ctx.scale(scale, scale);
    ctx.imageSmoothingEnabled = scale < 2;
    ctx.drawImage(offscreen, 0, 0);
    ctx.restore();
  }, [topicName]);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    return observeCanvasSize(canvas, drawFrame);
  }, [drawFrame]);

  useEffect(() => {
    offscreenRef.current = null;
    viewRef.current.fitted = false;
    drawFrame();
    if (!ros) return;

    const topic = new Topic<OccupancyGridMessage>({
      ros,
      name: topicName,
      messageType: "nav_msgs/OccupancyGrid",
      queue_length: 1,
    });

    topic.subscribe((msg) => {
      const rendered = renderOccupancyGridToCanvas(msg, offscreenRef.current);
      if (!rendered) return;
      offscreenRef.current = rendered.canvas;
      if (rendered.resized) viewRef.current.fitted = false;
      setMapInfo({
        width: rendered.canvas.width,
        height: rendered.canvas.height,
        resolution: msg.info.resolution ?? 0.05,
        frameId: msg.header?.frame_id || "map",
      });
      drawFrame();
    });

    return () => {
      try {
        topic.unsubscribe();
      } catch {
        // ignore
      }
    };
  }, [ros, topicName, drawFrame]);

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
            onClick={() => {
              viewRef.current.fitted = false;
              drawFrame();
            }}
            className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] text-zinc-200 hover:bg-zinc-700"
          >
            Fit
          </button>
        </div>
      </div>

      <div className="relative min-h-0 flex-1 bg-[#1e1e1e]">
        <canvas
          ref={canvasRef}
          onWheel={(e) => {
            const canvas = canvasRef.current;
            if (!canvas) return;
            viewRef.current = zoomCanvasViewport(
              viewRef.current,
              canvas,
              e.clientX,
              e.clientY,
              e.deltaY
            );
            drawFrame();
          }}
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

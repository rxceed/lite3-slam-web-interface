"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { PCDLoader } from "three/examples/jsm/loaders/PCDLoader.js";
import {
  fitCanvasViewport,
  observeCanvasSize,
  zoomCanvasViewport,
  type Viewport2D,
} from "@/lib/canvas2d";
import {
  parseMapYaml,
  parsePgm,
  type MapYamlMetadata,
} from "@/lib/pgmParser";
import { hsvToRgb } from "@/lib/pointCloudParser";
import type {
  AppSettings,
  LogEntry,
  RemoteMapFileEntry,
  SessionCredentials,
} from "@/lib/rvizConfig";
import { createZUpViewport } from "@/lib/threeScene";

interface SavedMapsViewProps {
  session: SessionCredentials;
  settings: AppSettings;
  mapSavePath: string;
  onLog: (level: LogEntry["level"], message: string) => void;
}

type PcdColorMode = "z" | "intensity" | "rgb";

function applyPcdColors(
  geometry: THREE.BufferGeometry,
  mode: PcdColorMode
): void {
  const posAttr = geometry.getAttribute("position") as THREE.BufferAttribute | undefined;
  if (!posAttr) return;
  const count = posAttr.count;

  if (mode === "rgb" && geometry.getAttribute("color")) {
    return;
  }

  const intensityAttr = geometry.getAttribute("intensity") as
    | THREE.BufferAttribute
    | undefined;
  const useIntensity = mode === "intensity" && Boolean(intensityAttr);

  let minVal = Infinity;
  let maxVal = -Infinity;
  for (let i = 0; i < count; i++) {
    const val = useIntensity ? intensityAttr!.getX(i) : posAttr.getZ(i);
    if (Number.isFinite(val)) {
      if (val < minVal) minVal = val;
      if (val > maxVal) maxVal = val;
    }
  }
  const span = maxVal > minVal ? maxVal - minVal : 1;
  const colors = new Float32Array(count * 3);

  for (let i = 0; i < count; i++) {
    const val = useIntensity ? intensityAttr!.getX(i) : posAttr.getZ(i);
    const norm = Number.isFinite(val)
      ? Math.max(0, Math.min(1, (val - minVal) / span))
      : 0;
    const [r, g, b] = hsvToRgb((1 - norm) * 0.83, 1, 1);
    colors[i * 3] = r;
    colors[i * 3 + 1] = g;
    colors[i * 3 + 2] = b;
  }

  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
}

export function SavedMapsView({
  session,
  settings,
  mapSavePath,
  onLog,
}: SavedMapsViewProps) {
  const [files, setFiles] = useState<RemoteMapFileEntry[]>([]);
  const [dirMissing, setDirMissing] = useState(false);
  const [listLoading, setListLoading] = useState(false);
  const [listError, setListError] = useState<string | null>(null);

  const [selectedPgm, setSelectedPgm] = useState("");
  const [pgmLoading, setPgmLoading] = useState(false);
  const [pgmError, setPgmError] = useState<string | null>(null);
  const [pgmMeta, setPgmMeta] = useState<{
    width: number;
    height: number;
    yaml: MapYamlMetadata | null;
  } | null>(null);

  const [selectedPcd, setSelectedPcd] = useState("");
  const [pcdLoading, setPcdLoading] = useState(false);
  const [pcdError, setPcdError] = useState<string | null>(null);
  const [pcdStats, setPcdStats] = useState<{ points: number; hasRgb: boolean; hasIntensity: boolean } | null>(null);
  const [pcdColorMode, setPcdColorMode] = useState<PcdColorMode>("z");
  const [pcdPointSize, setPcdPointSize] = useState(3);

  const pgmCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const pgmOffscreenRef = useRef<HTMLCanvasElement | null>(null);
  const pgmViewRef = useRef<Viewport2D>({ scale: 1, offsetX: 0, offsetY: 0, fitted: false });
  const pgmDragRef = useRef({ active: false, x: 0, y: 0 });

  const pcdContainerRef = useRef<HTMLDivElement | null>(null);
  const pcdSceneApiRef = useRef<{
    setCloud: (points: THREE.Points, colorMode: PcdColorMode, pointSize: number) => void;
    updateStyle: (colorMode: PcdColorMode, pointSize: number) => void;
    resetCamera: () => void;
  } | null>(null);

  const onLogRef = useRef(onLog);
  useEffect(() => {
    onLogRef.current = onLog;
  }, [onLog]);

  const drawPgm = useCallback(() => {
    const canvas = pgmCanvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    ctx.fillStyle = "#1e1e1e";
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    const offscreen = pgmOffscreenRef.current;
    if (!offscreen || offscreen.width === 0 || offscreen.height === 0) {
      ctx.fillStyle = "#71717a";
      ctx.font = "12px monospace";
      ctx.textAlign = "center";
      ctx.fillText(
        "Select a .pgm file to preview",
        canvas.width / 2,
        canvas.height / 2
      );
      return;
    }

    if (!pgmViewRef.current.fitted) {
      pgmViewRef.current = fitCanvasViewport(canvas, offscreen.width, offscreen.height);
    }

    const { scale, offsetX, offsetY } = pgmViewRef.current;
    ctx.save();
    ctx.translate(offsetX, offsetY);
    ctx.scale(scale, scale);
    ctx.imageSmoothingEnabled = scale < 2;
    ctx.drawImage(offscreen, 0, 0);
    ctx.restore();
  }, []);

  useEffect(() => {
    const canvas = pgmCanvasRef.current;
    if (!canvas) return;
    return observeCanvasSize(canvas, drawPgm);
  }, [drawPgm]);

  // Setup Three.js PCD viewport
  useEffect(() => {
    const container = pcdContainerRef.current;
    if (!container) return;

    const viewport = createZUpViewport(container, { far: 5000 });
    const { scene, camera, renderer, controls } = viewport;
    scene.add(new THREE.AxesHelper(1));

    let currentCloud: THREE.Points | null = null;
    let rawRgbBackup: THREE.BufferAttribute | null = null;

    const fitCameraToCloud = () => {
      if (!currentCloud) {
        camera.position.set(25, 25, 25);
        controls.target.set(0, 0, 0);
        controls.update();
        return;
      }
      currentCloud.geometry.computeBoundingBox();
      const box = currentCloud.geometry.boundingBox;
      if (!box) return;
      const center = new THREE.Vector3();
      const size = new THREE.Vector3();
      box.getCenter(center);
      box.getSize(size);
      const radius = Math.max(5, size.length() * 0.65);
      camera.position.set(
        center.x + radius * 0.85,
        center.y + radius * 0.85,
        center.z + radius * 0.75
      );
      controls.target.copy(center);
      controls.update();
    };
    fitCameraToCloud();

    const updateStyle = (mode: PcdColorMode, pointSize: number) => {
      if (!currentCloud) return;
      if (mode === "rgb" && rawRgbBackup) {
        currentCloud.geometry.setAttribute("color", rawRgbBackup.clone());
      } else {
        applyPcdColors(currentCloud.geometry, mode);
      }
      const mat = currentCloud.material as THREE.PointsMaterial;
      mat.size = pointSize;
      mat.sizeAttenuation = false;
      mat.vertexColors = true;
      mat.needsUpdate = true;
    };

    const setCloud = (
      points: THREE.Points,
      mode: PcdColorMode,
      pointSize: number
    ) => {
      if (currentCloud) {
        scene.remove(currentCloud);
        currentCloud.geometry.dispose();
        (currentCloud.material as THREE.Material).dispose();
      }
      currentCloud = points;
      const existingColor = points.geometry.getAttribute("color") as
        | THREE.BufferAttribute
        | undefined;
      rawRgbBackup = existingColor ? existingColor.clone() : null;
      points.frustumCulled = false;
      scene.add(points);
      updateStyle(mode, pointSize);
      fitCameraToCloud();
    };

    pcdSceneApiRef.current = {
      setCloud,
      updateStyle,
      resetCamera: fitCameraToCloud,
    };

    let animId = 0;
    const loop = () => {
      animId = requestAnimationFrame(loop);
      controls.update();
      renderer.render(scene, camera);
    };
    animId = requestAnimationFrame(loop);

    return () => {
      cancelAnimationFrame(animId);
      pcdSceneApiRef.current = null;
      viewport.dispose();
    };
  }, []);

  useEffect(() => {
    pcdSceneApiRef.current?.updateStyle(pcdColorMode, pcdPointSize);
  }, [pcdColorMode, pcdPointSize]);

  const fetchRemoteFile = useCallback(
    async (fileName: string): Promise<ArrayBuffer> => {
      const res = await fetch("/api/ssh/map-files", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          host: settings.sshHost,
          port: settings.sshPort,
          username: session.username,
          password: session.password,
          mapSavePath,
          mode: "read",
          fileName,
        }),
      });
      if (!res.ok) {
        const err = (await res.json().catch(() => null)) as {
          error?: string;
        } | null;
        throw new Error(err?.error || `Failed to read ${fileName}`);
      }
      return await res.arrayBuffer();
    },
    [settings.sshHost, settings.sshPort, session.username, session.password, mapSavePath]
  );

  const loadPgmFile = useCallback(
    async (fileName: string, currentFiles: RemoteMapFileEntry[]) => {
      if (!fileName) return;
      setPgmLoading(true);
      setPgmError(null);
      try {
        const buf = await fetchRemoteFile(fileName);
        const parsed = parsePgm(buf);

        const yamlName = fileName.replace(/\.pgm$/i, ".yaml");
        let yamlMeta: MapYamlMetadata | null = null;
        if (currentFiles.some((f) => f.name === yamlName)) {
          try {
            const yamlBuf = await fetchRemoteFile(yamlName);
            yamlMeta = parseMapYaml(new TextDecoder().decode(yamlBuf));
          } catch {
            yamlMeta = null;
          }
        }

        const offscreen = document.createElement("canvas");
        offscreen.width = parsed.width;
        offscreen.height = parsed.height;
        const octx = offscreen.getContext("2d");
        if (octx) {
          const img = octx.createImageData(parsed.width, parsed.height);
          img.data.set(parsed.rgba);
          octx.putImageData(img, 0, 0);
        }
        pgmOffscreenRef.current = offscreen;
        pgmViewRef.current.fitted = false;
        setPgmMeta({
          width: parsed.width,
          height: parsed.height,
          yaml: yamlMeta,
        });
        drawPgm();
        onLogRef.current("info", `Loaded saved gridmap ${fileName} (${parsed.width}×${parsed.height}).`);
      } catch (err: unknown) {
        const msg = err instanceof Error ? err.message : String(err);
        setPgmError(msg);
        onLogRef.current("error", `Failed to load ${fileName}: ${msg}`);
      } finally {
        setPgmLoading(false);
      }
    },
    [fetchRemoteFile, drawPgm]
  );

  const loadPcdFile = useCallback(
    async (fileName: string) => {
      if (!fileName) return;
      setPcdLoading(true);
      setPcdError(null);
      try {
        const buf = await fetchRemoteFile(fileName);
        const loader = new PCDLoader();
        const points = loader.parse(buf);
        const posAttr = points.geometry.getAttribute("position");
        const hasRgb = Boolean(points.geometry.getAttribute("color"));
        const hasIntensity = Boolean(points.geometry.getAttribute("intensity"));
        const nextMode: PcdColorMode =
          pcdColorMode === "rgb" && !hasRgb
            ? "z"
            : pcdColorMode === "intensity" && !hasIntensity
            ? "z"
            : pcdColorMode;

        setPcdColorMode(nextMode);
        setPcdStats({
          points: posAttr ? posAttr.count : 0,
          hasRgb,
          hasIntensity,
        });
        pcdSceneApiRef.current?.setCloud(points, nextMode, pcdPointSize);
        onLogRef.current(
          "info",
          `Loaded saved point cloud ${fileName} (${(posAttr?.count ?? 0).toLocaleString()} pts).`
        );
      } catch (err: unknown) {
        const msg = err instanceof Error ? err.message : String(err);
        setPcdError(msg);
        onLogRef.current("error", `Failed to load ${fileName}: ${msg}`);
      } finally {
        setPcdLoading(false);
      }
    },
    [fetchRemoteFile, pcdColorMode, pcdPointSize]
  );

  const refreshDirectory = useCallback(async () => {
    setListLoading(true);
    setListError(null);
    try {
      const res = await fetch("/api/ssh/map-files", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          host: settings.sshHost,
          port: settings.sshPort,
          username: session.username,
          password: session.password,
          mapSavePath,
          mode: "list",
        }),
      });
      const data = (await res.json()) as {
        ok: boolean;
        notFound?: boolean;
        files?: RemoteMapFileEntry[];
        error?: string;
      };
      if (!res.ok || !data.ok) {
        setListError(data.error || "Failed to list map directory.");
        return;
      }

      const listed = data.files ?? [];
      setFiles(listed);
      setDirMissing(Boolean(data.notFound));

      const pgms = listed.filter((f) => /\.pgm$/i.test(f.name));
      const pcds = listed.filter((f) => /\.pcd$/i.test(f.name));
      const defaultPgm =
        pgms.find((f) => f.name === "lite3.pgm")?.name ?? pgms[0]?.name ?? "";
      const defaultPcd =
        pcds.find((f) => f.name === "lite3.pcd")?.name ?? pcds[0]?.name ?? "";

      setSelectedPgm(defaultPgm);
      setSelectedPcd(defaultPcd);

      if (defaultPgm) {
        void loadPgmFile(defaultPgm, listed);
      } else {
        pgmOffscreenRef.current = null;
        setPgmMeta(null);
        drawPgm();
      }
      if (defaultPcd) {
        void loadPcdFile(defaultPcd);
      } else {
        setPcdStats(null);
      }
    } catch (err: unknown) {
      setListError(err instanceof Error ? err.message : String(err));
    } finally {
      setListLoading(false);
    }
  }, [
    settings.sshHost,
    settings.sshPort,
    session.username,
    session.password,
    mapSavePath,
    loadPgmFile,
    loadPcdFile,
    drawPgm,
  ]);

  useEffect(() => {
    const timer = setTimeout(() => {
      void refreshDirectory();
    }, 0);
    return () => clearTimeout(timer);
  }, [refreshDirectory]);

  const handleDownload = async (fileName: string) => {
    if (!fileName) return;
    try {
      const buf = await fetchRemoteFile(fileName);
      const blob = new Blob([buf], { type: "application/octet-stream" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = fileName;
      a.click();
      URL.revokeObjectURL(url);
    } catch (err: unknown) {
      onLogRef.current(
        "error",
        `Download failed for ${fileName}: ${err instanceof Error ? err.message : String(err)}`
      );
    }
  };

  const pgmFiles = files.filter((f) => /\.pgm$/i.test(f.name));
  const pcdFiles = files.filter((f) => /\.pcd$/i.test(f.name));

  return (
    <div className="flex h-full flex-col bg-zinc-950 text-zinc-100">
      {/* Saved Maps Toolbar */}
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800 bg-zinc-900/70 px-3 py-2 text-xs">
        <div className="flex items-center gap-2">
          <span className="font-semibold text-zinc-200">Saved Maps Directory:</span>
          <code className="rounded bg-zinc-950 px-2 py-0.5 font-mono text-sky-300">
            {mapSavePath}
          </code>
          {dirMissing && (
            <span className="rounded border border-amber-500/40 bg-amber-500/15 px-2 py-0.5 text-[11px] text-amber-300">
              Directory not created yet
            </span>
          )}
          {listError && (
            <span className="rounded border border-rose-500/40 bg-rose-500/15 px-2 py-0.5 text-[11px] text-rose-300">
              {listError}
            </span>
          )}
        </div>
        <button
          type="button"
          onClick={() => void refreshDirectory()}
          disabled={listLoading}
          className="rounded border border-zinc-700 bg-zinc-800 px-3 py-1 text-xs font-medium text-zinc-200 hover:bg-zinc-700 disabled:opacity-50"
        >
          {listLoading ? "Refreshing..." : "Refresh Directory"}
        </button>
      </div>

      {/* Split .pgm + .pcd View */}
      <div className="grid min-h-0 flex-1 grid-cols-1 lg:grid-cols-2">
        {/* Left: .pgm 2D Gridmap */}
        <div className="flex min-h-0 flex-col border-b border-zinc-800 lg:border-r lg:border-b-0">
          <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800 bg-zinc-900 px-3 py-1.5 text-xs">
            <div className="flex items-center gap-2">
              <span className="font-semibold text-zinc-200">2D Gridmap (.pgm)</span>
              <select
                value={selectedPgm}
                onChange={(e) => {
                  const next = e.target.value;
                  setSelectedPgm(next);
                  void loadPgmFile(next, files);
                }}
                disabled={pgmFiles.length === 0 || pgmLoading}
                className="rounded border border-zinc-700 bg-zinc-950 px-2 py-0.5 font-mono text-[11px] text-zinc-200 focus:border-sky-500 focus:outline-none disabled:opacity-50"
              >
                {pgmFiles.length === 0 ? (
                  <option value="">No .pgm files</option>
                ) : (
                  pgmFiles.map((f) => (
                    <option key={f.name} value={f.name}>
                      {f.name} ({Math.round(f.size / 1024)} KB)
                    </option>
                  ))
                )}
              </select>
            </div>
            <div className="flex items-center gap-1.5">
              <button
                type="button"
                onClick={() => {
                  pgmViewRef.current.fitted = false;
                  drawPgm();
                }}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] hover:bg-zinc-700"
              >
                Fit
              </button>
              <button
                type="button"
                disabled={!selectedPgm}
                onClick={() => void handleDownload(selectedPgm)}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] hover:bg-zinc-700 disabled:opacity-40"
              >
                Download
              </button>
            </div>
          </div>

          <div className="relative min-h-0 flex-1 bg-[#1e1e1e]">
            <canvas
              ref={pgmCanvasRef}
              onWheel={(e) => {
                const canvas = pgmCanvasRef.current;
                if (!canvas) return;
                pgmViewRef.current = zoomCanvasViewport(
                  pgmViewRef.current,
                  canvas,
                  e.clientX,
                  e.clientY,
                  e.deltaY
                );
                drawPgm();
              }}
              onMouseDown={(e) => {
                pgmDragRef.current = { active: true, x: e.clientX, y: e.clientY };
              }}
              onMouseMove={(e) => {
                if (!pgmDragRef.current.active) return;
                const dx = e.clientX - pgmDragRef.current.x;
                const dy = e.clientY - pgmDragRef.current.y;
                pgmDragRef.current = { active: true, x: e.clientX, y: e.clientY };
                pgmViewRef.current.offsetX += dx;
                pgmViewRef.current.offsetY += dy;
                pgmViewRef.current.fitted = true;
                drawPgm();
              }}
              onMouseUp={() => {
                pgmDragRef.current.active = false;
              }}
              onMouseLeave={() => {
                pgmDragRef.current.active = false;
              }}
              className="h-full w-full cursor-grab active:cursor-grabbing"
            />
            {pgmLoading && (
              <div className="absolute inset-0 flex items-center justify-center bg-black/50 font-mono text-xs text-zinc-200">
                Loading {selectedPgm}...
              </div>
            )}
            {pgmError && (
              <div className="absolute bottom-2 left-2 right-2 rounded border border-rose-700 bg-rose-950/90 px-3 py-1.5 font-mono text-xs text-rose-200">
                {pgmError}
              </div>
            )}
          </div>

          <div className="flex flex-wrap items-center gap-3 border-t border-zinc-800 bg-zinc-950 px-3 py-1 font-mono text-[11px] text-zinc-400">
            <span>
              {pgmMeta
                ? `${pgmMeta.width}×${pgmMeta.height} px`
                : "No PGM loaded"}
            </span>
            {pgmMeta?.yaml?.resolution !== undefined && (
              <span>Res: {pgmMeta.yaml.resolution} m/px</span>
            )}
            {pgmMeta?.yaml?.origin && (
              <span>
                Origin: [{pgmMeta.yaml.origin.map((n) => n.toFixed(2)).join(", ")}]
              </span>
            )}
          </div>
        </div>

        {/* Right: .pcd 3D Point Cloud */}
        <div className="flex min-h-0 flex-col">
          <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800 bg-zinc-900 px-3 py-1.5 text-xs">
            <div className="flex items-center gap-2">
              <span className="font-semibold text-zinc-200">Point Cloud (.pcd)</span>
              <select
                value={selectedPcd}
                onChange={(e) => {
                  const next = e.target.value;
                  setSelectedPcd(next);
                  void loadPcdFile(next);
                }}
                disabled={pcdFiles.length === 0 || pcdLoading}
                className="rounded border border-zinc-700 bg-zinc-950 px-2 py-0.5 font-mono text-[11px] text-zinc-200 focus:border-sky-500 focus:outline-none disabled:opacity-50"
              >
                {pcdFiles.length === 0 ? (
                  <option value="">No .pcd files</option>
                ) : (
                  pcdFiles.map((f) => (
                    <option key={f.name} value={f.name}>
                      {f.name} ({(f.size / (1024 * 1024)).toFixed(2)} MB)
                    </option>
                  ))
                )}
              </select>
            </div>
            <div className="flex flex-wrap items-center gap-2">
              <select
                value={pcdColorMode}
                onChange={(e) => setPcdColorMode(e.target.value as PcdColorMode)}
                className="rounded border border-zinc-700 bg-zinc-950 px-1.5 py-0.5 text-[11px] text-zinc-200"
              >
                <option value="z">Color: Z Height</option>
                {pcdStats?.hasIntensity && (
                  <option value="intensity">Color: Intensity</option>
                )}
                {pcdStats?.hasRgb && <option value="rgb">Color: RGB</option>}
              </select>
              <label className="flex items-center gap-1 text-[11px] text-zinc-400">
                <span>Size</span>
                <input
                  type="range"
                  min={1}
                  max={8}
                  value={pcdPointSize}
                  onChange={(e) => setPcdPointSize(Number(e.target.value))}
                  className="w-16 accent-sky-500"
                />
              </label>
              <button
                type="button"
                onClick={() => pcdSceneApiRef.current?.resetCamera()}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] hover:bg-zinc-700"
              >
                Fit
              </button>
              <button
                type="button"
                disabled={!selectedPcd}
                onClick={() => void handleDownload(selectedPcd)}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] hover:bg-zinc-700 disabled:opacity-40"
              >
                Download
              </button>
            </div>
          </div>

          <div className="relative min-h-0 flex-1 bg-[#303030]">
            <div ref={pcdContainerRef} className="h-full w-full" />
            {pcdLoading && (
              <div className="absolute inset-0 flex items-center justify-center bg-black/50 font-mono text-xs text-zinc-200">
                Loading {selectedPcd}...
              </div>
            )}
            {pcdError && (
              <div className="absolute bottom-2 left-2 right-2 rounded border border-rose-700 bg-rose-950/90 px-3 py-1.5 font-mono text-xs text-rose-200">
                {pcdError}
              </div>
            )}
          </div>

          <div className="flex items-center justify-between border-t border-zinc-800 bg-zinc-950 px-3 py-1 font-mono text-[11px] text-zinc-400">
            <span>
              {pcdStats
                ? `${pcdStats.points.toLocaleString()} points`
                : "No PCD loaded"}
            </span>
            <span className="text-zinc-500">Orbit: drag • Pan: right-drag • Zoom: scroll</span>
          </div>
        </div>
      </div>
    </div>
  );
}

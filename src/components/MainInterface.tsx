"use client";

import { useCallback, useEffect, useState } from "react";
import { Ros, Topic } from "roslib";
import { Gridmap2DPanel } from "@/components/Gridmap2DPanel";
import { LocalizationNavView } from "@/components/LocalizationNavView";
import { SavedMapsView } from "@/components/SavedMapsView";
import {
  SlamViewer,
  type LoadedPotreeCloud,
  type PotreeLoadRequest,
} from "@/components/SlamViewer";
import {
  DEFAULT_MAP_SAVE_PATH,
  FIXED_FRAME,
  MARKER_NAMESPACES,
  MARKER_TOPIC,
  POINTCLOUD_TOPICS,
  TF_FRAMES,
  createDefaultDisplayState,
  formatHostPort,
  type AppSettings,
  type DisplayState,
  type LogEntry,
  type SessionCredentials,
  type SlamActionId,
} from "@/lib/rvizConfig";

interface MainInterfaceProps {
  session: SessionCredentials;
  settings: AppSettings;
  onOpenSettings: () => void;
  onLogout: () => void;
}

const SLAM_ACTIONS: ReadonlyArray<{
  id: SlamActionId;
  label: string;
  className: string;
}> = [
  {
    id: "start-slam",
    label: "Start SLAM",
    className: "bg-emerald-600 hover:bg-emerald-500 text-white",
  },
  {
    id: "create-gridmap",
    label: "Create Gridmap",
    className: "bg-sky-600 hover:bg-sky-500 text-white",
  },
  {
    id: "save-map",
    label: "Save Map",
    className: "bg-amber-600 hover:bg-amber-500 text-white",
  },
  {
    id: "stop-slam",
    label: "Stop SLAM",
    className: "bg-rose-600 hover:bg-rose-500 text-white",
  },
];

export function MainInterface({
  session,
  settings,
  onOpenSettings,
  onLogout,
}: MainInterfaceProps) {
  const [activeView, setActiveView] = useState<
    "live" | "saved" | "localization"
  >("live");
  const [sidebarOpen, setSidebarOpen] = useState(true);
  const [consoleOpen, setConsoleOpen] = useState(true);
  const [ros, setRos] = useState<Ros | null>(null);
  const [rosStatus, setRosStatus] = useState<
    "connecting" | "connected" | "disconnected" | "error"
  >("connecting");
  const [lidarStatus, setLidarStatus] = useState<
    "unknown" | "alive" | "offline"
  >("unknown");
  const [displayState, setDisplayState] = useState<DisplayState>(
    createDefaultDisplayState
  );
  const [pointCounts, setPointCounts] = useState<Record<string, number>>({});
  const [resetCameraSeq, setResetCameraSeq] = useState(0);
  const [potreeUrlInput, setPotreeUrlInput] = useState("");
  const [potreeLoadRequest, setPotreeLoadRequest] =
    useState<PotreeLoadRequest | null>(null);
  const [loadedPotreeClouds, setLoadedPotreeClouds] = useState<
    LoadedPotreeCloud[]
  >([]);
  const [potreeVisibility, setPotreeVisibility] = useState<
    Record<string, boolean>
  >({});
  const [mapSavePath, setMapSavePath] = useState(DEFAULT_MAP_SAVE_PATH);
  const [runningActions, setRunningActions] = useState<Record<string, boolean>>({});
  const [logs, setLogs] = useState<LogEntry[]>(() => [
    {
      id: "init-1",
      timestamp: new Date().toLocaleTimeString(),
      level: "info",
      message: `Authenticated SSH session for ${session.username}@${formatHostPort(settings.sshHost, settings.sshPort)} (Ubuntu 20 target).`,
    },
  ]);

  const appendLog = useCallback((level: LogEntry["level"], message: string) => {
    setLogs((prev) => [
      ...prev.slice(-199),
      {
        id: `${Date.now()}-${Math.random().toString(36).slice(2, 7)}`,
        timestamp: new Date().toLocaleTimeString(),
        level,
        message,
      },
    ]);
  }, []);

  useEffect(() => {
    let disposed = false;
    const client = new Ros({ url: settings.rosbridgeUrl });
    let lidarTopic: Topic<{ data: boolean }> | null = null;
    let staleTimer: ReturnType<typeof setTimeout> | null = null;
    let lastStatus: "unknown" | "alive" | "offline" = "unknown";

    const updateLidarStatus = (
      next: "unknown" | "alive" | "offline",
      reason?: string
    ) => {
      if (disposed || next === lastStatus) return;
      lastStatus = next;
      setLidarStatus(next);
      if (next === "alive") {
        appendLog("info", "LiDAR sensor status (/sensor_status/lidar_isalive): ALIVE.");
      } else if (next === "offline") {
        appendLog(
          "warn",
          `LiDAR sensor status (/sensor_status/lidar_isalive): OFFLINE${reason ? ` (${reason})` : ""}.`
        );
      }
    };

    const resetStaleTimer = () => {
      if (staleTimer) clearTimeout(staleTimer);
      staleTimer = setTimeout(() => {
        updateLidarStatus("offline", "no message for 5s");
      }, 5000);
    };

    client.on("connection", () => {
      if (disposed) return;
      setRos(client);
      setRosStatus("connected");
      appendLog("info", `Connected to rosbridge (${settings.rosbridgeUrl}).`);

      lidarTopic = new Topic<{ data: boolean }>({
        ros: client,
        name: "/sensor_status/lidar_isalive",
        messageType: "std_msgs/Bool",
        queue_length: 1,
      });

      lidarTopic.subscribe((msg) => {
        const alive = Boolean(msg?.data);
        if (alive) {
          updateLidarStatus("alive");
          resetStaleTimer();
        } else {
          if (staleTimer) clearTimeout(staleTimer);
          updateLidarStatus("offline", "reported false");
        }
      });
    });

    client.on("close", () => {
      if (staleTimer) clearTimeout(staleTimer);
      if (disposed) return;
      setRos(null);
      setRosStatus("disconnected");
      appendLog("warn", "Disconnected from rosbridge.");
      updateLidarStatus("unknown");
    });

    client.on("error", () => {
      if (staleTimer) clearTimeout(staleTimer);
      if (disposed) return;
      setRosStatus("error");
      appendLog("error", `Rosbridge connection error (${settings.rosbridgeUrl}).`);
      updateLidarStatus("unknown");
    });

    return () => {
      disposed = true;
      if (staleTimer) clearTimeout(staleTimer);
      if (lidarTopic) {
        try {
          lidarTopic.unsubscribe();
        } catch {
          // ignore
        }
      }
      try {
        client.close();
      } catch {
        // ignore
      }
    };
  }, [settings.rosbridgeUrl, appendLog]);

  const runSshAction = async (
    actionId: SlamActionId,
    label: string,
    extraParams?: { navLogDir?: string; navScriptPath?: string }
  ) => {
    setConsoleOpen(true);
    setRunningActions((prev) => ({ ...prev, [actionId]: true }));
    appendLog("action", `[${label}] Running over SSH (${formatHostPort(settings.sshHost, settings.sshPort)})...`);

    try {
      const res = await fetch("/api/ssh/exec", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          host: settings.sshHost,
          port: settings.sshPort,
          username: session.username,
          password: session.password,
          action: actionId,
          mapSavePath,
          ...extraParams,
        }),
      });

      if (!res.ok) {
        const errPayload = (await res.json().catch(() => null)) as {
          error?: string;
        } | null;
        appendLog(
          "error",
          `[${label}] Failed: ${errPayload?.error || `HTTP ${res.status}`}`
        );
        return;
      }

      if (!res.body) {
        appendLog("info", `[${label}] Completed with no output.`);
        return;
      }

      const reader = res.body.getReader();
      const decoder = new TextDecoder();
      let buffer = "";

      while (true) {
        const { done, value } = await reader.read();
        if (done) break;
        buffer += decoder.decode(value, { stream: true });
        const lines = buffer.split(/\r?\n/);
        buffer = lines.pop() ?? "";
        for (const line of lines) {
          if (line.trim()) {
            appendLog("info", `[${label}] ${line}`);
          }
        }
      }

      const tail = (buffer + decoder.decode()).trim();
      if (tail) {
        appendLog("info", `[${label}] ${tail}`);
      }
      appendLog("action", `[${label}] Stream closed.`);
    } catch (err: unknown) {
      const msg = err instanceof Error ? err.message : String(err);
      appendLog("error", `[${label}] Execution error: ${msg}`);
    } finally {
      setRunningActions((prev) => ({ ...prev, [actionId]: false }));
    }
  };

  const handlePotreeLoaded = useCallback((cloud: LoadedPotreeCloud) => {
    setLoadedPotreeClouds((prev) => [...prev, cloud]);
    setPotreeVisibility((prev) => ({ ...prev, [cloud.id]: cloud.visible }));
  }, []);

  const handleLoadPotreeSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    if (!potreeUrlInput.trim()) return;
    setPotreeLoadRequest((prev) => ({
      url: potreeUrlInput.trim(),
      seq: (prev?.seq ?? 0) + 1,
    }));
  };

  const rosBadgeColor =
    rosStatus === "connected"
      ? "bg-emerald-500/20 text-emerald-300 border-emerald-500/40"
      : rosStatus === "connecting"
      ? "bg-amber-500/20 text-amber-300 border-amber-500/40"
      : "bg-rose-500/20 text-rose-300 border-rose-500/40";

  const lidarBadgeColor =
    lidarStatus === "alive"
      ? "bg-emerald-500/20 text-emerald-300 border-emerald-500/40"
      : lidarStatus === "offline"
      ? "bg-rose-500/20 text-rose-300 border-rose-500/40"
      : "bg-zinc-800 text-zinc-300 border-zinc-700";

  const lidarLabel =
    lidarStatus === "alive"
      ? "LiDAR: Alive"
      : lidarStatus === "offline"
      ? "LiDAR: Offline"
      : "LiDAR: Waiting";

  return (
    <div className="flex h-screen flex-col overflow-hidden bg-zinc-950 text-zinc-100">
      {/* Top Control Bar */}
      <header className="flex flex-wrap items-center justify-between gap-3 border-b border-zinc-800 bg-zinc-900 px-3 py-2">
        <div className="flex items-center gap-2.5">
          {activeView === "live" && (
            <button
              type="button"
              onClick={() => setSidebarOpen((v) => !v)}
              className="rounded border border-zinc-700 bg-zinc-800 px-2.5 py-1 text-xs font-medium text-zinc-200 hover:bg-zinc-700"
            >
              {sidebarOpen ? "Hide Displays" : "Displays"}
            </button>
          )}
          <div className="flex rounded-md border border-zinc-700 bg-zinc-950 p-0.5 text-xs">
            <button
              type="button"
              onClick={() => setActiveView("live")}
              className={`rounded px-2.5 py-1 font-medium transition ${
                activeView === "live"
                  ? "bg-sky-600 text-white"
                  : "text-zinc-400 hover:text-zinc-200"
              }`}
            >
              Live SLAM
            </button>
            <button
              type="button"
              onClick={() => setActiveView("saved")}
              className={`rounded px-2.5 py-1 font-medium transition ${
                activeView === "saved"
                  ? "bg-sky-600 text-white"
                  : "text-zinc-400 hover:text-zinc-200"
              }`}
            >
              Saved Maps (.pgm / .pcd)
            </button>
            <button
              type="button"
              onClick={() => setActiveView("localization")}
              className={`rounded px-2.5 py-1 font-medium transition ${
                activeView === "localization"
                  ? "bg-sky-600 text-white"
                  : "text-zinc-400 hover:text-zinc-200"
              }`}
            >
              Localization & Nav
            </button>
          </div>
          <div>
            <div className="flex items-center gap-2">
              <span className="text-sm font-bold tracking-tight">
                HDL Graph SLAM
              </span>
              <span className="rounded bg-zinc-800 px-1.5 py-0.5 font-mono text-[11px] text-zinc-300">
                Frame: {FIXED_FRAME}
              </span>
            </div>
          </div>
          <span
            className={`rounded-full border px-2.5 py-0.5 text-[11px] font-medium ${rosBadgeColor}`}
          >
            ROS: {rosStatus}
          </span>
          <span
            title="LiDAR health monitor (/sensor_status/lidar_isalive, std_msgs/Bool)"
            className={`flex items-center gap-1.5 rounded-full border px-2.5 py-0.5 text-[11px] font-medium ${lidarBadgeColor}`}
          >
            <span
              className={`inline-block h-2 w-2 rounded-full ${
                lidarStatus === "alive"
                  ? "animate-pulse bg-emerald-400"
                  : lidarStatus === "offline"
                  ? "bg-rose-400"
                  : "bg-zinc-500"
              }`}
            />
            {lidarLabel}
          </span>
          <span className="hidden rounded-full border border-sky-500/30 bg-sky-500/15 px-2.5 py-0.5 font-mono text-[11px] text-sky-300 xl:inline-block">
            SSH: {session.username}@{formatHostPort(settings.sshHost, settings.sshPort)}
          </span>
        </div>

        {/* Shared Map Save Path + 4 SLAM Action Buttons */}
        <div className="flex flex-wrap items-center gap-2">
          <label className="flex items-center gap-1.5 rounded border border-zinc-700 bg-zinc-950 px-2 py-1 text-[11px] text-zinc-400">
            <span>Map Path:</span>
            <input
              type="text"
              value={mapSavePath}
              onChange={(e) => setMapSavePath(e.target.value)}
              placeholder={DEFAULT_MAP_SAVE_PATH}
              title="Shared map save directory for Start SLAM and Save Map"
              className="w-48 bg-transparent font-mono text-xs text-zinc-100 focus:outline-none"
            />
          </label>
          {SLAM_ACTIONS.map((action) => {
            const busy = Boolean(runningActions[action.id]);
            return (
              <button
                key={action.id}
                type="button"
                disabled={busy && action.id !== "stop-slam"}
                onClick={() => runSshAction(action.id, action.label)}
                className={`rounded-md px-3 py-1.5 text-xs font-semibold shadow-sm transition disabled:cursor-not-allowed disabled:opacity-60 ${action.className}`}
              >
                {busy ? `${action.label}...` : action.label}
              </button>
            );
          })}
        </div>

        <div className="flex items-center gap-2">
          {activeView === "live" && (
            <>
              <button
                type="button"
                onClick={() =>
                  setDisplayState((s) => ({ ...s, gridmap2d: !s.gridmap2d }))
                }
                className={`rounded border px-2.5 py-1.5 text-xs ${
                  displayState.gridmap2d
                    ? "border-sky-500/50 bg-sky-500/15 text-sky-300"
                    : "border-zinc-700 bg-zinc-800 text-zinc-300 hover:bg-zinc-700"
                }`}
              >
                2D Panel
              </button>
              <button
                type="button"
                onClick={() => setResetCameraSeq((s) => s + 1)}
                className="rounded border border-zinc-700 bg-zinc-800 px-2.5 py-1.5 text-xs text-zinc-200 hover:bg-zinc-700"
              >
                Reset View
              </button>
            </>
          )}
          <button
            type="button"
            onClick={onOpenSettings}
            className="rounded border border-zinc-700 bg-zinc-800 px-2.5 py-1.5 text-xs text-zinc-200 hover:bg-zinc-700"
          >
            Settings
          </button>
          <button
            type="button"
            onClick={onLogout}
            className="rounded border border-zinc-700 px-2.5 py-1.5 text-xs text-zinc-300 hover:bg-zinc-800"
          >
            Logout
          </button>
        </div>
      </header>

      {/* Main Content Area */}
      <div className="flex min-h-0 flex-1">
        {/* RViz-Style Displays Sidebar */}
        {activeView === "live" && sidebarOpen && (
          <aside className="w-72 shrink-0 overflow-y-auto border-r border-zinc-800 bg-zinc-900 p-3 text-xs">
            <h2 className="mb-3 font-semibold uppercase tracking-wider text-zinc-400">
              Displays
            </h2>

            {/* 2D Gridmap Panel Toggle */}
            <div className="mb-3 rounded border border-zinc-800 bg-zinc-950/60 p-2.5">
              <label className="flex cursor-pointer items-center justify-between font-medium">
                <span>2D Gridmap (/projected_map)</span>
                <input
                  type="checkbox"
                  checked={displayState.gridmap2d}
                  onChange={(e) =>
                    setDisplayState((s) => ({
                      ...s,
                      gridmap2d: e.target.checked,
                    }))
                  }
                  className="accent-sky-500"
                />
              </label>
            </div>

            {/* Grid */}
            <div className="mb-3 rounded border border-zinc-800 bg-zinc-950/60 p-2.5">
              <label className="flex cursor-pointer items-center justify-between font-medium">
                <span>Grid (50 × 10m XY)</span>
                <input
                  type="checkbox"
                  checked={displayState.grid}
                  onChange={(e) =>
                    setDisplayState((s) => ({ ...s, grid: e.target.checked }))
                  }
                  className="accent-sky-500"
                />
              </label>
            </div>

            {/* TF */}
            <div className="mb-3 rounded border border-zinc-800 bg-zinc-950/60 p-2.5">
              <label className="flex cursor-pointer items-center justify-between font-medium">
                <span>TF (/tf, /tf_static)</span>
                <input
                  type="checkbox"
                  checked={displayState.tf.enabled}
                  onChange={(e) =>
                    setDisplayState((s) => ({
                      ...s,
                      tf: { ...s.tf, enabled: e.target.checked },
                    }))
                  }
                  className="accent-sky-500"
                />
              </label>
              {displayState.tf.enabled && (
                <div className="mt-2 space-y-1.5 border-t border-zinc-800 pt-2 pl-2 text-[11px] text-zinc-300">
                  <div className="flex gap-3">
                    <label className="flex cursor-pointer items-center gap-1">
                      <input
                        type="checkbox"
                        checked={displayState.tf.showAxes}
                        onChange={(e) =>
                          setDisplayState((s) => ({
                            ...s,
                            tf: { ...s.tf, showAxes: e.target.checked },
                          }))
                        }
                        className="accent-sky-500"
                      />
                      Axes
                    </label>
                    <label className="flex cursor-pointer items-center gap-1">
                      <input
                        type="checkbox"
                        checked={displayState.tf.showArrows}
                        onChange={(e) =>
                          setDisplayState((s) => ({
                            ...s,
                            tf: { ...s.tf, showArrows: e.target.checked },
                          }))
                        }
                        className="accent-sky-500"
                      />
                      Arrows
                    </label>
                    <label className="flex cursor-pointer items-center gap-1">
                      <input
                        type="checkbox"
                        checked={displayState.tf.showNames}
                        onChange={(e) =>
                          setDisplayState((s) => ({
                            ...s,
                            tf: { ...s.tf, showNames: e.target.checked },
                          }))
                        }
                        className="accent-sky-500"
                      />
                      Names
                    </label>
                  </div>
                  <div className="grid grid-cols-2 gap-1 pt-1">
                    {TF_FRAMES.map((frame) => (
                      <label
                        key={frame}
                        className="flex cursor-pointer items-center gap-1.5 font-mono"
                      >
                        <input
                          type="checkbox"
                          checked={displayState.tf.frames[frame] ?? true}
                          onChange={(e) =>
                            setDisplayState((s) => ({
                              ...s,
                              tf: {
                                ...s.tf,
                                frames: {
                                  ...s.tf.frames,
                                  [frame]: e.target.checked,
                                },
                              },
                            }))
                          }
                          className="accent-sky-500"
                        />
                        {frame}
                      </label>
                    ))}
                  </div>
                </div>
              )}
            </div>

            {/* PointCloud2 Topics */}
            <div className="mb-3 rounded border border-zinc-800 bg-zinc-950/60 p-2.5">
              <div className="mb-2 font-medium text-zinc-200">
                PointCloud2 Topics
              </div>
              <div className="space-y-2">
                {POINTCLOUD_TOPICS.map((cfg) => (
                  <label
                    key={cfg.topic}
                    className="flex cursor-pointer items-start justify-between gap-2 rounded p-1 hover:bg-zinc-900"
                  >
                    <div className="min-w-0">
                      <div className="font-medium text-zinc-200">
                        {cfg.label}
                      </div>
                      <div className="truncate font-mono text-[10px] text-zinc-400">
                        {cfg.topic}
                      </div>
                      <div className="mt-0.5 text-[10px] text-zinc-500">
                        {cfg.transformer === "FlatColor"
                          ? "FlatColor (59,0,255)"
                          : `Rainbow (${cfg.channel})`}{" "}
                        • {(pointCounts[cfg.topic] ?? 0).toLocaleString()} pts
                      </div>
                    </div>
                    <input
                      type="checkbox"
                      checked={displayState.pointClouds[cfg.topic] ?? true}
                      onChange={(e) =>
                        setDisplayState((s) => ({
                          ...s,
                          pointClouds: {
                            ...s.pointClouds,
                            [cfg.topic]: e.target.checked,
                          },
                        }))
                      }
                      className="mt-1 accent-sky-500"
                    />
                  </label>
                ))}
              </div>
            </div>

            {/* MarkerArray */}
            <div className="mb-3 rounded border border-zinc-800 bg-zinc-950/60 p-2.5">
              <label className="flex cursor-pointer items-center justify-between font-medium">
                <span className="truncate">MarkerArray ({MARKER_TOPIC})</span>
                <input
                  type="checkbox"
                  checked={displayState.markers.enabled}
                  onChange={(e) =>
                    setDisplayState((s) => ({
                      ...s,
                      markers: { ...s.markers, enabled: e.target.checked },
                    }))
                  }
                  className="accent-sky-500"
                />
              </label>
              {displayState.markers.enabled && (
                <div className="mt-2 space-y-1 border-t border-zinc-800 pt-2 pl-2 font-mono text-[11px] text-zinc-300">
                  {MARKER_NAMESPACES.map((ns) => (
                    <label
                      key={ns}
                      className="flex cursor-pointer items-center gap-2"
                    >
                      <input
                        type="checkbox"
                        checked={displayState.markers.namespaces[ns] ?? true}
                        onChange={(e) =>
                          setDisplayState((s) => ({
                            ...s,
                            markers: {
                              ...s.markers,
                              namespaces: {
                                ...s.markers.namespaces,
                                [ns]: e.target.checked,
                              },
                            },
                          }))
                        }
                        className="accent-sky-500"
                      />
                      {ns}
                    </label>
                  ))}
                </div>
              )}
            </div>

            {/* Potree Octree Loader */}
            <div className="rounded border border-zinc-800 bg-zinc-950/60 p-2.5">
              <div className="mb-1.5 font-medium text-zinc-200">
                Potree Saved Cloud
              </div>
              <form onSubmit={handleLoadPotreeSubmit} className="flex gap-1.5">
                <input
                  type="text"
                  value={potreeUrlInput}
                  onChange={(e) => setPotreeUrlInput(e.target.value)}
                  placeholder="/maps/cloud.js"
                  className="min-w-0 flex-1 rounded border border-zinc-700 bg-zinc-900 px-2 py-1 font-mono text-[11px] text-zinc-100 focus:border-sky-500 focus:outline-none"
                />
                <button
                  type="submit"
                  className="rounded bg-zinc-800 px-2.5 py-1 text-[11px] font-medium text-zinc-200 hover:bg-zinc-700"
                >
                  Load
                </button>
              </form>
              {loadedPotreeClouds.length > 0 && (
                <div className="mt-2 space-y-1 border-t border-zinc-800 pt-2">
                  {loadedPotreeClouds.map((c) => (
                    <label
                      key={c.id}
                      className="flex cursor-pointer items-center justify-between gap-2 font-mono text-[11px]"
                    >
                      <span className="truncate">{c.name}</span>
                      <input
                        type="checkbox"
                        checked={potreeVisibility[c.id] ?? true}
                        onChange={(e) =>
                          setPotreeVisibility((prev) => ({
                            ...prev,
                            [c.id]: e.target.checked,
                          }))
                        }
                        className="accent-sky-500"
                      />
                    </label>
                  ))}
                </div>
              )}
            </div>
          </aside>
        )}

        {/* Viewport + Bottom Console Drawer */}
        <div className="flex min-w-0 flex-1 flex-col">
          <div
            className={
              activeView === "live"
                ? "grid min-h-0 flex-1 grid-cols-1 lg:grid-cols-3"
                : "hidden"
            }
          >
            <div
              className={`relative min-h-0 ${
                displayState.gridmap2d ? "lg:col-span-2" : "lg:col-span-3"
              }`}
            >
              <SlamViewer
                ros={ros}
                displayState={displayState}
                resetCameraSeq={resetCameraSeq}
                potreeLoadRequest={potreeLoadRequest}
                potreeVisibility={potreeVisibility}
                onPointCountsChange={setPointCounts}
                onPotreeLoaded={handlePotreeLoaded}
                onLog={appendLog}
              />
            </div>
            {displayState.gridmap2d && (
              <div className="min-h-0 lg:col-span-1">
                <Gridmap2DPanel ros={ros} />
              </div>
            )}
          </div>

          {activeView === "saved" && (
            <div className="min-h-0 flex-1">
              <SavedMapsView
                session={session}
                settings={settings}
                mapSavePath={mapSavePath}
                onLog={appendLog}
              />
            </div>
          )}

          {activeView === "localization" && (
            <div className="min-h-0 flex-1">
              <LocalizationNavView
                ros={ros}
                session={session}
                settings={settings}
                navRunning={Boolean(runningActions["start-nav"])}
                onRunNavAction={(actionId, label, navLogDir, navScriptPath) =>
                  void runSshAction(actionId, label, {
                    navLogDir,
                    navScriptPath,
                  })
                }
                onLog={appendLog}
              />
            </div>
          )}

          {/* Collapsible Console Drawer */}
          <section className="border-t border-zinc-800 bg-zinc-900">
            <div className="flex items-center justify-between px-3 py-1.5 text-xs">
              <button
                type="button"
                onClick={() => setConsoleOpen((v) => !v)}
                className="flex items-center gap-2 font-semibold text-zinc-300 hover:text-white"
              >
                <span>{consoleOpen ? "▾" : "▸"}</span>
                <span>Console / Shell Log</span>
                <span className="rounded bg-zinc-800 px-1.5 py-0.5 text-[10px] text-zinc-400">
                  {logs.length}
                </span>
              </button>
              {consoleOpen && (
                <button
                  type="button"
                  onClick={() => setLogs([])}
                  className="rounded px-2 py-0.5 text-[11px] text-zinc-400 hover:bg-zinc-800 hover:text-zinc-200"
                >
                  Clear
                </button>
              )}
            </div>
            {consoleOpen && (
              <div className="h-36 overflow-y-auto border-t border-zinc-800 bg-zinc-950 px-3 py-2 font-mono text-xs">
                {logs.length === 0 ? (
                  <p className="text-zinc-500">No log entries yet.</p>
                ) : (
                  logs.map((entry) => {
                    const color =
                      entry.level === "error"
                        ? "text-rose-400"
                        : entry.level === "warn"
                        ? "text-amber-300"
                        : entry.level === "action"
                        ? "text-sky-300"
                        : "text-zinc-300";
                    return (
                      <div key={entry.id} className="leading-relaxed">
                        <span className="mr-2 text-zinc-500">
                          [{entry.timestamp}]
                        </span>
                        <span className={color}>{entry.message}</span>
                      </div>
                    );
                  })
                )}
              </div>
            )}
          </section>
        </div>
      </div>
    </div>
  );
}

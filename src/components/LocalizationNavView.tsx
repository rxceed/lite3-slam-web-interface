"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { ActionClient, Goal, Service, Topic, type Ros, type actionlib_msgs } from "roslib";
import {
  fitCanvasViewport,
  observeCanvasSize,
  renderOccupancyGridToCanvas,
  zoomCanvasViewport,
  type Viewport2D,
} from "@/lib/canvas2d";
import { parsePointCloud2, type RosPointCloud2Message } from "@/lib/pointCloudParser";
import {
  DEFAULT_NAV_LOG_DIR,
  DEFAULT_NAV_SCRIPT_PATH,
  FIXED_FRAME,
  LOCALIZATION_POINTCLOUD_TOPICS,
  type AppSettings,
  type LogEntry,
  type OccupancyGridMessage,
  type RobotPose,
  type SessionCredentials,
} from "@/lib/rvizConfig";
import {
  createTextSprite,
  createTfVisualManager,
  createZUpViewport,
} from "@/lib/threeScene";
import { TFTree, normalizeFrameId, type RosTFMessage } from "@/lib/tfTree";

interface OdometryMessage {
  header?: { frame_id?: string };
  pose?: {
    pose?: {
      position?: { x: number; y: number; z: number };
      orientation?: { x: number; y: number; z: number; w: number };
    };
  };
}

interface LaserScanMessage {
  header?: { frame_id?: string };
  angle_min: number;
  angle_increment: number;
  range_min: number;
  range_max: number;
  ranges: number[];
}

interface NavPoseStamped {
  header?: { frame_id?: string };
  pose?: {
    position?: { x: number; y: number; z: number };
    orientation?: { x: number; y: number; z: number; w: number };
  };
}

interface NavPathMessage {
  header?: { frame_id?: string };
  poses?: NavPoseStamped[];
}

interface MoveBaseGoalMessage {
  target_pose: {
    header: { frame_id: string };
    pose: {
      position: { x: number; y: number; z: number };
      orientation: { x: number; y: number; z: number; w: number };
    };
  };
}

interface MoveBaseFeedbackMessage {
  base_position?: NavPoseStamped;
}

type MoveBaseResultMessage = Record<string, never>;

interface NavGoalStatusState {
  code: number;
  label: string;
  text?: string;
  active: boolean;
}

// ROS 1 actionlib_msgs/GoalStatus (distinct from ROS 2 action_msgs/GoalStatus in roslib)
const ROS1_GOAL_STATUS_LABELS: Record<number, string> = {
  0: "PENDING",
  1: "ACTIVE",
  2: "PREEMPTED",
  3: "SUCCEEDED",
  4: "ABORTED",
  5: "REJECTED",
  6: "PREEMPTING",
  7: "RECALLING",
  8: "RECALLED",
  9: "LOST",
};

function isGoalStatusActive(code: number): boolean {
  return code === 0 || code === 1 || code === 6 || code === 7;
}

type Tool2DMode = "pan" | "pose_estimate" | "nav_goal";

interface LocalizationNavViewProps {
  ros: Ros | null;
  session: SessionCredentials;
  settings: AppSettings;
  navRunning: boolean;
  onRunNavAction: (
    actionId: "start-nav" | "stop-nav",
    label: string,
    navLogDir: string,
    navScriptPath: string
  ) => void;
  onLog: (level: LogEntry["level"], message: string) => void;
}

const LOC_TF_FRAMES = ["map", "odom", "base_link", "rslidar", "velodyne"] as const;
const LOC_GRIDMAP_TOPICS = ["/map", "/projected_map"] as const;
const MAX_TRAIL_POINTS = 500;
const MAX_2D_SCAN_POINTS = 1500;

function drawPoseArrow(
  ctx: CanvasRenderingContext2D,
  sx: number,
  sy: number,
  canvasAngle: number,
  color: string,
  label?: string
): void {
  ctx.save();
  ctx.translate(sx, sy);
  ctx.rotate(canvasAngle);

  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2.5;

  // Arrow shaft
  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(28, 0);
  ctx.stroke();

  // Base dot
  ctx.beginPath();
  ctx.arc(0, 0, 4, 0, Math.PI * 2);
  ctx.fill();

  // Arrowhead
  ctx.beginPath();
  ctx.moveTo(34, 0);
  ctx.lineTo(22, -6);
  ctx.lineTo(24, 0);
  ctx.lineTo(22, 6);
  ctx.closePath();
  ctx.fill();

  ctx.restore();

  if (label) {
    ctx.save();
    ctx.font = "11px monospace";
    ctx.fillStyle = "rgba(9, 9, 11, 0.85)";
    const textW = ctx.measureText(label).width + 10;
    ctx.fillRect(sx + 10, sy - 24, textW, 18);
    ctx.fillStyle = color;
    ctx.fillText(label, sx + 15, sy - 11);
    ctx.restore();
  }
}

function quaternionToYaw(x: number, y: number, z: number, w: number): number {
  const euler = new THREE.Euler().setFromQuaternion(
    new THREE.Quaternion(x, y, z, w).normalize(),
    "ZYX"
  );
  return euler.z;
}

function drawRobotIndicator2D(
  ctx: CanvasRenderingContext2D,
  sx: number,
  sy: number,
  heading: number,
  haloFill: string,
  haloStroke: string,
  wedgeFill: string,
  wedgeStroke: string,
  label: string
): void {
  ctx.save();
  ctx.translate(sx, sy);

  ctx.beginPath();
  ctx.arc(0, 0, 12, 0, Math.PI * 2);
  ctx.fillStyle = haloFill;
  ctx.fill();
  ctx.lineWidth = 1.5;
  ctx.strokeStyle = haloStroke;
  ctx.stroke();

  ctx.rotate(heading);
  ctx.beginPath();
  ctx.moveTo(14, 0);
  ctx.lineTo(-7, -7);
  ctx.lineTo(-3, 0);
  ctx.lineTo(-7, 7);
  ctx.closePath();
  ctx.fillStyle = wedgeFill;
  ctx.fill();
  ctx.lineWidth = 1.5;
  ctx.strokeStyle = wedgeStroke;
  ctx.stroke();

  ctx.restore();

  ctx.save();
  ctx.font = "10px monospace";
  ctx.fillStyle = "rgba(9, 9, 11, 0.8)";
  const tw = ctx.measureText(label).width + 8;
  ctx.fillRect(sx + 13, sy - 9, tw, 15);
  ctx.fillStyle = haloStroke;
  ctx.fillText(label, sx + 17, sy + 2);
  ctx.restore();
}

function buildRobotMarker(
  bodyColor: number,
  coneColor: number,
  ringColor: number,
  label: string
): THREE.Group {
  const group = new THREE.Group();

  const bodyGeo = new THREE.BoxGeometry(0.62, 0.34, 0.24);
  const bodyMat = new THREE.MeshBasicMaterial({
    color: bodyColor,
    transparent: true,
    opacity: 0.85,
  });
  const body = new THREE.Mesh(bodyGeo, bodyMat);
  body.position.z = 0.16;
  group.add(body);

  const coneGeo = new THREE.ConeGeometry(0.16, 0.45, 16);
  coneGeo.rotateZ(-Math.PI / 2);
  const coneMat = new THREE.MeshBasicMaterial({ color: coneColor });
  const cone = new THREE.Mesh(coneGeo, coneMat);
  cone.position.set(0.52, 0, 0.18);
  group.add(cone);

  const ringGeo = new THREE.RingGeometry(0.45, 0.54, 32);
  const ringMat = new THREE.MeshBasicMaterial({
    color: ringColor,
    side: THREE.DoubleSide,
  });
  const ring = new THREE.Mesh(ringGeo, ringMat);
  ring.position.z = 0.02;
  group.add(ring);

  const sprite = createTextSprite(label);
  sprite.position.set(0, 0, 0.85);
  group.add(sprite);

  return group;
}

export function LocalizationNavView({
  ros,
  session,
  settings,
  navRunning,
  onRunNavAction,
  onLog,
}: LocalizationNavViewProps) {
  const [navLogDir, setNavLogDir] = useState(DEFAULT_NAV_LOG_DIR);
  const [navScriptPath, setNavScriptPath] = useState(DEFAULT_NAV_SCRIPT_PATH);
  const [showScriptPreview, setShowScriptPreview] = useState(false);
  const [scriptPreview, setScriptPreview] = useState<{
    path: string;
    content: string;
    truncated: boolean;
  } | null>(null);
  const [scriptPreviewLoading, setScriptPreviewLoading] = useState(false);
  const [scriptPreviewError, setScriptPreviewError] = useState<string | null>(null);
  const scriptReqSeqRef = useRef(0);

  const [showTf, setShowTf] = useState(true);
  const [followRobot, setFollowRobot] = useState(false);
  const [cloudVisibility, setCloudVisibility] = useState<Record<string, boolean>>(() => {
    const initial: Record<string, boolean> = {};
    for (const cfg of LOCALIZATION_POINTCLOUD_TOPICS) {
      initial[cfg.topic] = true;
    }
    return initial;
  });
  const [pointCounts, setPointCounts] = useState<Record<string, number>>({});
  const [baseLinkPose, setBaseLinkPose] = useState<RobotPose | null>(null);
  const [odomPose, setOdomPose] = useState<RobotPose | null>(null);
  const [gridmapTopic, setGridmapTopic] = useState<string>("/map");
  const [show2dScan, setShow2dScan] = useState(true);
  const [tool2dMode, setTool2dMode] = useState<Tool2DMode>("pan");
  const [navGoalStatus, setNavGoalStatus] = useState<NavGoalStatusState | null>(null);
  const [planPoseCount, setPlanPoseCount] = useState(0);
  const [mapInfo, setMapInfo] = useState<{
    width: number;
    height: number;
    resolution: number;
    originX: number;
    originY: number;
    originYaw: number;
  } | null>(null);

  const threeContainerRef = useRef<HTMLDivElement | null>(null);
  const canvas2dRef = useRef<HTMLCanvasElement | null>(null);
  const offscreenMapRef = useRef<HTMLCanvasElement | null>(null);

  const view2dRef = useRef<Viewport2D>({ scale: 1, offsetX: 0, offsetY: 0, fitted: false });
  const drag2dRef = useRef({ active: false, x: 0, y: 0 });
  const poseDragRef = useRef<{
    active: boolean;
    mode: "pose_estimate" | "nav_goal";
    startSx: number;
    startSy: number;
    curSx: number;
    curSy: number;
    startWx: number;
    startWy: number;
    yaw: number;
  } | null>(null);
  const mapInfoRef = useRef<{
    width: number;
    height: number;
    resolution: number;
    originX: number;
    originY: number;
    originYaw: number;
  } | null>(null);

  const mapDataRef = useRef<number[] | null>(null);
  const baseLinkPoseRef = useRef<RobotPose | null>(null);
  const odomPoseRef = useRef<RobotPose | null>(null);
  const trailRef = useRef<Array<{ x: number; y: number; z: number }>>([]);
  const scan2dPointsRef = useRef<Float32Array>(new Float32Array(0));
  const globalPlanRef = useRef<Array<{ x: number; y: number; z: number }>>([]);
  const lastEstimatedPoseRef = useRef<{ x: number; y: number; yaw: number } | null>(null);
  const lastNavGoalRef = useRef<{ x: number; y: number; yaw: number } | null>(null);

  const initialPosePubRef = useRef<Topic | null>(null);
  const moveBaseClientRef = useRef<ActionClient<
    MoveBaseGoalMessage,
    MoveBaseFeedbackMessage,
    MoveBaseResultMessage
  > | null>(null);
  const activeGoalRef = useRef<Goal<
    MoveBaseGoalMessage,
    MoveBaseFeedbackMessage,
    MoveBaseResultMessage
  > | null>(null);
  const clearCostmapsClientRef = useRef<Service<Record<string, never>, unknown> | null>(null);
  const tfTreeRef = useRef<TFTree | null>(null);

  const showTfRef = useRef(showTf);
  const followRobotRef = useRef(followRobot);
  const cloudVisRef = useRef(cloudVisibility);
  const show2dScanRef = useRef(show2dScan);
  const onLogRef = useRef(onLog);

  useEffect(() => {
    showTfRef.current = showTf;
    followRobotRef.current = followRobot;
    cloudVisRef.current = cloudVisibility;
    show2dScanRef.current = show2dScan;
  }, [showTf, followRobot, cloudVisibility, show2dScan]);

  useEffect(() => {
    onLogRef.current = onLog;
  }, [onLog]);

  const fetchScriptPreview = useCallback(
    async (targetPath: string) => {
      const cleaned = targetPath.trim() || DEFAULT_NAV_SCRIPT_PATH;
      const reqId = ++scriptReqSeqRef.current;
      setScriptPreviewLoading(true);
      setScriptPreviewError(null);

      try {
        const res = await fetch("/api/ssh/read-script", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            host: settings.sshHost,
            port: settings.sshPort,
            username: session.username,
            password: session.password,
            scriptPath: cleaned,
          }),
        });
        const data = (await res.json().catch(() => null)) as {
          ok?: boolean;
          path?: string;
          content?: string;
          truncated?: boolean;
          error?: string;
        } | null;

        if (reqId !== scriptReqSeqRef.current) return;

        if (!res.ok || !data?.ok) {
          const msg = data?.error || `HTTP ${res.status}`;
          setScriptPreview(null);
          setScriptPreviewError(msg);
          onLogRef.current("warn", `Failed to preview script ${cleaned}: ${msg}`);
          return;
        }

        setScriptPreview({
          path: data.path ?? cleaned,
          content: data.content ?? "",
          truncated: Boolean(data.truncated),
        });
      } catch (err: unknown) {
        if (reqId !== scriptReqSeqRef.current) return;
        const msg = err instanceof Error ? err.message : String(err);
        setScriptPreview(null);
        setScriptPreviewError(msg);
        onLogRef.current("warn", `Failed to preview script ${cleaned}: ${msg}`);
      } finally {
        if (reqId === scriptReqSeqRef.current) {
          setScriptPreviewLoading(false);
        }
      }
    },
    [session.password, session.username, settings.sshHost, settings.sshPort]
  );

  const threeApiRef = useRef<{
    resetCamera: () => void;
    syncVisibility: () => void;
    updateGlobalPlan3D: (pts: Array<{ x: number; y: number; z: number }>) => void;
  } | null>(null);

  const worldToMapPixel = useCallback(
    (
      wx: number,
      wy: number,
      info: NonNullable<typeof mapInfoRef.current>
    ): { px: number; py: number } => {
      const dx = wx - info.originX;
      const dy = wy - info.originY;
      const cos = Math.cos(-info.originYaw);
      const sin = Math.sin(-info.originYaw);
      const localX = dx * cos - dy * sin;
      const localY = dx * sin + dy * cos;
      const gx = localX / info.resolution;
      const gy = localY / info.resolution;
      return {
        px: gx,
        py: info.height - 1 - gy,
      };
    },
    []
  );

  const screenToWorld = useCallback(
    (
      sx: number,
      sy: number,
      info: NonNullable<typeof mapInfoRef.current>
    ): { wx: number; wy: number } => {
      const { scale, offsetX, offsetY } = view2dRef.current;
      const px = (sx - offsetX) / scale;
      const py = (sy - offsetY) / scale;
      const localX = px * info.resolution;
      const localY = (info.height - 1 - py) * info.resolution;
      const cos = Math.cos(info.originYaw);
      const sin = Math.sin(info.originYaw);
      return {
        wx: info.originX + (localX * cos - localY * sin),
        wy: info.originY + (localX * sin + localY * cos),
      };
    },
    []
  );

  const draw2D = useCallback(() => {
    const canvas = canvas2dRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    ctx.fillStyle = "#1e1e1e";
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    const offscreen = offscreenMapRef.current;
    const info = mapInfoRef.current;

    if (!offscreen || !info || offscreen.width === 0 || offscreen.height === 0) {
      ctx.fillStyle = "#71717a";
      ctx.font = "12px monospace";
      ctx.textAlign = "center";
      ctx.fillText(
        `Waiting for ${gridmapTopic} (nav_msgs/OccupancyGrid)...`,
        canvas.width / 2,
        canvas.height / 2
      );

      const activePose = baseLinkPoseRef.current ?? odomPoseRef.current;
      if (activePose) {
        ctx.fillStyle = "#22d3ee";
        ctx.fillText(
          `Robot pose (${activePose.source}): X=${activePose.x.toFixed(2)} Y=${activePose.y.toFixed(2)}`,
          canvas.width / 2,
          canvas.height / 2 + 22
        );
      }
      return;
    }

    if (!view2dRef.current.fitted) {
      view2dRef.current = fitCanvasViewport(canvas, offscreen.width, offscreen.height);
    }

    const { scale, offsetX, offsetY } = view2dRef.current;

    ctx.save();
    ctx.translate(offsetX, offsetY);
    ctx.scale(scale, scale);
    ctx.imageSmoothingEnabled = scale < 2;
    ctx.drawImage(offscreen, 0, 0);
    ctx.restore();

    // Draw 2D LiDAR Scan points in crisp screen coordinates
    if (show2dScanRef.current && scan2dPointsRef.current.length >= 2) {
      const pts = scan2dPointsRef.current;
      const dotSize = Math.max(2, Math.min(4, scale * 0.8));
      const half = dotSize / 2;
      ctx.fillStyle = "#f43f5e";
      for (let i = 0; i < pts.length; i += 2) {
        const { px, py } = worldToMapPixel(pts[i], pts[i + 1], info);
        const sx = offsetX + px * scale;
        const sy = offsetY + py * scale;
        if (sx >= -4 && sx <= canvas.width + 4 && sy >= -4 && sy <= canvas.height + 4) {
          ctx.fillRect(sx - half, sy - half, dotSize, dotSize);
        }
      }
    }

    // Draw /move_base/GlobalPlanner/plan path polyline
    if (globalPlanRef.current.length > 1) {
      const planPts = globalPlanRef.current;
      ctx.save();
      ctx.beginPath();
      for (let i = 0; i < planPts.length; i++) {
        const { px, py } = worldToMapPixel(planPts[i].x, planPts[i].y, info);
        const sx = offsetX + px * scale;
        const sy = offsetY + py * scale;
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      }
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 2.5;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.stroke();

      ctx.fillStyle = "#bae6fd";
      const step = Math.max(1, Math.floor(planPts.length / 40));
      for (let i = 0; i < planPts.length; i += step) {
        const { px, py } = worldToMapPixel(planPts[i].x, planPts[i].y, info);
        const sx = offsetX + px * scale;
        const sy = offsetY + py * scale;
        ctx.beginPath();
        ctx.arc(sx, sy, 2.2, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }

    // Draw last published 2D Pose Estimate (/initialpose) and 2D Nav Goal
    if (lastEstimatedPoseRef.current) {
      const ep = lastEstimatedPoseRef.current;
      const { px, py } = worldToMapPixel(ep.x, ep.y, info);
      drawPoseArrow(
        ctx,
        offsetX + px * scale,
        offsetY + py * scale,
        -(ep.yaw - info.originYaw),
        "rgba(245, 158, 11, 0.85)"
      );
    }

    if (lastNavGoalRef.current) {
      const ng = lastNavGoalRef.current;
      const { px, py } = worldToMapPixel(ng.x, ng.y, info);
      drawPoseArrow(
        ctx,
        offsetX + px * scale,
        offsetY + py * scale,
        -(ng.yaw - info.originYaw),
        "rgba(192, 132, 252, 0.9)"
      );
    }

    // Draw active Pose Estimate / Nav Goal drag preview
    if (poseDragRef.current?.active) {
      const drag = poseDragRef.current;
      const previewColor =
        drag.mode === "pose_estimate" ? "#fbbf24" : "#c084fc";
      const tag = drag.mode === "pose_estimate" ? "InitPose" : "Goal";
      drawPoseArrow(
        ctx,
        drag.startSx,
        drag.startSy,
        -(drag.yaw - info.originYaw),
        previewColor,
        `${tag} (${drag.startWx.toFixed(2)}, ${drag.startWy.toFixed(2)}, ${((drag.yaw * 180) / Math.PI).toFixed(0)}°)`
      );
    }

    // Draw Odom Indicator (/odom) first, then base_link (TF) on top
    const odom = odomPoseRef.current;
    if (odom) {
      const { px, py } = worldToMapPixel(odom.x, odom.y, info);
      drawRobotIndicator2D(
        ctx,
        offsetX + px * scale,
        offsetY + py * scale,
        -(odom.yaw - info.originYaw),
        "rgba(249, 115, 22, 0.18)",
        "#f97316",
        "#fbbf24",
        "#78350f",
        "odom"
      );
    }

    const baseLink = baseLinkPoseRef.current;
    if (baseLink) {
      const { px, py } = worldToMapPixel(baseLink.x, baseLink.y, info);
      drawRobotIndicator2D(
        ctx,
        offsetX + px * scale,
        offsetY + py * scale,
        -(baseLink.yaw - info.originYaw),
        "rgba(34, 211, 238, 0.2)",
        "#22d3ee",
        "#34d399",
        "#064e3b",
        "base_link"
      );
    }
  }, [gridmapTopic, worldToMapPixel]);

  const center2DOnRobot = useCallback(() => {
    const canvas = canvas2dRef.current;
    const info = mapInfoRef.current;
    const pose = baseLinkPoseRef.current ?? odomPoseRef.current;
    if (!canvas || !info || !pose) return;
    const { px, py } = worldToMapPixel(pose.x, pose.y, info);
    const scale = view2dRef.current.scale;
    view2dRef.current = {
      scale,
      offsetX: canvas.width / 2 - px * scale,
      offsetY: canvas.height / 2 - py * scale,
      fitted: true,
    };
    draw2D();
  }, [draw2D, worldToMapPixel]);

  const sceneDataRef = useRef<{
    tfTree: TFTree;
    pcObjects: Map<string, { points: THREE.Points; frameId: string }>;
    countsSnapshot: Record<string, number>;
    recordOdomPose: (nextPose: RobotPose) => void;
    updateGlobalPlan3D: (pts: Array<{ x: number; y: number; z: number }>) => void;
  } | null>(null);
  const draw2DRef = useRef(draw2D);

  useEffect(() => {
    draw2DRef.current = draw2D;
  }, [draw2D]);

  // ResizeObserver for 2D map canvas
  useEffect(() => {
    const canvas = canvas2dRef.current;
    if (!canvas) return;
    return observeCanvasSize(canvas, draw2D);
  }, [draw2D]);

  // 3D Scene (hdl_localization + TF)
  useEffect(() => {
    const container = threeContainerRef.current;
    if (!container) return;

    const viewport = createZUpViewport(container, { ambientIntensity: 0.85 });
    const { scene, camera, renderer, controls, resetOrbitView } = viewport;
    resetOrbitView();

    const tfTree = new TFTree();
    tfTreeRef.current = tfTree;
    const { tfGroup, updateTfVisuals } = createTfVisualManager(
      scene,
      LOC_TF_FRAMES
    );

    // Robot 3D Markers (base_link + odom) & Trajectory Trail
    const baseLinkMarker = buildRobotMarker(
      0x06b6d4,
      0x34d399,
      0x22d3ee,
      "base_link"
    );
    baseLinkMarker.visible = false;
    scene.add(baseLinkMarker);

    const odomMarker = buildRobotMarker(
      0xf97316,
      0xfbbf24,
      0xf59e0b,
      "odom"
    );
    odomMarker.visible = false;
    scene.add(odomMarker);

    const trailGeometry = new THREE.BufferGeometry();
    trailGeometry.setAttribute(
      "position",
      new THREE.BufferAttribute(new Float32Array(MAX_TRAIL_POINTS * 3), 3)
    );
    trailGeometry.setDrawRange(0, 0);
    const trailLine = new THREE.Line(
      trailGeometry,
      new THREE.LineBasicMaterial({ color: 0x22d3ee })
    );
    trailLine.frustumCulled = false;
    scene.add(trailLine);

    // 3D Global Planner Path (/move_base/GlobalPlanner/plan)
    let maxPlanPts = 2000;
    const planGeometry = new THREE.BufferGeometry();
    planGeometry.setAttribute(
      "position",
      new THREE.BufferAttribute(new Float32Array(maxPlanPts * 3), 3)
    );
    planGeometry.setDrawRange(0, 0);
    const globalPlanLine = new THREE.Line(
      planGeometry,
      new THREE.LineBasicMaterial({ color: 0x38bdf8 })
    );
    globalPlanLine.frustumCulled = false;
    scene.add(globalPlanLine);

    const updateGlobalPlan3D = (pts: Array<{ x: number; y: number; z: number }>) => {
      if (pts.length > maxPlanPts) {
        maxPlanPts = pts.length + 500;
        planGeometry.setAttribute(
          "position",
          new THREE.BufferAttribute(new Float32Array(maxPlanPts * 3), 3)
        );
      }
      const attr = planGeometry.getAttribute("position") as THREE.BufferAttribute;
      for (let i = 0; i < pts.length; i++) {
        attr.setXYZ(i, pts[i].x, pts[i].y, pts[i].z + 0.08);
      }
      attr.needsUpdate = true;
      planGeometry.setDrawRange(0, pts.length);
    };

    // PointClouds (/globalmap, /aligned_points, /velodyne_points)
    const pcObjects = new Map<
      string,
      { points: THREE.Points; frameId: string }
    >();
    const countsSnapshot: Record<string, number> = {};

    for (const cfg of LOCALIZATION_POINTCLOUD_TOPICS) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(0), 3));
      geo.setAttribute("color", new THREE.BufferAttribute(new Float32Array(0), 3));
      const mat = new THREE.PointsMaterial({
        size: cfg.sizePx,
        sizeAttenuation: false,
        vertexColors: true,
      });
      const points = new THREE.Points(geo, mat);
      points.frustumCulled = false;
      points.matrixAutoUpdate = false;
      scene.add(points);
      pcObjects.set(cfg.topic, { points, frameId: FIXED_FRAME });
      countsSnapshot[cfg.topic] = 0;
    }

    const syncVisibility = () => {
      tfGroup.visible = showTfRef.current;
      for (const [topicName, entry] of pcObjects.entries()) {
        entry.points.visible = cloudVisRef.current[topicName] ?? true;
      }
    };
    threeApiRef.current = {
      resetCamera: resetOrbitView,
      syncVisibility,
      updateGlobalPlan3D,
    };
    syncVisibility();

    let lastBaseUiUpdateAt = 0;
    let lastOdomUiUpdateAt = 0;
    let last2dRedrawAt = 0;

    const recordBaseLinkPose = (nextPose: RobotPose) => {
      baseLinkPoseRef.current = nextPose;
      baseLinkMarker.visible = true;
      baseLinkMarker.position.set(nextPose.x, nextPose.y, nextPose.z);
      baseLinkMarker.quaternion.set(
        nextPose.qx,
        nextPose.qy,
        nextPose.qz,
        nextPose.qw
      );

      const trail = trailRef.current;
      const prevPt = trail[trail.length - 1];
      const distSq = prevPt
        ? (nextPose.x - prevPt.x) ** 2 + (nextPose.y - prevPt.y) ** 2
        : Infinity;
      if (distSq > 0.0225) {
        trail.push({ x: nextPose.x, y: nextPose.y, z: nextPose.z + 0.05 });
        if (trail.length > MAX_TRAIL_POINTS) {
          trail.shift();
        }
        const posAttr = trailGeometry.getAttribute("position") as THREE.BufferAttribute;
        for (let i = 0; i < trail.length; i++) {
          posAttr.setXYZ(i, trail[i].x, trail[i].y, trail[i].z);
        }
        posAttr.needsUpdate = true;
        trailGeometry.setDrawRange(0, trail.length);
      }

      if (followRobotRef.current) {
        const deltaX = nextPose.x - controls.target.x;
        const deltaY = nextPose.y - controls.target.y;
        camera.position.x += deltaX;
        camera.position.y += deltaY;
        controls.target.set(nextPose.x, nextPose.y, nextPose.z);
      }

      const now = performance.now();
      if (now - lastBaseUiUpdateAt > 120) {
        lastBaseUiUpdateAt = now;
        setBaseLinkPose(nextPose);
      }
      if (now - last2dRedrawAt > 100) {
        last2dRedrawAt = now;
        draw2DRef.current();
      }
    };

    const recordOdomPose = (nextPose: RobotPose) => {
      odomPoseRef.current = nextPose;
      odomMarker.visible = true;
      odomMarker.position.set(nextPose.x, nextPose.y, nextPose.z);
      odomMarker.quaternion.set(
        nextPose.qx,
        nextPose.qy,
        nextPose.qz,
        nextPose.qw
      );

      const now = performance.now();
      if (now - lastOdomUiUpdateAt > 120) {
        lastOdomUiUpdateAt = now;
        setOdomPose(nextPose);
      }
      if (now - last2dRedrawAt > 100) {
        last2dRedrawAt = now;
        draw2DRef.current();
      }
    };

    sceneDataRef.current = {
      tfTree,
      pcObjects,
      countsSnapshot,
      recordOdomPose,
      updateGlobalPlan3D,
    };

    let animId = 0;
    const renderLoop = () => {
      animId = requestAnimationFrame(renderLoop);

      const tfStates = tfTree.getFrameStates(LOC_TF_FRAMES, FIXED_FRAME);
      updateTfVisuals(tfStates, FIXED_FRAME, {
        enabled: showTfRef.current,
        showArrows: true,
      });

      // Always track base_link in map frame from TF
      const tfSourceFrame = tfTree.canTransform("base_link", FIXED_FRAME)
        ? "base_link"
        : tfTree.canTransform("rslidar", FIXED_FRAME)
        ? "rslidar"
        : tfTree.canTransform("velodyne", FIXED_FRAME)
        ? "velodyne"
        : null;
      if (tfSourceFrame) {
        const mat = tfTree.getWorldMatrix(tfSourceFrame, FIXED_FRAME);
        const pos = new THREE.Vector3();
        const q = new THREE.Quaternion();
        const sc = new THREE.Vector3();
        mat.decompose(pos, q, sc);
        recordBaseLinkPose({
          x: pos.x,
          y: pos.y,
          z: pos.z,
          qx: q.x,
          qy: q.y,
          qz: q.z,
          qw: q.w,
          yaw: quaternionToYaw(q.x, q.y, q.z, q.w),
          source: `tf:${tfSourceFrame}`,
        });
      }

      for (const entry of pcObjects.values()) {
        entry.points.matrix.copy(tfTree.getWorldMatrix(entry.frameId, FIXED_FRAME));
        entry.points.matrixWorldNeedsUpdate = true;
      }

      controls.update();
      renderer.render(scene, camera);
    };
    animId = requestAnimationFrame(renderLoop);

    return () => {
      cancelAnimationFrame(animId);
      threeApiRef.current = null;
      sceneDataRef.current = null;
      tfTreeRef.current = null;
      viewport.dispose();
    };
  }, []);

  // ROS subscriptions (hdl_localization + TF + move_base actionlib + scan)
  useEffect(() => {
    const data = sceneDataRef.current;
    if (!ros || !data) return;

    const { tfTree, pcObjects, countsSnapshot, recordOdomPose, updateGlobalPlan3D } = data;
    const subscriptions: Topic[] = [];
    const tmpVec = new THREE.Vector3();

    onLogRef.current(
      "info",
      "Localization & Nav subscribed to hdl_localization topics."
    );

    const initialPoseTopic = new Topic({
      ros,
      name: "/initialpose",
      messageType: "geometry_msgs/PoseWithCovarianceStamped",
    });
    initialPoseTopic.advertise();
    initialPosePubRef.current = initialPoseTopic;

    moveBaseClientRef.current = new ActionClient<
      MoveBaseGoalMessage,
      MoveBaseFeedbackMessage,
      MoveBaseResultMessage
    >({
      ros,
      serverName: "/move_base",
      actionName: "move_base_msgs/MoveBaseAction",
    });
    clearCostmapsClientRef.current = new Service<Record<string, never>, unknown>({
      ros,
      name: "/move_base/clear_costmaps",
      serviceType: "std_srvs/Empty",
    });

    const globalPlanSub = new Topic<NavPathMessage>({
      ros,
      name: "/move_base/GlobalPlanner/plan",
      messageType: "nav_msgs/Path",
      queue_length: 1,
    });
    globalPlanSub.subscribe((msg) => {
      const poses = msg.poses ?? [];
      const pathFrame = normalizeFrameId(msg.header?.frame_id || FIXED_FRAME);
      const out: Array<{ x: number; y: number; z: number }> = [];
      for (const ps of poses) {
        const pos = ps.pose?.position;
        if (!pos) continue;
        const poseFrame = normalizeFrameId(ps.header?.frame_id || pathFrame);
        const mat = tfTree.getWorldMatrix(poseFrame, FIXED_FRAME);
        tmpVec.set(pos.x, pos.y, pos.z).applyMatrix4(mat);
        out.push({ x: tmpVec.x, y: tmpVec.y, z: tmpVec.z });
      }
      globalPlanRef.current = out;
      setPlanPoseCount(out.length);
      updateGlobalPlan3D(out);
      draw2DRef.current();
    });
    subscriptions.push(globalPlanSub as unknown as Topic);

    let lastLaserScanAt = 0;
    let lastAlignedAt = 0;
    let lastScan2dRedrawAt = 0;

    const handleTf = (msg: RosTFMessage) => tfTree.updateFromTFMessage(msg);
    const tfTopic = new Topic<RosTFMessage>({
      ros,
      name: "/tf",
      messageType: "tf2_msgs/TFMessage",
    });
    tfTopic.subscribe(handleTf);
    subscriptions.push(tfTopic as unknown as Topic);

    const tfStaticTopic = new Topic<RosTFMessage>({
      ros,
      name: "/tf_static",
      messageType: "tf2_msgs/TFMessage",
    });
    tfStaticTopic.subscribe(handleTf);
    subscriptions.push(tfStaticTopic as unknown as Topic);

    const odomTopic = new Topic<OdometryMessage>({
      ros,
      name: "/odom",
      messageType: "nav_msgs/Odometry",
      queue_length: 1,
    });
    odomTopic.subscribe((msg) => {
      const p = msg.pose?.pose?.position;
      const o = msg.pose?.pose?.orientation;
      if (!p || !o) return;

      const frameId = normalizeFrameId(msg.header?.frame_id || FIXED_FRAME);
      const frameMat = tfTree.canTransform(frameId, FIXED_FRAME)
        ? tfTree.getWorldMatrix(frameId, FIXED_FRAME)
        : new THREE.Matrix4();
      const localMat = new THREE.Matrix4().compose(
        new THREE.Vector3(p.x, p.y, p.z),
        new THREE.Quaternion(o.x, o.y, o.z, o.w).normalize(),
        new THREE.Vector3(1, 1, 1)
      );
      const worldMat = new THREE.Matrix4().multiplyMatrices(frameMat, localMat);
      const worldPos = new THREE.Vector3();
      const worldQuat = new THREE.Quaternion();
      const worldScale = new THREE.Vector3();
      worldMat.decompose(worldPos, worldQuat, worldScale);

      recordOdomPose({
        x: worldPos.x,
        y: worldPos.y,
        z: worldPos.z,
        qx: worldQuat.x,
        qy: worldQuat.y,
        qz: worldQuat.z,
        qw: worldQuat.w,
        yaw: quaternionToYaw(worldQuat.x, worldQuat.y, worldQuat.z, worldQuat.w),
        source: "/odom",
      });
    });
    subscriptions.push(odomTopic as unknown as Topic);

    for (const cfg of LOCALIZATION_POINTCLOUD_TOPICS) {
      const pcTopic = new Topic<RosPointCloud2Message>({
        ros,
        name: cfg.topic,
        messageType: "sensor_msgs/PointCloud2",
        queue_length: cfg.queueSize,
      });
      pcTopic.subscribe((msg) => {
        const parsed = parsePointCloud2(msg, cfg);
        const entry = pcObjects.get(cfg.topic);
        if (!entry) return;
        const frameId = normalizeFrameId(msg.header?.frame_id || FIXED_FRAME);
        entry.frameId = frameId;
        entry.points.geometry.setAttribute(
          "position",
          new THREE.BufferAttribute(parsed.positions, 3)
        );
        entry.points.geometry.setAttribute(
          "color",
          new THREE.BufferAttribute(parsed.colors, 3)
        );
        entry.points.geometry.computeBoundingSphere();

        countsSnapshot[cfg.topic] = parsed.count;
        setPointCounts({ ...countsSnapshot });

        const now = performance.now();
        const isAligned = cfg.topic === "/aligned_points";
        const isVelodyneFallback =
          cfg.topic === "/velodyne_points" &&
          now - lastLaserScanAt > 1500 &&
          now - lastAlignedAt > 1500;
        const shouldProject2d =
          (isAligned && now - lastLaserScanAt > 1500) || isVelodyneFallback;

        if (shouldProject2d && parsed.count > 0) {
          if (isAligned) lastAlignedAt = now;
          const frameMat = tfTree.getWorldMatrix(frameId, FIXED_FRAME);
          const step = Math.max(1, Math.floor(parsed.count / MAX_2D_SCAN_POINTS));
          const outCount = Math.ceil(parsed.count / step);
          const projected = new Float32Array(outCount * 2);
          let outIdx = 0;
          for (let i = 0; i < parsed.count; i += step) {
            tmpVec.set(
              parsed.positions[i * 3],
              parsed.positions[i * 3 + 1],
              parsed.positions[i * 3 + 2]
            );
            tmpVec.applyMatrix4(frameMat);
            projected[outIdx++] = tmpVec.x;
            projected[outIdx++] = tmpVec.y;
          }
          scan2dPointsRef.current = projected.subarray(0, outIdx);
          if (now - lastScan2dRedrawAt > 65) {
            lastScan2dRedrawAt = now;
            draw2DRef.current();
          }
        }
      });
      subscriptions.push(pcTopic as unknown as Topic);
    }

    const laserScanTopic = new Topic<LaserScanMessage>({
      ros,
      name: "/scan",
      messageType: "sensor_msgs/LaserScan",
      queue_length: 1,
    });
    laserScanTopic.subscribe((msg) => {
      if (!Array.isArray(msg.ranges) || msg.ranges.length === 0) return;
      const frameId = normalizeFrameId(msg.header?.frame_id || "base_link");
      const frameMat = tfTree.getWorldMatrix(frameId, FIXED_FRAME);
      const step = Math.max(1, Math.floor(msg.ranges.length / MAX_2D_SCAN_POINTS));
      const projected = new Float32Array(Math.ceil(msg.ranges.length / step) * 2);
      let outIdx = 0;
      for (let i = 0; i < msg.ranges.length; i += step) {
        const r = msg.ranges[i];
        if (!Number.isFinite(r) || r < msg.range_min || r > msg.range_max) {
          continue;
        }
        const angle = msg.angle_min + i * msg.angle_increment;
        tmpVec.set(r * Math.cos(angle), r * Math.sin(angle), 0);
        tmpVec.applyMatrix4(frameMat);
        projected[outIdx++] = tmpVec.x;
        projected[outIdx++] = tmpVec.y;
      }
      const now = performance.now();
      lastLaserScanAt = now;
      scan2dPointsRef.current = projected.subarray(0, outIdx);
      if (now - lastScan2dRedrawAt > 65) {
        lastScan2dRedrawAt = now;
        draw2DRef.current();
      }
    });
    subscriptions.push(laserScanTopic as unknown as Topic);

    return () => {
      clearCostmapsClientRef.current = null;
      if (activeGoalRef.current) {
        try {
          activeGoalRef.current.cancel();
        } catch {
          // ignore
        }
        activeGoalRef.current = null;
      }
      if (moveBaseClientRef.current) {
        try {
          moveBaseClientRef.current.dispose();
        } catch {
          // ignore
        }
        moveBaseClientRef.current = null;
      }
      if (initialPosePubRef.current) {
        try {
          initialPosePubRef.current.unadvertise();
        } catch {
          // ignore
        }
        initialPosePubRef.current = null;
      }
      for (const topic of subscriptions) {
        try {
          topic.unsubscribe();
        } catch {
          // ignore
        }
      }
    };
  }, [ros]);

  // 2D OccupancyGrid subscription (re-subscribes when gridmapTopic changes)
  useEffect(() => {
    if (!ros) return;
    const mapTopic = new Topic<OccupancyGridMessage>({
      ros,
      name: gridmapTopic,
      messageType: "nav_msgs/OccupancyGrid",
      queue_length: 1,
    });
    mapTopic.subscribe((msg) => {
      const rendered = renderOccupancyGridToCanvas(msg, offscreenMapRef.current);
      if (!rendered) return;
      offscreenMapRef.current = rendered.canvas;
      if (rendered.resized) view2dRef.current.fitted = false;

      mapDataRef.current = msg.data;
      const orig = msg.info.origin;
      const ori = orig?.orientation ?? { x: 0, y: 0, z: 0, w: 1 };
      const nextInfo = {
        width: rendered.canvas.width,
        height: rendered.canvas.height,
        resolution: msg.info.resolution || 0.05,
        originX: orig?.position?.x ?? 0,
        originY: orig?.position?.y ?? 0,
        originYaw: quaternionToYaw(ori.x, ori.y, ori.z, ori.w),
      };
      mapInfoRef.current = nextInfo;
      setMapInfo(nextInfo);
      draw2D();
    });

    return () => {
      try {
        mapTopic.unsubscribe();
      } catch {
        // ignore
      }
    };
  }, [ros, gridmapTopic, draw2D]);

  useEffect(() => {
    threeApiRef.current?.syncVisibility();
  }, [showTf, cloudVisibility]);

  useEffect(() => {
    draw2D();
  }, [show2dScan, draw2D]);

  const snapToFreeCell = useCallback(
    (wx: number, wy: number): { wx: number; wy: number; snapped: boolean } => {
      const info = mapInfoRef.current;
      const data = mapDataRef.current;
      if (!info || !data || data.length < info.width * info.height) {
        return { wx, wy, snapped: false };
      }

      const { px, py } = worldToMapPixel(wx, wy, info);
      const cx = Math.round(px);
      const cy = Math.round(info.height - 1 - py);

      const getVal = (gx: number, gy: number): number => {
        if (gx < 0 || gy < 0 || gx >= info.width || gy >= info.height) return -1;
        return data[gy * info.width + gx];
      };

      const isClear = (gx: number, gy: number): boolean => {
        if (getVal(gx, gy) !== 0) return false;
        return (
          getVal(gx + 1, gy) < 65 &&
          getVal(gx - 1, gy) < 65 &&
          getVal(gx, gy + 1) < 65 &&
          getVal(gx, gy - 1) < 65
        );
      };

      if (isClear(cx, cy)) {
        return { wx, wy, snapped: false };
      }

      let bestClear: { gx: number; gy: number; distSq: number } | null = null;
      let bestFree: { gx: number; gy: number; distSq: number } | null = null;
      const maxR = 12;

      for (let dy = -maxR; dy <= maxR; dy++) {
        for (let dx = -maxR; dx <= maxR; dx++) {
          const distSq = dx * dx + dy * dy;
          if (distSq > maxR * maxR) continue;
          const gx = cx + dx;
          const gy = cy + dy;
          if (getVal(gx, gy) !== 0) continue;
          if (!bestFree || distSq < bestFree.distSq) {
            bestFree = { gx, gy, distSq };
          }
          if (isClear(gx, gy) && (!bestClear || distSq < bestClear.distSq)) {
            bestClear = { gx, gy, distSq };
          }
        }
      }

      const chosen = bestClear ?? bestFree;
      if (!chosen) return { wx, wy, snapped: false };

      const localX = (chosen.gx + 0.5) * info.resolution;
      const localY = (chosen.gy + 0.5) * info.resolution;
      const cos = Math.cos(info.originYaw);
      const sin = Math.sin(info.originYaw);
      return {
        wx: info.originX + (localX * cos - localY * sin),
        wy: info.originY + (localX * sin + localY * cos),
        snapped: true,
      };
    },
    [worldToMapPixel]
  );

  const clearMoveBaseCostmaps = useCallback(async (logOnCall = false): Promise<void> => {
    const client = clearCostmapsClientRef.current;
    if (!client) {
      if (logOnCall) {
        onLogRef.current("warn", "Rosbridge not connected; cannot clear costmaps.");
      }
      return;
    }
    await new Promise<void>((resolve) => {
      client.callService(
        {},
        () => {
          if (logOnCall) {
            onLogRef.current("info", "Cleared /move_base costmaps.");
          }
          resolve();
        },
        () => resolve(),
        3
      );
    });
  }, []);

  const cancelMoveBaseGoal = useCallback(() => {
    const client = moveBaseClientRef.current;
    if (activeGoalRef.current) {
      const prevGoal = activeGoalRef.current;
      activeGoalRef.current = null;
      try {
        prevGoal.cancel();
      } catch {
        // ignore
      }
      if (client) {
        delete client.goals[prevGoal.goalID];
      }
    }
    try {
      client?.cancel();
    } catch {
      // ignore
    }
    globalPlanRef.current = [];
    lastNavGoalRef.current = null;
    setPlanPoseCount(0);
    setNavGoalStatus(null);
    threeApiRef.current?.updateGlobalPlan3D([]);
    draw2D();
    onLogRef.current("info", "Cancelled /move_base action goal.");
  }, [draw2D]);

  const sendMoveBaseGoal = useCallback(
    (rawX: number, rawY: number, yaw: number) => {
      const client = moveBaseClientRef.current;
      if (!client) {
        onLogRef.current(
          "warn",
          "Rosbridge not connected; cannot send /move_base action goal."
        );
        return;
      }

      const snapped = snapToFreeCell(rawX, rawY);
      const goalX = snapped.wx;
      const goalY = snapped.wy;
      if (snapped.snapped) {
        onLogRef.current(
          "info",
          `Snapped goal to nearest free cell (${goalX.toFixed(2)}m, ${goalY.toFixed(2)}m) to avoid costmap inflation.`
        );
      }

      if (activeGoalRef.current) {
        const prevGoal = activeGoalRef.current;
        activeGoalRef.current = null;
        try {
          prevGoal.cancel();
        } catch {
          // ignore
        }
        delete client.goals[prevGoal.goalID];
      }

      lastNavGoalRef.current = { x: goalX, y: goalY, yaw };
      globalPlanRef.current = [];
      setPlanPoseCount(0);
      threeApiRef.current?.updateGlobalPlan3D([]);
      draw2D();

      const qz = Math.sin(yaw / 2);
      const qw = Math.cos(yaw / 2);

      const goal = new Goal<
        MoveBaseGoalMessage,
        MoveBaseFeedbackMessage,
        MoveBaseResultMessage
      >({
        actionClient: client,
        goalMessage: {
          target_pose: {
            header: { frame_id: FIXED_FRAME },
            pose: {
              position: { x: goalX, y: goalY, z: 0 },
              orientation: { x: 0, y: 0, z: qz, w: qw },
            },
          },
        },
      });
      activeGoalRef.current = goal;
      setNavGoalStatus({ code: 0, label: "PENDING", active: true });

      let lastStatusCode: number | null = null;
      let lastFeedbackLogAt = 0;

      goal.on("status", (st: actionlib_msgs.GoalStatus) => {
        if (activeGoalRef.current !== goal) return;
        const code = Number(st.status);
        if (code === lastStatusCode) return;
        lastStatusCode = code;
        const label = ROS1_GOAL_STATUS_LABELS[code] ?? `STATUS_${code}`;
        const active = isGoalStatusActive(code);
        setNavGoalStatus({ code, label, text: st.text, active });
        const detail = st.text ? ` — ${st.text}` : "";
        const level: LogEntry["level"] =
          code === 4 || code === 5 || code === 9
            ? "error"
            : code === 2 || code === 8
            ? "warn"
            : "info";
        onLogRef.current(level, `/move_base goal ${goal.goalID}: ${label}${detail}`);
      });

      goal.on("feedback", (fb: MoveBaseFeedbackMessage) => {
        if (activeGoalRef.current !== goal) return;
        const now = performance.now();
        if (now - lastFeedbackLogAt < 2000) return;
        lastFeedbackLogAt = now;
        const pos = fb?.base_position?.pose?.position;
        if (pos) {
          onLogRef.current(
            "info",
            `/move_base feedback (${goal.goalID}): X=${pos.x.toFixed(2)}m, Y=${pos.y.toFixed(2)}m`
          );
        }
      });

      goal.on("result", () => {
        delete client.goals[goal.goalID];
        if (activeGoalRef.current === goal) {
          activeGoalRef.current = null;
          setNavGoalStatus((prev) => (prev ? { ...prev, active: false } : null));
        }
      });

      goal.send();
      onLogRef.current(
        "action",
        `Sent /move_base action goal (${goal.goalID}): X=${goalX.toFixed(2)}m, Y=${goalY.toFixed(2)}m, Yaw=${((yaw * 180) / Math.PI).toFixed(1)}°`
      );
    },
    [draw2D, snapToFreeCell]
  );

  const publish2DPose = useCallback(
    (mode: "pose_estimate" | "nav_goal", x: number, y: number, yaw: number) => {
      const qz = Math.sin(yaw / 2);
      const qw = Math.cos(yaw / 2);

      if (mode === "pose_estimate") {
        lastEstimatedPoseRef.current = { x, y, yaw };
        if (initialPosePubRef.current) {
          const covariance = new Array<number>(36).fill(0);
          covariance[0] = 0.25;
          covariance[7] = 0.25;
          covariance[35] = 0.06853891945200942;

          initialPosePubRef.current.publish({
            header: { frame_id: FIXED_FRAME },
            pose: {
              pose: {
                position: { x, y, z: 0 },
                orientation: { x: 0, y: 0, z: qz, w: qw },
              },
              covariance,
            },
          });
          onLogRef.current(
            "action",
            `Published 2D Pose Estimate to /initialpose: X=${x.toFixed(2)}m, Y=${y.toFixed(2)}m, Yaw=${((yaw * 180) / Math.PI).toFixed(1)}°`
          );
        } else {
          onLogRef.current(
            "warn",
            "Rosbridge not connected; cannot publish /initialpose."
          );
        }
        draw2D();
      } else {
        sendMoveBaseGoal(x, y, yaw);
      }
    },
    [draw2D, sendMoveBaseGoal]
  );

  return (
    <div className="flex h-full flex-col bg-zinc-950 text-zinc-100">
      {/* Navigation Control & Config Bar */}
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800 bg-zinc-900/70 px-3 py-2 text-xs">
        <div className="flex flex-wrap items-center gap-2">
          <label className="flex items-center gap-1.5 rounded border border-zinc-700 bg-zinc-950 px-2 py-1 text-[11px] text-zinc-400">
            <span>LOG_DIR:</span>
            <input
              type="text"
              value={navLogDir}
              onChange={(e) => setNavLogDir(e.target.value)}
              placeholder={DEFAULT_NAV_LOG_DIR}
              className="w-44 bg-transparent font-mono text-xs text-zinc-100 focus:outline-none"
            />
          </label>
          <label className="flex items-center gap-1.5 rounded border border-zinc-700 bg-zinc-950 px-2 py-1 text-[11px] text-zinc-400">
            <span>Nav Script:</span>
            <input
              type="text"
              value={navScriptPath}
              onChange={(e) => setNavScriptPath(e.target.value)}
              onKeyDown={(e) => {
                if (e.key === "Enter" && showScriptPreview) {
                  void fetchScriptPreview(navScriptPath);
                }
              }}
              placeholder={DEFAULT_NAV_SCRIPT_PATH}
              className="w-80 bg-transparent font-mono text-xs text-zinc-100 focus:outline-none"
            />
          </label>
          <button
            type="button"
            onClick={() => {
              const next = !showScriptPreview;
              setShowScriptPreview(next);
              if (next) {
                void fetchScriptPreview(navScriptPath);
              }
            }}
            className={`rounded-md border px-2.5 py-1.5 text-xs font-medium transition ${
              showScriptPreview
                ? "border-sky-500/60 bg-sky-500/20 text-sky-200 hover:bg-sky-500/30"
                : "border-zinc-700 bg-zinc-800 text-zinc-200 hover:bg-zinc-700"
            }`}
          >
            {showScriptPreview ? "Hide Script" : "Preview Script"}
          </button>
          <button
            type="button"
            disabled={navRunning}
            onClick={() =>
              onRunNavAction("start-nav", "Start Nav", navLogDir, navScriptPath)
            }
            className="rounded-md bg-emerald-600 px-3 py-1.5 text-xs font-semibold text-white shadow-sm transition hover:bg-emerald-500 disabled:cursor-not-allowed disabled:opacity-60"
          >
            {navRunning ? "Start Nav..." : "Start Nav"}
          </button>
          <button
            type="button"
            onClick={() =>
              onRunNavAction("stop-nav", "Stop Nav", navLogDir, navScriptPath)
            }
            className="rounded-md bg-rose-600 px-3 py-1.5 text-xs font-semibold text-white shadow-sm transition hover:bg-rose-500"
          >
            Stop Nav
          </button>
        </div>

        <div className="flex flex-wrap items-center gap-2 font-mono text-[11px]">
          {baseLinkPose ? (
            <span className="rounded border border-cyan-500/40 bg-cyan-500/15 px-2.5 py-1 text-cyan-200">
              base_link: X={baseLinkPose.x.toFixed(2)}m, Y=
              {baseLinkPose.y.toFixed(2)}m, Z={baseLinkPose.z.toFixed(2)}m, Yaw=
              {((baseLinkPose.yaw * 180) / Math.PI).toFixed(1)}°
            </span>
          ) : (
            <span className="rounded border border-zinc-700 bg-zinc-950 px-2.5 py-1 text-zinc-400">
              base_link: waiting TF...
            </span>
          )}
          {odomPose ? (
            <span className="rounded border border-amber-500/40 bg-amber-500/15 px-2.5 py-1 text-amber-200">
              odom: X={odomPose.x.toFixed(2)}m, Y={odomPose.y.toFixed(2)}m, Z=
              {odomPose.z.toFixed(2)}m, Yaw=
              {((odomPose.yaw * 180) / Math.PI).toFixed(1)}°
            </span>
          ) : (
            <span className="rounded border border-zinc-700 bg-zinc-950 px-2.5 py-1 text-zinc-400">
              odom: waiting /odom...
            </span>
          )}
        </div>
      </div>

      {/* Toggleable Nav Script Preview */}
      {showScriptPreview && (
        <div className="border-b border-zinc-800 bg-zinc-950">
          <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800/80 bg-zinc-900/90 px-3 py-1.5 text-[11px]">
            <div className="flex flex-wrap items-center gap-2 font-mono">
              <span className="font-sans font-semibold text-zinc-200">
                Script Preview
              </span>
              <span className="text-sky-300">
                {scriptPreview?.path ?? (navScriptPath.trim() || DEFAULT_NAV_SCRIPT_PATH)}
              </span>
              {scriptPreview &&
                scriptPreview.path !==
                  (navScriptPath.trim() || DEFAULT_NAV_SCRIPT_PATH) && (
                  <span className="rounded border border-amber-500/40 bg-amber-500/15 px-1.5 py-0.5 text-[10px] text-amber-200">
                    modified — click Reload
                  </span>
                )}
              {scriptPreview && (
                <span className="text-zinc-500">
                  {scriptPreview.content.split(/\r?\n/).length} lines
                  {scriptPreview.truncated ? " (truncated at 256 KB)" : ""}
                </span>
              )}
            </div>
            <div className="flex items-center gap-1.5">
              <button
                type="button"
                disabled={scriptPreviewLoading}
                onClick={() => void fetchScriptPreview(navScriptPath)}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] text-zinc-200 hover:bg-zinc-700 disabled:opacity-50"
              >
                {scriptPreviewLoading ? "Loading..." : "Reload"}
              </button>
              <button
                type="button"
                onClick={() => setShowScriptPreview(false)}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] text-zinc-300 hover:bg-zinc-700"
              >
                Close
              </button>
            </div>
          </div>
          <div className="max-h-56 overflow-auto px-3 py-2 font-mono text-xs">
            {scriptPreviewLoading ? (
              <p className="text-zinc-400">Reading script over SSH...</p>
            ) : scriptPreviewError ? (
              <p className="text-rose-400">{scriptPreviewError}</p>
            ) : scriptPreview ? (
              <pre className="whitespace-pre text-zinc-200">
                {scriptPreview.content || "(empty file)"}
              </pre>
            ) : null}
          </div>
        </div>
      )}

      {/* Split 3D Localization + 2D Map Localization */}
      <div className="grid min-h-0 flex-1 grid-cols-1 lg:grid-cols-2">
        {/* Left: 3D hdl_localization & TF */}
        <div className="flex min-h-0 flex-col border-b border-zinc-800 lg:border-r lg:border-b-0">
          <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800 bg-zinc-900 px-3 py-1.5 text-xs">
            <div className="flex flex-wrap items-center gap-3">
              <span className="font-semibold text-zinc-200">
                3D Localization & TF (hdl_localization)
              </span>
              <label className="flex cursor-pointer items-center gap-1 text-[11px] text-zinc-300">
                <input
                  type="checkbox"
                  checked={showTf}
                  onChange={(e) => setShowTf(e.target.checked)}
                  className="accent-sky-500"
                />
                TF
              </label>
              {LOCALIZATION_POINTCLOUD_TOPICS.map((cfg) => (
                <label
                  key={cfg.topic}
                  className="flex cursor-pointer items-center gap-1 font-mono text-[11px] text-zinc-300"
                >
                  <input
                    type="checkbox"
                    checked={cloudVisibility[cfg.topic] ?? true}
                    onChange={(e) =>
                      setCloudVisibility((prev) => ({
                        ...prev,
                        [cfg.topic]: e.target.checked,
                      }))
                    }
                    className="accent-sky-500"
                  />
                  <span>{cfg.topic}</span>
                  <span className="text-zinc-500">
                    ({(pointCounts[cfg.topic] ?? 0).toLocaleString()})
                  </span>
                </label>
              ))}
            </div>

            <div className="flex items-center gap-2">
              <label className="flex cursor-pointer items-center gap-1 text-[11px] text-zinc-300">
                <input
                  type="checkbox"
                  checked={followRobot}
                  onChange={(e) => setFollowRobot(e.target.checked)}
                  className="accent-cyan-500"
                />
                Follow Robot
              </label>
              <button
                type="button"
                onClick={() => threeApiRef.current?.resetCamera()}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] hover:bg-zinc-700"
              >
                Reset 3D
              </button>
            </div>
          </div>

          <div className="relative min-h-0 flex-1 bg-[#303030]">
            <div ref={threeContainerRef} className="h-full w-full" />
          </div>
        </div>

        {/* Right: 2D Map Localization + Robot Position */}
        <div className="flex min-h-0 flex-col">
          <div className="flex flex-wrap items-center justify-between gap-2 border-b border-zinc-800 bg-zinc-900 px-3 py-1.5 text-xs">
            <div className="flex items-center gap-2">
              <span className="font-semibold text-zinc-200">
                2D Map Localization
              </span>
              <select
                value={gridmapTopic}
                onChange={(e) => {
                  offscreenMapRef.current = null;
                  mapInfoRef.current = null;
                  mapDataRef.current = null;
                  setMapInfo(null);
                  setGridmapTopic(e.target.value);
                }}
                className="rounded border border-zinc-700 bg-zinc-950 px-2 py-0.5 font-mono text-[11px] text-zinc-200 focus:border-sky-500 focus:outline-none"
              >
                {LOC_GRIDMAP_TOPICS.map((t) => (
                  <option key={t} value={t}>
                    {t}
                  </option>
                ))}
              </select>
              {mapInfo && (
                <span className="font-mono text-[11px] text-zinc-400">
                  {mapInfo.width}×{mapInfo.height} ({mapInfo.resolution.toFixed(3)}m/px)
                </span>
              )}
            </div>

            <div className="flex flex-wrap items-center gap-1.5">
              <label className="mr-1 flex cursor-pointer items-center gap-1 text-[11px] text-zinc-300">
                <input
                  type="checkbox"
                  checked={show2dScan}
                  onChange={(e) => setShow2dScan(e.target.checked)}
                  className="accent-rose-500"
                />
                LiDAR Scan
              </label>
              <button
                type="button"
                disabled={!mapInfo}
                onClick={() =>
                  setTool2dMode((m) =>
                    m === "pose_estimate" ? "pan" : "pose_estimate"
                  )
                }
                title="Click and drag on the 2D map to publish /initialpose"
                className={`rounded border px-2 py-0.5 text-[11px] font-medium transition disabled:opacity-40 ${
                  tool2dMode === "pose_estimate"
                    ? "border-amber-400 bg-amber-500/20 text-amber-200"
                    : "border-zinc-700 bg-zinc-800 text-zinc-200 hover:bg-zinc-700"
                }`}
              >
                2D Pose Estimate
              </button>
              <button
                type="button"
                disabled={!mapInfo}
                onClick={() =>
                  setTool2dMode((m) => (m === "nav_goal" ? "pan" : "nav_goal"))
                }
                title="Click and drag on the 2D map to send a MoveBaseAction goal to /move_base"
                className={`rounded border px-2 py-0.5 text-[11px] font-medium transition disabled:opacity-40 ${
                  tool2dMode === "nav_goal"
                    ? "border-purple-400 bg-purple-500/20 text-purple-200"
                    : "border-zinc-700 bg-zinc-800 text-zinc-200 hover:bg-zinc-700"
                }`}
              >
                2D Nav Goal
              </button>
              {navGoalStatus && (
                <span
                  title={navGoalStatus.text}
                  className={`rounded border px-2 py-0.5 font-mono text-[10px] font-semibold ${
                    navGoalStatus.active
                      ? "border-sky-500/50 bg-sky-500/15 text-sky-200"
                      : navGoalStatus.code === 3
                      ? "border-emerald-500/50 bg-emerald-500/15 text-emerald-200"
                      : navGoalStatus.code === 4 ||
                        navGoalStatus.code === 5 ||
                        navGoalStatus.code === 9
                      ? "border-rose-500/50 bg-rose-500/15 text-rose-200"
                      : "border-amber-500/50 bg-amber-500/15 text-amber-200"
                  }`}
                >
                  MoveBase: {navGoalStatus.label}
                </span>
              )}
              {(navGoalStatus !== null || planPoseCount > 0) && (
                <button
                  type="button"
                  onClick={cancelMoveBaseGoal}
                  className="rounded border border-rose-500/50 bg-rose-600/20 px-2 py-0.5 text-[11px] text-rose-200 hover:bg-rose-600/35"
                >
                  Cancel Goal
                </button>
              )}
              <button
                type="button"
                onClick={() => void clearMoveBaseCostmaps(true)}
                title="Call /move_base/clear_costmaps to clear stale lethal obstacle cells"
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] text-zinc-200 hover:bg-zinc-700"
              >
                Clear Costmaps
              </button>
              <button
                type="button"
                disabled={(!baseLinkPose && !odomPose) || !mapInfo}
                onClick={center2DOnRobot}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] hover:bg-zinc-700 disabled:opacity-40"
              >
                Center Robot
              </button>
              <button
                type="button"
                onClick={() => {
                  view2dRef.current.fitted = false;
                  draw2D();
                }}
                className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] hover:bg-zinc-700"
              >
                Fit Map
              </button>
            </div>
          </div>

          <div className="relative min-h-0 flex-1 bg-[#1e1e1e]">
            <canvas
              ref={canvas2dRef}
              onWheel={(e) => {
                const canvas = canvas2dRef.current;
                if (!canvas) return;
                view2dRef.current = zoomCanvasViewport(
                  view2dRef.current,
                  canvas,
                  e.clientX,
                  e.clientY,
                  e.deltaY
                );
                draw2D();
              }}
              onMouseDown={(e) => {
                const canvas = canvas2dRef.current;
                const info = mapInfoRef.current;
                if (tool2dMode !== "pan" && canvas && info) {
                  const rect = canvas.getBoundingClientRect();
                  const sx = e.clientX - rect.left;
                  const sy = e.clientY - rect.top;
                  const { wx, wy } = screenToWorld(sx, sy, info);
                  poseDragRef.current = {
                    active: true,
                    mode: tool2dMode,
                    startSx: sx,
                    startSy: sy,
                    curSx: sx,
                    curSy: sy,
                    startWx: wx,
                    startWy: wy,
                    yaw: 0,
                  };
                  draw2D();
                  return;
                }
                drag2dRef.current = { active: true, x: e.clientX, y: e.clientY };
              }}
              onMouseMove={(e) => {
                const canvas = canvas2dRef.current;
                const info = mapInfoRef.current;
                if (poseDragRef.current?.active && canvas && info) {
                  const rect = canvas.getBoundingClientRect();
                  const sx = e.clientX - rect.left;
                  const sy = e.clientY - rect.top;
                  const { wx, wy } = screenToWorld(sx, sy, info);
                  const dx = wx - poseDragRef.current.startWx;
                  const dy = wy - poseDragRef.current.startWy;
                  const yaw =
                    Math.hypot(dx, dy) > 0.05 ? Math.atan2(dy, dx) : 0;
                  poseDragRef.current = {
                    ...poseDragRef.current,
                    curSx: sx,
                    curSy: sy,
                    yaw,
                  };
                  draw2D();
                  return;
                }
                if (!drag2dRef.current.active) return;
                const dx = e.clientX - drag2dRef.current.x;
                const dy = e.clientY - drag2dRef.current.y;
                drag2dRef.current = { active: true, x: e.clientX, y: e.clientY };
                view2dRef.current.offsetX += dx;
                view2dRef.current.offsetY += dy;
                view2dRef.current.fitted = true;
                draw2D();
              }}
              onMouseUp={() => {
                if (poseDragRef.current?.active) {
                  const { mode, startWx, startWy, yaw } = poseDragRef.current;
                  poseDragRef.current = null;
                  setTool2dMode("pan");
                  publish2DPose(mode, startWx, startWy, yaw);
                  return;
                }
                drag2dRef.current.active = false;
              }}
              onMouseLeave={() => {
                if (poseDragRef.current?.active) {
                  poseDragRef.current = null;
                  draw2D();
                }
                drag2dRef.current.active = false;
              }}
              className={`h-full w-full ${
                tool2dMode === "pan"
                  ? "cursor-grab active:cursor-grabbing"
                  : "cursor-crosshair"
              }`}
            />
            {tool2dMode !== "pan" && (
              <div className="pointer-events-none absolute top-2 left-2 rounded border border-zinc-700 bg-zinc-950/90 px-2.5 py-1 font-mono text-[11px] text-amber-200">
                {tool2dMode === "pose_estimate"
                  ? "2D Pose Estimate: click & drag on map to set robot position and orientation"
                  : "2D Nav Goal: click & drag on map to set goal position and orientation"}
              </div>
            )}
          </div>
          <div className="flex flex-wrap items-center gap-3 border-t border-zinc-800 bg-zinc-950 px-3 py-1 text-[10px] text-zinc-400">
            <span className="flex items-center gap-1">
              <span className="inline-block h-2 w-2 rounded-full bg-rose-500" />
              LiDAR Scan
            </span>
            <span className="flex items-center gap-1">
              <span className="inline-block h-2 w-2 rounded-full bg-emerald-400" />
              base_link (TF)
            </span>
            <span className="flex items-center gap-1">
              <span className="inline-block h-2 w-2 rounded-full bg-amber-400" />
              odom (/odom)
            </span>
            <span className="flex items-center gap-1">
              <span className="inline-block h-2 w-2 rounded-full bg-yellow-500" />
              /initialpose
            </span>
            <span className="flex items-center gap-1">
              <span className="inline-block h-2 w-2 rounded-full bg-purple-400" />
              /move_base/goal (actionlib)
            </span>
            <span className="flex items-center gap-1">
              <span className="inline-block h-0.5 w-3 bg-sky-400" />
              /move_base/GlobalPlanner/plan
              {planPoseCount > 0 ? ` (${planPoseCount} pts)` : ""}
            </span>
          </div>
        </div>
      </div>
    </div>
  );
}

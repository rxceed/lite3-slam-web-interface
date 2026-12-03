"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { Potree } from "potree-core";
import { Ros, Service, Topic } from "roslib";
import { parsePointCloud2, type RosPointCloud2Message } from "@/lib/pointCloudParser";
import {
  BACKGROUND_COLOR,
  DEFAULT_NAV_LOG_DIR,
  DEFAULT_NAV_SCRIPT_PATH,
  FIXED_FRAME,
  GRID_CONFIG,
  INITIAL_VIEW,
  LOCALIZATION_POINTCLOUD_TOPICS,
  type LogEntry,
  type RobotPose,
} from "@/lib/rvizConfig";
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

interface OccupancyGridMessage {
  header?: { frame_id?: string };
  info: {
    resolution: number;
    width: number;
    height: number;
    origin?: {
      position?: { x: number; y: number; z: number };
      orientation?: { x: number; y: number; z: number; w: number };
    };
  };
  data: number[];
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

interface GetPlanRequest {
  start: NavPoseStamped;
  goal: NavPoseStamped;
  tolerance: number;
}

interface GetPlanResponse {
  plan?: NavPathMessage;
}

interface PendingGoalState {
  x: number;
  y: number;
  yaw: number;
  status: "planning" | "ready";
}

interface DynamicReconfigureConfig {
  bools: Array<{ name: string; value: boolean }>;
  ints: Array<{ name: string; value: number }>;
  strs: Array<{ name: string; value: string }>;
  doubles: Array<{ name: string; value: number }>;
  groups: Array<Record<string, unknown>>;
}

interface DynamicReconfigureRequest {
  config: DynamicReconfigureConfig;
}

type Tool2DMode = "pan" | "pose_estimate" | "nav_goal";

interface LocalizationNavViewProps {
  rosbridgeUrl: string;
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

function createTextSprite(text: string): THREE.Sprite {
  const canvas = document.createElement("canvas");
  canvas.width = 256;
  canvas.height = 64;
  const ctx = canvas.getContext("2d");
  if (ctx) {
    ctx.font = "bold 26px monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillStyle = "rgba(0, 0, 0, 0.55)";
    ctx.fillRect(24, 10, 208, 44);
    ctx.fillStyle = "#f4f4f5";
    ctx.fillText(text, 128, 32);
  }
  const texture = new THREE.CanvasTexture(canvas);
  const material = new THREE.SpriteMaterial({ map: texture, depthTest: false });
  const sprite = new THREE.Sprite(material);
  sprite.scale.set(2.4, 0.6, 1);
  return sprite;
}

function disposeObject3D(obj: THREE.Object3D): void {
  obj.traverse((child) => {
    const mesh = child as THREE.Mesh;
    if (mesh.geometry) {
      mesh.geometry.dispose();
    }
    if (mesh.material) {
      const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
      for (const mat of materials) {
        const spriteMat = mat as THREE.SpriteMaterial;
        if (spriteMat.map) spriteMat.map.dispose();
        mat.dispose();
      }
    }
  });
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
  rosbridgeUrl,
  navRunning,
  onRunNavAction,
  onLog,
}: LocalizationNavViewProps) {
  const [navLogDir, setNavLogDir] = useState(DEFAULT_NAV_LOG_DIR);
  const [navScriptPath, setNavScriptPath] = useState(DEFAULT_NAV_SCRIPT_PATH);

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
  const [autoPublishGoal, setAutoPublishGoal] = useState(false);
  const [pendingGoal, setPendingGoal] = useState<PendingGoalState | null>(null);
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

  const view2dRef = useRef({ scale: 1, offsetX: 0, offsetY: 0, fitted: false });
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
  const navGoalPubRef = useRef<Topic | null>(null);
  const moveBaseCancelPubRef = useRef<Topic | null>(null);
  const makePlanClientRef = useRef<Service<GetPlanRequest, GetPlanResponse> | null>(null);
  const fallbackMakePlanClientRef = useRef<Service<GetPlanRequest, GetPlanResponse> | null>(null);
  const clearCostmapsClientRef = useRef<Service<Record<string, never>, unknown> | null>(null);
  const globalPlannerReconfClientRef = useRef<Service<DynamicReconfigureRequest, unknown> | null>(null);
  const plannerRestoredRef = useRef(false);
  const tfTreeRef = useRef<TFTree | null>(null);

  const showTfRef = useRef(showTf);
  const followRobotRef = useRef(followRobot);
  const cloudVisRef = useRef(cloudVisibility);
  const show2dScanRef = useRef(show2dScan);
  const autoPublishGoalRef = useRef(autoPublishGoal);
  const onLogRef = useRef(onLog);

  useEffect(() => {
    showTfRef.current = showTf;
    followRobotRef.current = followRobot;
    cloudVisRef.current = cloudVisibility;
    show2dScanRef.current = show2dScan;
    autoPublishGoalRef.current = autoPublishGoal;
  }, [showTf, followRobot, cloudVisibility, show2dScan, autoPublishGoal]);

  useEffect(() => {
    onLogRef.current = onLog;
  }, [onLog]);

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
      const pad = 24;
      const sx = (canvas.width - pad) / offscreen.width;
      const sy = (canvas.height - pad) / offscreen.height;
      const scale = Math.max(0.1, Math.min(sx, sy));
      view2dRef.current = {
        scale,
        offsetX: (canvas.width - offscreen.width * scale) / 2,
        offsetY: (canvas.height - offscreen.height * scale) / 2,
        fitted: true,
      };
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

  // ResizeObserver for 2D map canvas
  useEffect(() => {
    const canvas = canvas2dRef.current;
    if (!canvas || !canvas.parentElement) return;
    const resize = () => {
      if (!canvas.parentElement) return;
      canvas.width = Math.max(1, canvas.parentElement.clientWidth);
      canvas.height = Math.max(1, canvas.parentElement.clientHeight);
      draw2D();
    };
    resize();
    const ro = new ResizeObserver(resize);
    ro.observe(canvas.parentElement);
    return () => ro.disconnect();
  }, [draw2D]);

  // 3D Scene + ROS subscriptions (hdl_localization + TF + 2D Map)
  useEffect(() => {
    const container = threeContainerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(BACKGROUND_COLOR);

    const w = Math.max(1, container.clientWidth);
    const h = Math.max(1, container.clientHeight);
    const camera = new THREE.PerspectiveCamera(50, w / h, 0.01, 2000);
    camera.up.set(0, 0, 1);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(w, h);
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;

    const resetCamera = () => {
      const { distance, pitch, yaw, focalPoint } = INITIAL_VIEW;
      camera.position.set(
        focalPoint[0] + distance * Math.cos(pitch) * Math.cos(yaw),
        focalPoint[1] + distance * Math.cos(pitch) * Math.sin(yaw),
        focalPoint[2] + distance * Math.sin(pitch)
      );
      controls.target.set(focalPoint[0], focalPoint[1], focalPoint[2]);
      controls.update();
    };
    resetCamera();

    scene.add(new THREE.AmbientLight(0xffffff, 0.85));
    const grid = new THREE.GridHelper(
      GRID_CONFIG.cellSize * GRID_CONFIG.planeCellCount,
      GRID_CONFIG.planeCellCount,
      GRID_CONFIG.color,
      GRID_CONFIG.color
    );
    grid.rotation.x = Math.PI / 2;
    (grid.material as THREE.Material).transparent = true;
    (grid.material as THREE.Material).opacity = GRID_CONFIG.alpha;
    scene.add(grid);

    // TF Visuals
    const tfGroup = new THREE.Group();
    scene.add(tfGroup);
    const tfTree = new TFTree();
    tfTreeRef.current = tfTree;
    const tfVisuals = new Map<
      string,
      { axes: THREE.AxesHelper; label: THREE.Sprite; arrowLine: THREE.Line }
    >();

    const ensureTfVisual = (frameId: string) => {
      const existing = tfVisuals.get(frameId);
      if (existing) return existing;
      const axes = new THREE.AxesHelper(1);
      const label = createTextSprite(frameId);
      const arrowGeo = new THREE.BufferGeometry();
      arrowGeo.setAttribute(
        "position",
        new THREE.BufferAttribute(new Float32Array(6), 3)
      );
      const arrowMat = new THREE.LineBasicMaterial({ color: 0xfacc15 });
      const arrowLine = new THREE.Line(arrowGeo, arrowMat);
      arrowLine.frustumCulled = false;

      tfGroup.add(axes);
      tfGroup.add(label);
      tfGroup.add(arrowLine);

      const created = { axes, label, arrowLine };
      tfVisuals.set(frameId, created);
      return created;
    };

    for (const frame of LOC_TF_FRAMES) {
      ensureTfVisual(frame);
    }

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

    const potree = new Potree();
    void potree;

    const syncVisibility = () => {
      tfGroup.visible = showTfRef.current;
      for (const [topicName, entry] of pcObjects.entries()) {
        entry.points.visible = cloudVisRef.current[topicName] ?? true;
      }
    };
    threeApiRef.current = { resetCamera, syncVisibility, updateGlobalPlan3D };
    syncVisibility();

    const ro = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (!entry) return;
      const nw = Math.max(1, entry.contentRect.width);
      const nh = Math.max(1, entry.contentRect.height);
      camera.aspect = nw / nh;
      camera.updateProjectionMatrix();
      renderer.setSize(nw, nh);
    });
    ro.observe(container);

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
        draw2D();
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
        draw2D();
      }
    };

    let animId = 0;
    const renderLoop = () => {
      animId = requestAnimationFrame(renderLoop);

      const tfStates = tfTree.getFrameStates(LOC_TF_FRAMES, FIXED_FRAME);
      for (const st of tfStates) {
        const visual = ensureTfVisual(st.frameId);
        visual.axes.position.copy(st.position);
        visual.axes.quaternion.setFromRotationMatrix(st.matrix);
        visual.label.position.set(st.position.x, st.position.y, st.position.z + 0.65);

        if (st.parentPosition && st.frameId !== FIXED_FRAME) {
          const posAttr = visual.arrowLine.geometry.getAttribute(
            "position"
          ) as THREE.BufferAttribute;
          posAttr.setXYZ(0, st.parentPosition.x, st.parentPosition.y, st.parentPosition.z);
          posAttr.setXYZ(1, st.position.x, st.position.y, st.position.z);
          posAttr.needsUpdate = true;
          visual.arrowLine.visible = showTfRef.current;
        } else {
          visual.arrowLine.visible = false;
        }
      }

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

    // Connect Rosbridge
    const ros = new Ros({ url: rosbridgeUrl });
    const subscriptions: Topic[] = [];

    ros.on("connection", () => {
      onLogRef.current(
        "info",
        `Localization & Nav subscribed to hdl_localization topics (${rosbridgeUrl}).`
      );

      const initialPoseTopic = new Topic({
        ros,
        name: "/initialpose",
        messageType: "geometry_msgs/PoseWithCovarianceStamped",
      });
      initialPoseTopic.advertise();
      initialPosePubRef.current = initialPoseTopic;

      const navGoalTopic = new Topic({
        ros,
        name: "/move_base_simple/goal",
        messageType: "geometry_msgs/PoseStamped",
      });
      navGoalTopic.advertise();
      navGoalPubRef.current = navGoalTopic;

      const cancelTopic = new Topic({
        ros,
        name: "/move_base/cancel",
        messageType: "actionlib_msgs/GoalID",
      });
      cancelTopic.advertise();
      moveBaseCancelPubRef.current = cancelTopic;

      makePlanClientRef.current = new Service<GetPlanRequest, GetPlanResponse>({
        ros,
        name: "/move_base/make_plan",
        serviceType: "nav_msgs/GetPlan",
      });
      fallbackMakePlanClientRef.current = new Service<GetPlanRequest, GetPlanResponse>({
        ros,
        name: "/move_base/GlobalPlanner/make_plan",
        serviceType: "nav_msgs/GetPlan",
      });
      clearCostmapsClientRef.current = new Service<Record<string, never>, unknown>({
        ros,
        name: "/move_base/clear_costmaps",
        serviceType: "std_srvs/Empty",
      });
      globalPlannerReconfClientRef.current = new Service<DynamicReconfigureRequest, unknown>({
        ros,
        name: "/move_base/GlobalPlanner/set_parameters",
        serviceType: "dynamic_reconfigure/Reconfigure",
      });
      plannerRestoredRef.current = false;

      const plannerParamUpdatesSub = new Topic<DynamicReconfigureConfig>({
        ros,
        name: "/move_base/GlobalPlanner/parameter_updates",
        messageType: "dynamic_reconfigure/Config",
        queue_length: 1,
      });
      plannerParamUpdatesSub.subscribe((cfg) => {
        if (plannerRestoredRef.current || !cfg) return;
        const lethal = cfg.ints?.find((p) => p.name === "lethal_cost")?.value;
        const neutral = cfg.ints?.find((p) => p.name === "neutral_cost")?.value;
        if (lethal === 0 || neutral === 0) {
          plannerRestoredRef.current = true;
          const patched: DynamicReconfigureConfig = {
            bools: (cfg.bools ?? []).map((p) =>
              p.name === "use_grid_path" || p.name === "allow_unknown"
                ? { ...p, value: true }
                : p
            ),
            ints: (cfg.ints ?? []).map((p) =>
              p.name === "lethal_cost"
                ? { ...p, value: 253 }
                : p.name === "neutral_cost"
                ? { ...p, value: 50 }
                : p
            ),
            strs: cfg.strs ?? [],
            doubles: (cfg.doubles ?? []).map((p) =>
              p.name === "cost_factor" && p.value <= 0
                ? { ...p, value: 3.0 }
                : p
            ),
            groups: cfg.groups ?? [],
          };
          globalPlannerReconfClientRef.current?.callService(
            { config: patched },
            () => {
              onLogRef.current(
                "info",
                "Restored /move_base/GlobalPlanner defaults (lethal_cost=253, neutral_cost=50, cost_factor=3.0)."
              );
            },
            () => {
              plannerRestoredRef.current = false;
            },
            4
          );
        }
      });
      subscriptions.push(plannerParamUpdatesSub as unknown as Topic);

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
        draw2D();
      });
      subscriptions.push(globalPlanSub as unknown as Topic);

      let lastLaserScanAt = 0;
      let lastAlignedAt = 0;
      let lastScan2dRedrawAt = 0;
      const tmpVec = new THREE.Vector3();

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
              draw2D();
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
        const step = Math.max(
          1,
          Math.floor(msg.ranges.length / MAX_2D_SCAN_POINTS)
        );
        const projected = new Float32Array(
          Math.ceil(msg.ranges.length / step) * 2
        );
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
          draw2D();
        }
      });
      subscriptions.push(laserScanTopic as unknown as Topic);

      const mapTopic = new Topic<OccupancyGridMessage>({
        ros,
        name: gridmapTopic,
        messageType: "nav_msgs/OccupancyGrid",
        queue_length: 1,
      });
      mapTopic.subscribe((msg) => {
        const mw = msg.info?.width ?? 0;
        const mh = msg.info?.height ?? 0;
        if (mw <= 0 || mh <= 0 || !Array.isArray(msg.data)) return;

        let offscreen = offscreenMapRef.current;
        if (!offscreen) {
          offscreen = document.createElement("canvas");
          offscreenMapRef.current = offscreen;
        }
        if (offscreen.width !== mw || offscreen.height !== mh) {
          offscreen.width = mw;
          offscreen.height = mh;
          view2dRef.current.fitted = false;
        }

        const octx = offscreen.getContext("2d");
        if (!octx) return;
        const img = octx.createImageData(mw, mh);
        const out = img.data;
        const data = msg.data;

        for (let y = 0; y < mh; y++) {
          const srcRow = y * mw;
          const dstRow = (mh - 1 - y) * mw;
          for (let x = 0; x < mw; x++) {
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

        mapDataRef.current = msg.data;
        const orig = msg.info.origin;
        const ori = orig?.orientation ?? { x: 0, y: 0, z: 0, w: 1 };
        const nextInfo = {
          width: mw,
          height: mh,
          resolution: msg.info.resolution || 0.05,
          originX: orig?.position?.x ?? 0,
          originY: orig?.position?.y ?? 0,
          originYaw: quaternionToYaw(ori.x, ori.y, ori.z, ori.w),
        };
        mapInfoRef.current = nextInfo;
        setMapInfo(nextInfo);
        draw2D();
      });
      subscriptions.push(mapTopic as unknown as Topic);
    });

    return () => {
      cancelAnimationFrame(animId);
      ro.disconnect();
      threeApiRef.current = null;
      tfTreeRef.current = null;
      makePlanClientRef.current = null;
      fallbackMakePlanClientRef.current = null;
      clearCostmapsClientRef.current = null;
      globalPlannerReconfClientRef.current = null;
      plannerRestoredRef.current = false;
      if (initialPosePubRef.current) {
        try {
          initialPosePubRef.current.unadvertise();
        } catch {
          // ignore
        }
        initialPosePubRef.current = null;
      }
      if (navGoalPubRef.current) {
        try {
          navGoalPubRef.current.unadvertise();
        } catch {
          // ignore
        }
        navGoalPubRef.current = null;
      }
      if (moveBaseCancelPubRef.current) {
        try {
          moveBaseCancelPubRef.current.unadvertise();
        } catch {
          // ignore
        }
        moveBaseCancelPubRef.current = null;
      }
      for (const topic of subscriptions) {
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
      controls.dispose();
      disposeObject3D(scene);
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, [rosbridgeUrl, gridmapTopic, draw2D]);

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

  const cancelActiveMoveBaseGoal = useCallback(() => {
    if (moveBaseCancelPubRef.current) {
      moveBaseCancelPubRef.current.publish({
        stamp: { secs: 0, nsecs: 0 },
        id: "",
      });
    }
  }, []);

  const confirmPublishGoal = useCallback(
    async (goal: { x: number; y: number; yaw: number }) => {
      const qz = Math.sin(goal.yaw / 2);
      const qw = Math.cos(goal.yaw / 2);
      lastNavGoalRef.current = goal;
      setPendingGoal(null);

      await clearMoveBaseCostmaps();

      if (navGoalPubRef.current) {
        navGoalPubRef.current.publish({
          header: { frame_id: FIXED_FRAME },
          pose: {
            position: { x: goal.x, y: goal.y, z: 0 },
            orientation: { x: 0, y: 0, z: qz, w: qw },
          },
        });
        onLogRef.current(
          "action",
          `Published 2D Nav Goal to /move_base_simple/goal: X=${goal.x.toFixed(2)}m, Y=${goal.y.toFixed(2)}m, Yaw=${((goal.yaw * 180) / Math.PI).toFixed(1)}°`
        );
      } else {
        onLogRef.current(
          "warn",
          "Rosbridge not connected; cannot publish /move_base_simple/goal."
        );
      }
      draw2D();
    },
    [clearMoveBaseCostmaps, draw2D]
  );

  const clearPlan = useCallback(() => {
    cancelActiveMoveBaseGoal();
    globalPlanRef.current = [];
    lastNavGoalRef.current = null;
    setPendingGoal(null);
    setPlanPoseCount(0);
    threeApiRef.current?.updateGlobalPlan3D([]);
    draw2D();
  }, [cancelActiveMoveBaseGoal, draw2D]);

  const applyPlanResponse = useCallback(
    (plan: NavPathMessage) => {
      const poses = plan.poses ?? [];
      const pathFrame = normalizeFrameId(plan.header?.frame_id || FIXED_FRAME);
      const tree = tfTreeRef.current;
      const tmp = new THREE.Vector3();
      const out: Array<{ x: number; y: number; z: number }> = [];

      for (const ps of poses) {
        const pos = ps.pose?.position;
        if (!pos) continue;
        const poseFrame = normalizeFrameId(ps.header?.frame_id || pathFrame);
        if (tree) {
          tmp.set(pos.x, pos.y, pos.z).applyMatrix4(tree.getWorldMatrix(poseFrame, FIXED_FRAME));
        } else {
          tmp.set(pos.x, pos.y, pos.z);
        }
        out.push({ x: tmp.x, y: tmp.y, z: tmp.z });
      }

      globalPlanRef.current = out;
      setPlanPoseCount(out.length);
      threeApiRef.current?.updateGlobalPlan3D(out);
      draw2D();
      return out.length;
    },
    [draw2D]
  );

  const requestPlanForGoal = useCallback(
    async (rawX: number, rawY: number, yaw: number) => {
      cancelActiveMoveBaseGoal();
      await clearMoveBaseCostmaps();

      const snappedGoal = snapToFreeCell(rawX, rawY);
      const goalX = snappedGoal.wx;
      const goalY = snappedGoal.wy;
      if (snappedGoal.snapped) {
        lastNavGoalRef.current = { x: goalX, y: goalY, yaw };
        onLogRef.current(
          "info",
          `Snapped goal to nearest free cell (${goalX.toFixed(2)}m, ${goalY.toFixed(2)}m) to avoid costmap inflation.`
        );
      }

      let startPose = odomPoseRef.current ?? baseLinkPoseRef.current;
      const tree = tfTreeRef.current;
      if (tree && tree.canTransform("base_link", FIXED_FRAME)) {
        const mat = tree.getWorldMatrix("base_link", FIXED_FRAME);
        const pos = new THREE.Vector3();
        const quat = new THREE.Quaternion();
        const sc = new THREE.Vector3();
        mat.decompose(pos, quat, sc);
        startPose = {
          x: pos.x,
          y: pos.y,
          z: pos.z,
          qx: quat.x,
          qy: quat.y,
          qz: quat.z,
          qw: quat.w,
          yaw: quaternionToYaw(quat.x, quat.y, quat.z, quat.w),
          source: "tf:base_link",
        };
      }

      const rawStartX = startPose ? startPose.x : 0;
      const rawStartY = startPose ? startPose.y : 0;
      const snappedStart = snapToFreeCell(rawStartX, rawStartY);

      const startYaw = startPose ? startPose.yaw : 0;
      const startQz = Math.sin(startYaw / 2);
      const startQw = Math.cos(startYaw / 2);
      const goalQz = Math.sin(yaw / 2);
      const goalQw = Math.cos(yaw / 2);

      const goalMsg: NavPoseStamped = {
        header: { frame_id: FIXED_FRAME },
        pose: {
          position: { x: goalX, y: goalY, z: 0 },
          orientation: { x: 0, y: 0, z: goalQz, w: goalQw },
        },
      };

      const autoStartReq: GetPlanRequest = {
        start: {
          header: { frame_id: "" },
          pose: {
            position: { x: 0, y: 0, z: 0 },
            orientation: { x: 0, y: 0, z: 0, w: 1 },
          },
        },
        goal: goalMsg,
        tolerance: 0.5,
      };

      const explicitStartReq: GetPlanRequest = {
        start: {
          header: { frame_id: FIXED_FRAME },
          pose: {
            position: { x: snappedStart.wx, y: snappedStart.wy, z: 0 },
            orientation: { x: 0, y: 0, z: startQz, w: startQw },
          },
        },
        goal: goalMsg,
        tolerance: 0.5,
      };

      const handleSuccess = (res: GetPlanResponse, serviceName: string) => {
        const count = res?.plan ? applyPlanResponse(res.plan) : 0;
        if (count > 0) {
          onLogRef.current(
            "info",
            `Global plan generated via ${serviceName} (${count} waypoints) on /move_base/GlobalPlanner/plan.`
          );
          if (autoPublishGoalRef.current) {
            void confirmPublishGoal({ x: goalX, y: goalY, yaw });
            return;
          }
        } else {
          onLogRef.current(
            "warn",
            `${serviceName} returned 0 waypoints; inspect /move_base/GlobalPlanner/plan or retry goal.`
          );
        }
        setPendingGoal({ x: goalX, y: goalY, yaw, status: "ready" });
      };

      const primary = makePlanClientRef.current; // /move_base/make_plan
      const fallback = fallbackMakePlanClientRef.current; // /move_base/GlobalPlanner/make_plan

      if (!primary && !fallback) {
        onLogRef.current(
          "warn",
          "Rosbridge not connected; cannot call /move_base/make_plan."
        );
        setPendingGoal({ x: goalX, y: goalY, yaw, status: "ready" });
        return;
      }

      const callExplicitPrimary = () => {
        if (!primary) {
          setPendingGoal({ x: goalX, y: goalY, yaw, status: "ready" });
          return;
        }
        primary.callService(
          explicitStartReq,
          (res) => handleSuccess(res, "/move_base/make_plan"),
          (err) => {
            onLogRef.current(
              "warn",
              `Plan service failed (/move_base/make_plan & /move_base/GlobalPlanner/make_plan): ${err}. Goal staged for manual publish.`
            );
            setPendingGoal({ x: goalX, y: goalY, yaw, status: "ready" });
          },
          15
        );
      };

      const callGlobalPlannerFallback = () => {
        if (!fallback) {
          callExplicitPrimary();
          return;
        }
        fallback.callService(
          explicitStartReq,
          (res) => {
            const count = res?.plan?.poses?.length ?? 0;
            if (count > 0) {
              handleSuccess(res, "/move_base/GlobalPlanner/make_plan");
            } else {
              callExplicitPrimary();
            }
          },
          () => {
            callExplicitPrimary();
          },
          15
        );
      };

      if (primary) {
        primary.callService(
          autoStartReq,
          (res) => {
            const count = res?.plan?.poses?.length ?? 0;
            if (count > 0) {
              handleSuccess(res, "/move_base/make_plan");
            } else {
              callGlobalPlannerFallback();
            }
          },
          () => {
            callGlobalPlannerFallback();
          },
          15
        );
      } else {
        callGlobalPlannerFallback();
      }
    },
    [
      applyPlanResponse,
      cancelActiveMoveBaseGoal,
      clearMoveBaseCostmaps,
      confirmPublishGoal,
      snapToFreeCell,
    ]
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
        lastNavGoalRef.current = { x, y, yaw };
        setPendingGoal({ x, y, yaw, status: "planning" });
        onLogRef.current(
          "action",
          `Planning path via /move_base/GlobalPlanner/plan for goal X=${x.toFixed(2)}m, Y=${y.toFixed(2)}m, Yaw=${((yaw * 180) / Math.PI).toFixed(1)}°...`
        );
        draw2D();
        void requestPlanForGoal(x, y, yaw);
      }
    },
    [draw2D, requestPlanForGoal]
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
              placeholder={DEFAULT_NAV_SCRIPT_PATH}
              className="w-80 bg-transparent font-mono text-xs text-zinc-100 focus:outline-none"
            />
          </label>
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
                title="Click and drag on the 2D map to compute /move_base/GlobalPlanner/plan before publishing goal"
                className={`rounded border px-2 py-0.5 text-[11px] font-medium transition disabled:opacity-40 ${
                  tool2dMode === "nav_goal"
                    ? "border-purple-400 bg-purple-500/20 text-purple-200"
                    : "border-zinc-700 bg-zinc-800 text-zinc-200 hover:bg-zinc-700"
                }`}
              >
                2D Nav Goal
              </button>
              <label
                className="flex cursor-pointer items-center gap-1 text-[11px] text-zinc-300"
                title="Automatically publish /move_base_simple/goal once global plan succeeds"
              >
                <input
                  type="checkbox"
                  checked={autoPublishGoal}
                  onChange={(e) => setAutoPublishGoal(e.target.checked)}
                  className="accent-sky-500"
                />
                Auto-publish
              </label>
              {pendingGoal && (
                <button
                  type="button"
                  disabled={pendingGoal.status === "planning"}
                  onClick={() => void confirmPublishGoal(pendingGoal)}
                  className="rounded border border-emerald-400 bg-emerald-600 px-2.5 py-0.5 text-[11px] font-semibold text-white hover:bg-emerald-500 disabled:opacity-50"
                >
                  {pendingGoal.status === "planning"
                    ? "Planning..."
                    : "Publish Goal"}
                </button>
              )}
              {(planPoseCount > 0 || pendingGoal) && (
                <button
                  type="button"
                  onClick={clearPlan}
                  className="rounded border border-zinc-700 bg-zinc-800 px-2 py-0.5 text-[11px] text-zinc-300 hover:bg-zinc-700"
                >
                  Clear Plan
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
                const rect = canvas.getBoundingClientRect();
                const mx = e.clientX - rect.left;
                const my = e.clientY - rect.top;
                const factor = e.deltaY < 0 ? 1.15 : 1 / 1.15;
                const prev = view2dRef.current;
                const nextScale = Math.max(0.05, Math.min(40, prev.scale * factor));
                const ratio = nextScale / prev.scale;
                view2dRef.current = {
                  scale: nextScale,
                  offsetX: mx - (mx - prev.offsetX) * ratio,
                  offsetY: my - (my - prev.offsetY) * ratio,
                  fitted: true,
                };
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
              /move_base_simple/goal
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

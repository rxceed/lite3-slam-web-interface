"use client";

import { useCallback, useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { Potree } from "potree-core";
import { Ros, Topic } from "roslib";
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

const LOC_TF_FRAMES = ["map", "odom", "base_link", "velodyne"] as const;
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

function buildRobotMarker(): THREE.Group {
  const group = new THREE.Group();

  // Robodog chassis footprint
  const bodyGeo = new THREE.BoxGeometry(0.62, 0.34, 0.24);
  const bodyMat = new THREE.MeshBasicMaterial({
    color: 0x06b6d4,
    transparent: true,
    opacity: 0.85,
  });
  const body = new THREE.Mesh(bodyGeo, bodyMat);
  body.position.z = 0.16;
  group.add(body);

  // Heading cone pointing along +X
  const coneGeo = new THREE.ConeGeometry(0.16, 0.45, 16);
  coneGeo.rotateZ(-Math.PI / 2);
  const coneMat = new THREE.MeshBasicMaterial({ color: 0x34d399 });
  const cone = new THREE.Mesh(coneGeo, coneMat);
  cone.position.set(0.52, 0, 0.18);
  group.add(cone);

  // Ground beacon ring
  const ringGeo = new THREE.RingGeometry(0.45, 0.54, 32);
  const ringMat = new THREE.MeshBasicMaterial({
    color: 0x22d3ee,
    side: THREE.DoubleSide,
  });
  const ring = new THREE.Mesh(ringGeo, ringMat);
  ring.position.z = 0.02;
  group.add(ring);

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
  const [robotPose, setRobotPose] = useState<RobotPose | null>(null);
  const [gridmapTopic, setGridmapTopic] = useState<string>("/map");
  const [show2dScan, setShow2dScan] = useState(true);
  const [tool2dMode, setTool2dMode] = useState<Tool2DMode>("pan");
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

  const robotPoseRef = useRef<RobotPose | null>(null);
  const trailRef = useRef<Array<{ x: number; y: number; z: number }>>([]);
  const scan2dPointsRef = useRef<Float32Array>(new Float32Array(0));
  const lastEstimatedPoseRef = useRef<{ x: number; y: number; yaw: number } | null>(null);
  const lastNavGoalRef = useRef<{ x: number; y: number; yaw: number } | null>(null);

  const initialPosePubRef = useRef<Topic | null>(null);
  const navGoalPubRef = useRef<Topic | null>(null);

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

  const threeApiRef = useRef<{
    resetCamera: () => void;
    syncVisibility: () => void;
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

      if (robotPoseRef.current) {
        ctx.fillStyle = "#22d3ee";
        ctx.fillText(
          `Robot pose (${robotPoseRef.current.source}): X=${robotPoseRef.current.x.toFixed(2)} Y=${robotPoseRef.current.y.toFixed(2)}`,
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

    // Draw Robot Marker in crisp screen coordinates on top of the 2D map
    const pose = robotPoseRef.current;
    if (pose) {
      const { px, py } = worldToMapPixel(pose.x, pose.y, info);
      const sx = offsetX + px * scale;
      const sy = offsetY + py * scale;
      const heading = -(pose.yaw - info.originYaw);

      ctx.save();
      ctx.translate(sx, sy);

      // Outer localization halo
      ctx.beginPath();
      ctx.arc(0, 0, 12, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(34, 211, 238, 0.2)";
      ctx.fill();
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = "#22d3ee";
      ctx.stroke();

      // Directional heading wedge
      ctx.rotate(heading);
      ctx.beginPath();
      ctx.moveTo(14, 0);
      ctx.lineTo(-7, -7);
      ctx.lineTo(-3, 0);
      ctx.lineTo(-7, 7);
      ctx.closePath();
      ctx.fillStyle = "#34d399";
      ctx.fill();
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = "#064e3b";
      ctx.stroke();

      ctx.restore();
    }
  }, [gridmapTopic, worldToMapPixel]);

  const center2DOnRobot = useCallback(() => {
    const canvas = canvas2dRef.current;
    const info = mapInfoRef.current;
    const pose = robotPoseRef.current;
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

    // Robot 3D Marker & Trajectory Trail
    const robotMarker = buildRobotMarker();
    robotMarker.visible = false;
    scene.add(robotMarker);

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
    threeApiRef.current = { resetCamera, syncVisibility };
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

    let lastOdomAt = 0;
    let lastUiUpdateAt = 0;
    let last2dRedrawAt = 0;

    const recordPose = (nextPose: RobotPose) => {
      robotPoseRef.current = nextPose;
      robotMarker.visible = true;
      robotMarker.position.set(nextPose.x, nextPose.y, nextPose.z);
      robotMarker.quaternion.set(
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
      if (now - lastUiUpdateAt > 120) {
        lastUiUpdateAt = now;
        setRobotPose(nextPose);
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

      // Fallback pose from TF if /odom hasn't arrived in the last 1.5s
      if (performance.now() - lastOdomAt > 1500) {
        const baseState =
          tfStates.find((s) => s.frameId === "base_link" && s.parentId !== null) ??
          tfStates.find((s) => s.frameId === "velodyne" && s.parentId !== null);
        if (baseState) {
          const q = new THREE.Quaternion().setFromRotationMatrix(baseState.matrix);
          recordPose({
            x: baseState.position.x,
            y: baseState.position.y,
            z: baseState.position.z,
            qx: q.x,
            qy: q.y,
            qz: q.z,
            qw: q.w,
            yaw: quaternionToYaw(q.x, q.y, q.z, q.w),
            source: `tf:${baseState.frameId}`,
          });
        }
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
        const frameMat = tfTree.getWorldMatrix(frameId, FIXED_FRAME);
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

        lastOdomAt = performance.now();
        recordPose({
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
      } else {
        lastNavGoalRef.current = { x, y, yaw };
        if (navGoalPubRef.current) {
          navGoalPubRef.current.publish({
            header: { frame_id: FIXED_FRAME },
            pose: {
              position: { x, y, z: 0 },
              orientation: { x: 0, y: 0, z: qz, w: qw },
            },
          });
          onLogRef.current(
            "action",
            `Published 2D Nav Goal to /move_base_simple/goal: X=${x.toFixed(2)}m, Y=${y.toFixed(2)}m, Yaw=${((yaw * 180) / Math.PI).toFixed(1)}°`
          );
        } else {
          onLogRef.current(
            "warn",
            "Rosbridge not connected; cannot publish /move_base_simple/goal."
          );
        }
      }
      draw2D();
    },
    [draw2D]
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

        <div className="flex items-center gap-2 font-mono text-[11px]">
          {robotPose ? (
            <span className="rounded border border-cyan-500/40 bg-cyan-500/15 px-2.5 py-1 text-cyan-200">
              Pose ({robotPose.source}): X={robotPose.x.toFixed(2)}m, Y=
              {robotPose.y.toFixed(2)}m, Z={robotPose.z.toFixed(2)}m, Yaw=
              {((robotPose.yaw * 180) / Math.PI).toFixed(1)}°
            </span>
          ) : (
            <span className="rounded border border-zinc-700 bg-zinc-950 px-2.5 py-1 text-zinc-400">
              Waiting for robot pose (/odom or TF)...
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
                title="Click and drag on the 2D map to publish /move_base_simple/goal"
                className={`rounded border px-2 py-0.5 text-[11px] font-medium transition disabled:opacity-40 ${
                  tool2dMode === "nav_goal"
                    ? "border-purple-400 bg-purple-500/20 text-purple-200"
                    : "border-zinc-700 bg-zinc-800 text-zinc-200 hover:bg-zinc-700"
                }`}
              >
                2D Nav Goal
              </button>
              <button
                type="button"
                disabled={!robotPose || !mapInfo}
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
              Robot Pose
            </span>
            <span className="flex items-center gap-1">
              <span className="inline-block h-2 w-2 rounded-full bg-amber-400" />
              /initialpose
            </span>
            <span className="flex items-center gap-1">
              <span className="inline-block h-2 w-2 rounded-full bg-purple-400" />
              /move_base_simple/goal
            </span>
          </div>
        </div>
      </div>
    </div>
  );
}

"use client";

import { useEffect, useRef } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { Potree, type PointCloudOctree } from "potree-core";
import { Ros, Topic } from "roslib";
import { parsePointCloud2, type RosPointCloud2Message } from "@/lib/pointCloudParser";
import {
  BACKGROUND_COLOR,
  FIXED_FRAME,
  GRID_CONFIG,
  INITIAL_VIEW,
  MARKER_NAMESPACES,
  MARKER_TOPIC,
  POINTCLOUD_TOPICS,
  TF_FRAMES,
  type DisplayState,
  type LogEntry,
} from "@/lib/rvizConfig";
import { TFTree, normalizeFrameId, type RosTFMessage } from "@/lib/tfTree";

interface RosVector3 {
  x: number;
  y: number;
  z: number;
}

interface RosColorRGBA {
  r: number;
  g: number;
  b: number;
  a: number;
}

interface RosMarker {
  header?: { frame_id?: string };
  ns: string;
  id: number;
  type: number;
  action: number;
  pose: {
    position: RosVector3;
    orientation: { x: number; y: number; z: number; w: number };
  };
  scale: RosVector3;
  color: RosColorRGBA;
  points?: RosVector3[];
  colors?: RosColorRGBA[];
}

interface RosMarkerArray {
  markers: RosMarker[];
}

export interface PotreeLoadRequest {
  url: string;
  seq: number;
}

export interface LoadedPotreeCloud {
  id: string;
  name: string;
  visible: boolean;
}

interface SlamViewerProps {
  rosbridgeUrl: string;
  displayState: DisplayState;
  resetCameraSeq: number;
  potreeLoadRequest: PotreeLoadRequest | null;
  potreeVisibility: Record<string, boolean>;
  onRosStatusChange: (status: "connecting" | "connected" | "disconnected" | "error") => void;
  onPointCountsChange: (counts: Record<string, number>) => void;
  onPotreeLoaded: (cloud: LoadedPotreeCloud) => void;
  onLog: (level: LogEntry["level"], message: string) => void;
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

function buildMarkerObject(marker: RosMarker): THREE.Object3D | null {
  const c = marker.color ?? { r: 1, g: 1, b: 1, a: 1 };
  const color = new THREE.Color(c.r, c.g, c.b);
  const opacity = c.a > 0 ? c.a : 1;
  const transparent = opacity < 0.99;

  switch (marker.type) {
    case 1: {
      // CUBE
      const geo = new THREE.BoxGeometry(
        Math.max(0.01, marker.scale.x),
        Math.max(0.01, marker.scale.y),
        Math.max(0.01, marker.scale.z)
      );
      const mat = new THREE.MeshBasicMaterial({ color, opacity, transparent });
      return new THREE.Mesh(geo, mat);
    }
    case 2: {
      // SPHERE
      const geo = new THREE.SphereGeometry(0.5, 12, 10);
      geo.scale(
        Math.max(0.01, marker.scale.x),
        Math.max(0.01, marker.scale.y),
        Math.max(0.01, marker.scale.z)
      );
      const mat = new THREE.MeshBasicMaterial({ color, opacity, transparent });
      return new THREE.Mesh(geo, mat);
    }
    case 3: {
      // CYLINDER
      const geo = new THREE.CylinderGeometry(0.5, 0.5, 1, 16);
      geo.rotateX(Math.PI / 2);
      geo.scale(
        Math.max(0.01, marker.scale.x),
        Math.max(0.01, marker.scale.y),
        Math.max(0.01, marker.scale.z)
      );
      const mat = new THREE.MeshBasicMaterial({ color, opacity, transparent, wireframe: opacity < 0.5 });
      return new THREE.Mesh(geo, mat);
    }
    case 4:
    case 5: {
      // LINE_STRIP (4) or LINE_LIST (5)
      const pts = marker.points ?? [];
      if (pts.length < 2) return null;
      const positions = new Float32Array(pts.length * 3);
      const colors = new Float32Array(pts.length * 3);
      const hasVertexColors = marker.colors && marker.colors.length === pts.length;
      for (let i = 0; i < pts.length; i++) {
        positions[i * 3] = pts[i].x;
        positions[i * 3 + 1] = pts[i].y;
        positions[i * 3 + 2] = pts[i].z;
        const vc = hasVertexColors ? marker.colors![i] : c;
        colors[i * 3] = vc.r;
        colors[i * 3 + 1] = vc.g;
        colors[i * 3 + 2] = vc.b;
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
      geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      const mat = new THREE.LineBasicMaterial({
        vertexColors: true,
        opacity,
        transparent,
      });
      return marker.type === 4 ? new THREE.Line(geo, mat) : new THREE.LineSegments(geo, mat);
    }
    case 6:
    case 7:
    case 8: {
      // CUBE_LIST (6), SPHERE_LIST (7), POINTS (8)
      const pts = marker.points ?? [];
      if (pts.length === 0) return null;
      const positions = new Float32Array(pts.length * 3);
      const colors = new Float32Array(pts.length * 3);
      const hasVertexColors = marker.colors && marker.colors.length === pts.length;
      for (let i = 0; i < pts.length; i++) {
        positions[i * 3] = pts[i].x;
        positions[i * 3 + 1] = pts[i].y;
        positions[i * 3 + 2] = pts[i].z;
        const vc = hasVertexColors ? marker.colors![i] : c;
        colors[i * 3] = vc.r;
        colors[i * 3 + 1] = vc.g;
        colors[i * 3 + 2] = vc.b;
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
      geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
      const mat = new THREE.PointsMaterial({
        size: marker.type === 8 ? Math.max(3, (marker.scale?.x || 0.1) * 40) : 6,
        sizeAttenuation: false,
        vertexColors: true,
        opacity,
        transparent,
      });
      return new THREE.Points(geo, mat);
    }
    case 0: {
      // ARROW
      const len = Math.max(0.1, marker.scale.x || 1);
      return new THREE.ArrowHelper(
        new THREE.Vector3(1, 0, 0),
        new THREE.Vector3(0, 0, 0),
        len,
        color.getHex()
      );
    }
    default:
      return null;
  }
}

export function SlamViewer({
  rosbridgeUrl,
  displayState,
  resetCameraSeq,
  potreeLoadRequest,
  potreeVisibility,
  onRosStatusChange,
  onPointCountsChange,
  onPotreeLoaded,
  onLog,
}: SlamViewerProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const displayStateRef = useRef<DisplayState>(displayState);
  const potreeVisibilityRef = useRef<Record<string, boolean>>(potreeVisibility);

  const callbacksRef = useRef({
    onRosStatusChange,
    onPointCountsChange,
    onPotreeLoaded,
    onLog,
  });

  useEffect(() => {
    displayStateRef.current = displayState;
    potreeVisibilityRef.current = potreeVisibility;
  }, [displayState, potreeVisibility]);

  useEffect(() => {
    callbacksRef.current = {
      onRosStatusChange,
      onPointCountsChange,
      onPotreeLoaded,
      onLog,
    };
  }, [onRosStatusChange, onPointCountsChange, onPotreeLoaded, onLog]);

  const sceneApiRef = useRef<{
    resetCamera: () => void;
    loadPotree: (url: string) => void;
    syncVisibility: (state: DisplayState, pVis: Record<string, boolean>) => void;
  } | null>(null);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(BACKGROUND_COLOR);

    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);

    const camera = new THREE.PerspectiveCamera(50, width / height, 0.01, 2000);
    camera.up.set(0, 0, 1);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(width, height);
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;

    const resetCamera = () => {
      const { distance, pitch, yaw, focalPoint } = INITIAL_VIEW;
      const fx = focalPoint[0];
      const fy = focalPoint[1];
      const fz = focalPoint[2];
      camera.position.set(
        fx + distance * Math.cos(pitch) * Math.cos(yaw),
        fy + distance * Math.cos(pitch) * Math.sin(yaw),
        fz + distance * Math.sin(pitch)
      );
      controls.target.set(fx, fy, fz);
      controls.update();
    };
    resetCamera();

    // Lighting for shaded markers
    scene.add(new THREE.AmbientLight(0xffffff, 0.8));
    const dirLight = new THREE.DirectionalLight(0xffffff, 0.6);
    dirLight.position.set(15, 20, 30);
    scene.add(dirLight);

    // XY Grid matching .rviz (50 cells * 10m = 500m)
    const gridSize = GRID_CONFIG.cellSize * GRID_CONFIG.planeCellCount;
    const gridHelper = new THREE.GridHelper(
      gridSize,
      GRID_CONFIG.planeCellCount,
      GRID_CONFIG.color,
      GRID_CONFIG.color
    );
    gridHelper.rotation.x = Math.PI / 2;
    const gridMat = gridHelper.material as THREE.Material;
    gridMat.transparent = true;
    gridMat.opacity = GRID_CONFIG.alpha;
    scene.add(gridHelper);

    // TF Group
    const tfGroup = new THREE.Group();
    scene.add(tfGroup);
    const tfTree = new TFTree();
    const tfVisuals = new Map<
      string,
      {
        axes: THREE.AxesHelper;
        label: THREE.Sprite;
        arrowLine: THREE.Line;
      }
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

    for (const frame of TF_FRAMES) {
      ensureTfVisual(frame);
    }

    // PointCloud2 Objects
    const pcObjects = new Map<string, { points: THREE.Points; frameId: string; count: number }>();
    const countsSnapshot: Record<string, number> = {};

    for (const cfg of POINTCLOUD_TOPICS) {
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
      pcObjects.set(cfg.topic, { points, frameId: FIXED_FRAME, count: 0 });
      countsSnapshot[cfg.topic] = 0;
    }

    // MarkerArray Groups
    const markersRoot = new THREE.Group();
    scene.add(markersRoot);
    const markerNamespaceGroups = new Map<string, THREE.Group>();
    for (const ns of MARKER_NAMESPACES) {
      const g = new THREE.Group();
      markersRoot.add(g);
      markerNamespaceGroups.set(ns, g);
    }
    const markerItems = new Map<
      string,
      { obj: THREE.Object3D; ns: string; frameId: string; localMatrix: THREE.Matrix4 }
    >();

    // Potree Instance
    const potree = new Potree();
    const potreeClouds = new Map<string, { pco: PointCloudOctree; visible: boolean }>();

    const loadPotree = (rawUrl: string) => {
      const trimmed = rawUrl.trim();
      if (!trimmed) return;

      const lastSlash = trimmed.lastIndexOf("/");
      const fileName = lastSlash >= 0 ? trimmed.slice(lastSlash + 1) : trimmed;
      const baseUrl = lastSlash >= 0 ? trimmed.slice(0, lastSlash + 1) : "/";

      callbacksRef.current.onLog("info", `Loading Potree cloud: ${trimmed}`);
      potree
        .loadPointCloud(fileName || "cloud.js", baseUrl)
        .then((pco) => {
          const id = `${trimmed}-${Date.now()}`;
          scene.add(pco);
          potreeClouds.set(id, { pco, visible: true });
          callbacksRef.current.onPotreeLoaded({
            id,
            name: fileName || trimmed,
            visible: true,
          });
          callbacksRef.current.onLog("info", `Potree cloud loaded: ${trimmed}`);
        })
        .catch((err: unknown) => {
          const msg = err instanceof Error ? err.message : String(err);
          callbacksRef.current.onLog("error", `Failed to load Potree cloud: ${msg}`);
        });
    };

    const syncVisibility = (state: DisplayState, pVis: Record<string, boolean>) => {
      gridHelper.visible = state.grid;
      tfGroup.visible = state.tf.enabled;

      for (const [frameId, visual] of tfVisuals.entries()) {
        const frameEnabled = state.tf.frames[frameId] ?? true;
        visual.axes.visible = state.tf.enabled && frameEnabled && state.tf.showAxes;
        visual.label.visible = state.tf.enabled && frameEnabled && state.tf.showNames;
        visual.arrowLine.visible =
          state.tf.enabled && frameEnabled && state.tf.showArrows && frameId !== FIXED_FRAME;
      }

      for (const [topicName, entry] of pcObjects.entries()) {
        entry.points.visible = state.pointClouds[topicName] ?? true;
      }

      markersRoot.visible = state.markers.enabled;
      for (const [ns, group] of markerNamespaceGroups.entries()) {
        group.visible = state.markers.enabled && (state.markers.namespaces[ns] ?? true);
      }

      for (const [id, entry] of potreeClouds.entries()) {
        const vis = pVis[id] ?? true;
        entry.visible = vis;
        entry.pco.visible = vis;
      }
    };

    sceneApiRef.current = { resetCamera, loadPotree, syncVisibility };
    syncVisibility(displayStateRef.current, potreeVisibilityRef.current);

    // ResizeObserver
    const resizeObserver = new ResizeObserver((entries) => {
      const entry = entries[0];
      if (!entry) return;
      const w = Math.max(1, entry.contentRect.width);
      const h = Math.max(1, entry.contentRect.height);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    });
    resizeObserver.observe(container);

    // Animation loop
    let animId = 0;
    const renderLoop = () => {
      animId = requestAnimationFrame(renderLoop);

      // Update TF transforms
      const tfStates = tfTree.getFrameStates(TF_FRAMES, FIXED_FRAME);
      for (const st of tfStates) {
        const visual = ensureTfVisual(st.frameId);
        visual.axes.position.copy(st.position);
        visual.axes.quaternion.setFromRotationMatrix(st.matrix);
        visual.label.position.set(st.position.x, st.position.y, st.position.z + 0.65);

        if (st.parentPosition && st.frameId !== FIXED_FRAME) {
          const posAttr = visual.arrowLine.geometry.getAttribute("position") as THREE.BufferAttribute;
          posAttr.setXYZ(0, st.parentPosition.x, st.parentPosition.y, st.parentPosition.z);
          posAttr.setXYZ(1, st.position.x, st.position.y, st.position.z);
          posAttr.needsUpdate = true;
          visual.arrowLine.visible =
            displayStateRef.current.tf.enabled &&
            (displayStateRef.current.tf.frames[st.frameId] ?? true) &&
            displayStateRef.current.tf.showArrows;
        } else {
          visual.arrowLine.visible = false;
        }
      }

      // Update PointCloud2 transforms against TF tree
      for (const entry of pcObjects.values()) {
        entry.points.matrix.copy(tfTree.getWorldMatrix(entry.frameId, FIXED_FRAME));
        entry.points.matrixWorldNeedsUpdate = true;
      }

      // Update Marker transforms against TF tree
      for (const item of markerItems.values()) {
        const frameMat = tfTree.getWorldMatrix(item.frameId, FIXED_FRAME);
        item.obj.matrix.multiplyMatrices(frameMat, item.localMatrix);
        item.obj.matrixWorldNeedsUpdate = true;
      }

      // Update Potree octree clouds
      if (potreeClouds.size > 0) {
        const activeClouds = Array.from(potreeClouds.values())
          .filter((c) => c.visible)
          .map((c) => c.pco);
        if (activeClouds.length > 0) {
          potree.updatePointClouds(activeClouds, camera, renderer);
        }
      }

      controls.update();
      renderer.render(scene, camera);
    };
    animId = requestAnimationFrame(renderLoop);

    // Connect roslibjs
    callbacksRef.current.onRosStatusChange("connecting");
    callbacksRef.current.onLog("info", `Connecting to rosbridge at ${rosbridgeUrl}...`);
    const ros = new Ros({ url: rosbridgeUrl });
    const subscriptions: Topic[] = [];

    const setupSubscriptions = () => {
      const handleTf = (msg: RosTFMessage) => {
        tfTree.updateFromTFMessage(msg);
      };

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

      for (const cfg of POINTCLOUD_TOPICS) {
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

          entry.frameId = normalizeFrameId(msg.header?.frame_id || FIXED_FRAME);
          entry.count = parsed.count;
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
          callbacksRef.current.onPointCountsChange({ ...countsSnapshot });
        });
        subscriptions.push(pcTopic as unknown as Topic);
      }

      const markerTopic = new Topic<RosMarkerArray>({
        ros,
        name: MARKER_TOPIC,
        messageType: "visualization_msgs/MarkerArray",
        queue_length: 100,
      });
      markerTopic.subscribe((msg) => {
        if (!msg?.markers) return;
        for (const marker of msg.markers) {
          const ns = marker.ns || "default";
          const key = `${ns}:${marker.id}`;

          if (marker.action === 3) {
            for (const [k, existing] of markerItems.entries()) {
              existing.obj.parent?.remove(existing.obj);
              disposeObject3D(existing.obj);
              markerItems.delete(k);
            }
            continue;
          }

          const existing = markerItems.get(key);
          if (existing) {
            existing.obj.parent?.remove(existing.obj);
            disposeObject3D(existing.obj);
            markerItems.delete(key);
          }

          if (marker.action === 2) continue;

          const obj = buildMarkerObject(marker);
          if (!obj) continue;

          let nsGroup = markerNamespaceGroups.get(ns);
          if (!nsGroup) {
            nsGroup = new THREE.Group();
            nsGroup.visible = displayStateRef.current.markers.namespaces[ns] ?? true;
            markersRoot.add(nsGroup);
            markerNamespaceGroups.set(ns, nsGroup);
          }

          obj.matrixAutoUpdate = false;
          const pos = marker.pose?.position ?? { x: 0, y: 0, z: 0 };
          const ori = marker.pose?.orientation ?? { x: 0, y: 0, z: 0, w: 1 };
          const localMatrix = new THREE.Matrix4().compose(
            new THREE.Vector3(pos.x, pos.y, pos.z),
            new THREE.Quaternion(ori.x, ori.y, ori.z, ori.w).normalize(),
            new THREE.Vector3(1, 1, 1)
          );

          nsGroup.add(obj);
          markerItems.set(key, {
            obj,
            ns,
            frameId: normalizeFrameId(marker.header?.frame_id || FIXED_FRAME),
            localMatrix,
          });
        }
      });
      subscriptions.push(markerTopic as unknown as Topic);
    };

    ros.on("connection", () => {
      callbacksRef.current.onRosStatusChange("connected");
      callbacksRef.current.onLog("info", `Connected to rosbridge (${rosbridgeUrl}).`);
      setupSubscriptions();
    });

    ros.on("error", () => {
      callbacksRef.current.onRosStatusChange("error");
      callbacksRef.current.onLog("error", `Rosbridge connection error (${rosbridgeUrl}).`);
    });

    ros.on("close", () => {
      callbacksRef.current.onRosStatusChange("disconnected");
      callbacksRef.current.onLog("warn", "Disconnected from rosbridge.");
    });

    return () => {
      cancelAnimationFrame(animId);
      resizeObserver.disconnect();
      sceneApiRef.current = null;

      for (const topic of subscriptions) {
        try {
          topic.unsubscribe();
        } catch {
          // ignore cleanup errors
        }
      }
      try {
        ros.close();
      } catch {
        // ignore close errors
      }

      controls.dispose();
      disposeObject3D(scene);
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, [rosbridgeUrl]);

  useEffect(() => {
    sceneApiRef.current?.syncVisibility(displayState, potreeVisibility);
  }, [displayState, potreeVisibility]);

  useEffect(() => {
    if (resetCameraSeq > 0) {
      sceneApiRef.current?.resetCamera();
    }
  }, [resetCameraSeq]);

  useEffect(() => {
    if (potreeLoadRequest && potreeLoadRequest.seq > 0) {
      sceneApiRef.current?.loadPotree(potreeLoadRequest.url);
    }
  }, [potreeLoadRequest]);

  return (
    <div
      ref={containerRef}
      className="relative h-full w-full overflow-hidden bg-[#303030]"
    />
  );
}

"use client";

import { useEffect, useRef } from "react";
import * as THREE from "three";
import { Potree, type PointCloudOctree } from "potree-core";
import { Topic, type Ros } from "roslib";
import { parsePointCloud2, type RosPointCloud2Message } from "@/lib/pointCloudParser";
import {
  FIXED_FRAME,
  MARKER_NAMESPACES,
  MARKER_TOPIC,
  POINTCLOUD_TOPICS,
  TF_FRAMES,
  type DisplayState,
  type LogEntry,
} from "@/lib/rvizConfig";
import {
  createTfVisualManager,
  createZUpViewport,
  disposeObject3D,
} from "@/lib/threeScene";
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
  ros: Ros | null;
  displayState: DisplayState;
  resetCameraSeq: number;
  potreeLoadRequest: PotreeLoadRequest | null;
  potreeVisibility: Record<string, boolean>;
  onPointCountsChange: (counts: Record<string, number>) => void;
  onPotreeLoaded: (cloud: LoadedPotreeCloud) => void;
  onLog: (level: LogEntry["level"], message: string) => void;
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
  ros,
  displayState,
  resetCameraSeq,
  potreeLoadRequest,
  potreeVisibility,
  onPointCountsChange,
  onPotreeLoaded,
  onLog,
}: SlamViewerProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const displayStateRef = useRef<DisplayState>(displayState);
  const potreeVisibilityRef = useRef<Record<string, boolean>>(potreeVisibility);

  const callbacksRef = useRef({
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
      onPointCountsChange,
      onPotreeLoaded,
      onLog,
    };
  }, [onPointCountsChange, onPotreeLoaded, onLog]);

  const sceneApiRef = useRef<{
    resetCamera: () => void;
    loadPotree: (url: string) => void;
    syncVisibility: (state: DisplayState, pVis: Record<string, boolean>) => void;
  } | null>(null);

  const sceneDataRef = useRef<{
    tfTree: TFTree;
    pcObjects: Map<string, { points: THREE.Points; frameId: string; count: number }>;
    markersRoot: THREE.Group;
    markerNamespaceGroups: Map<string, THREE.Group>;
    markerItems: Map<
      string,
      { obj: THREE.Object3D; ns: string; frameId: string; localMatrix: THREE.Matrix4 }
    >;
    countsSnapshot: Record<string, number>;
  } | null>(null);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const viewport = createZUpViewport(container, { ambientIntensity: 0.8 });
    const { scene, camera, renderer, controls, gridHelper, resetOrbitView } =
      viewport;
    resetOrbitView();

    const dirLight = new THREE.DirectionalLight(0xffffff, 0.6);
    dirLight.position.set(15, 20, 30);
    scene.add(dirLight);

    const tfTree = new TFTree();
    const { tfGroup, tfVisuals, updateTfVisuals } = createTfVisualManager(
      scene,
      TF_FRAMES
    );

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

    sceneDataRef.current = {
      tfTree,
      pcObjects,
      markersRoot,
      markerNamespaceGroups,
      markerItems,
      countsSnapshot,
    };

    // Potree Instance
    const potree = new Potree();
    const potreeClouds = new Map<string, { pco: PointCloudOctree; visible: boolean }>();

    const loadPotree = (rawUrl: string) => {
      const trimmed = rawUrl.trim();
      if (!trimmed) return;

      let validUrl = /^(?!\/\/)\//.test(trimmed);
      if (!validUrl) {
        try {
          const parsed = new URL(trimmed);
          validUrl = parsed.protocol === "http:" || parsed.protocol === "https:";
        } catch {
          validUrl = false;
        }
      }
      if (!validUrl) {
        callbacksRef.current.onLog(
          "error",
          "Invalid Potree cloud URL (must be a relative /path or http(s):// URL)."
        );
        return;
      }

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
      if (gridHelper) gridHelper.visible = state.grid;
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

    sceneApiRef.current = { resetCamera: resetOrbitView, loadPotree, syncVisibility };
    syncVisibility(displayStateRef.current, potreeVisibilityRef.current);

    let animId = 0;
    const renderLoop = () => {
      animId = requestAnimationFrame(renderLoop);

      const tfStates = tfTree.getFrameStates(TF_FRAMES, FIXED_FRAME);
      updateTfVisuals(tfStates, FIXED_FRAME, {
        enabled: displayStateRef.current.tf.enabled,
        showArrows: displayStateRef.current.tf.showArrows,
        isFrameEnabled: (id) => displayStateRef.current.tf.frames[id] ?? true,
      });

      for (const entry of pcObjects.values()) {
        entry.points.matrix.copy(tfTree.getWorldMatrix(entry.frameId, FIXED_FRAME));
        entry.points.matrixWorldNeedsUpdate = true;
      }

      for (const item of markerItems.values()) {
        const frameMat = tfTree.getWorldMatrix(item.frameId, FIXED_FRAME);
        item.obj.matrix.multiplyMatrices(frameMat, item.localMatrix);
        item.obj.matrixWorldNeedsUpdate = true;
      }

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

    return () => {
      cancelAnimationFrame(animId);
      sceneApiRef.current = null;
      sceneDataRef.current = null;
      viewport.dispose();
    };
  }, []);

  useEffect(() => {
    const data = sceneDataRef.current;
    if (!ros || !data) return;

    const {
      tfTree,
      pcObjects,
      markersRoot,
      markerNamespaceGroups,
      markerItems,
      countsSnapshot,
    } = data;
    const subscriptions: Topic[] = [];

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

    return () => {
      for (const topic of subscriptions) {
        try {
          topic.unsubscribe();
        } catch {
          // ignore cleanup errors
        }
      }
    };
  }, [ros]);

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

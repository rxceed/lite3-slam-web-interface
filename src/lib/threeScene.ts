import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { BACKGROUND_COLOR, GRID_CONFIG, INITIAL_VIEW } from "./rvizConfig";
import type { FrameState } from "./tfTree";

export function createTextSprite(text: string): THREE.Sprite {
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

export function disposeObject3D(obj: THREE.Object3D): void {
  obj.traverse((child) => {
    const mesh = child as THREE.Mesh;
    if (mesh.geometry) {
      mesh.geometry.dispose();
    }
    if (mesh.material) {
      const materials = Array.isArray(mesh.material)
        ? mesh.material
        : [mesh.material];
      for (const mat of materials) {
        const spriteMat = mat as THREE.SpriteMaterial;
        if (spriteMat.map) spriteMat.map.dispose();
        mat.dispose();
      }
    }
  });
}

export function createZUpViewport(
  container: HTMLElement,
  options?: {
    far?: number;
    ambientIntensity?: number;
    withGrid?: boolean;
  }
) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(BACKGROUND_COLOR);

  const width = Math.max(1, container.clientWidth);
  const height = Math.max(1, container.clientHeight);

  const camera = new THREE.PerspectiveCamera(
    50,
    width / height,
    0.01,
    options?.far ?? 2000
  );
  camera.up.set(0, 0, 1);

  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(width, height);
  container.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;

  if (options?.ambientIntensity !== undefined) {
    scene.add(new THREE.AmbientLight(0xffffff, options.ambientIntensity));
  }

  let gridHelper: THREE.GridHelper | null = null;
  if (options?.withGrid ?? true) {
    gridHelper = new THREE.GridHelper(
      GRID_CONFIG.cellSize * GRID_CONFIG.planeCellCount,
      GRID_CONFIG.planeCellCount,
      GRID_CONFIG.color,
      GRID_CONFIG.color
    );
    gridHelper.rotation.x = Math.PI / 2;
    const gridMat = gridHelper.material as THREE.Material;
    gridMat.transparent = true;
    gridMat.opacity = GRID_CONFIG.alpha;
    scene.add(gridHelper);
  }

  const resetOrbitView = () => {
    const { distance, pitch, yaw, focalPoint } = INITIAL_VIEW;
    const [fx, fy, fz] = focalPoint;
    camera.position.set(
      fx + distance * Math.cos(pitch) * Math.cos(yaw),
      fy + distance * Math.cos(pitch) * Math.sin(yaw),
      fz + distance * Math.sin(pitch)
    );
    controls.target.set(fx, fy, fz);
    controls.update();
  };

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

  const dispose = () => {
    resizeObserver.disconnect();
    controls.dispose();
    disposeObject3D(scene);
    renderer.dispose();
    if (renderer.domElement.parentNode === container) {
      container.removeChild(renderer.domElement);
    }
  };

  return {
    scene,
    camera,
    renderer,
    controls,
    gridHelper,
    resetOrbitView,
    dispose,
  };
}

export interface TfVisual {
  axes: THREE.AxesHelper;
  label: THREE.Sprite;
  arrowLine: THREE.Line;
}

export function createTfVisualManager(
  scene: THREE.Scene,
  initialFrames: readonly string[]
) {
  const tfGroup = new THREE.Group();
  scene.add(tfGroup);
  const tfVisuals = new Map<string, TfVisual>();

  const ensureTfVisual = (frameId: string): TfVisual => {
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

  for (const frame of initialFrames) {
    ensureTfVisual(frame);
  }

  const updateTfVisuals = (
    tfStates: FrameState[],
    fixedFrame: string,
    opts: {
      enabled: boolean;
      showArrows: boolean;
      isFrameEnabled?: (frameId: string) => boolean;
    }
  ) => {
    for (const st of tfStates) {
      const visual = ensureTfVisual(st.frameId);
      visual.axes.position.copy(st.position);
      visual.axes.quaternion.setFromRotationMatrix(st.matrix);
      visual.label.position.set(
        st.position.x,
        st.position.y,
        st.position.z + 0.65
      );

      if (st.parentPosition && st.frameId !== fixedFrame) {
        const posAttr = visual.arrowLine.geometry.getAttribute(
          "position"
        ) as THREE.BufferAttribute;
        posAttr.setXYZ(
          0,
          st.parentPosition.x,
          st.parentPosition.y,
          st.parentPosition.z
        );
        posAttr.setXYZ(1, st.position.x, st.position.y, st.position.z);
        posAttr.needsUpdate = true;
        const frameEnabled = opts.isFrameEnabled
          ? opts.isFrameEnabled(st.frameId)
          : true;
        visual.arrowLine.visible = opts.enabled && frameEnabled && opts.showArrows;
      } else {
        visual.arrowLine.visible = false;
      }
    }
  };

  return { tfGroup, tfVisuals, ensureTfVisual, updateTfVisuals };
}

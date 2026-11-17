import * as THREE from "three";

export interface RosTransformStamped {
  header: {
    frame_id: string;
  };
  child_frame_id: string;
  transform: {
    translation: { x: number; y: number; z: number };
    rotation: { x: number; y: number; z: number; w: number };
  };
}

export interface RosTFMessage {
  transforms: RosTransformStamped[];
}

export interface FrameState {
  frameId: string;
  parentId: string | null;
  matrix: THREE.Matrix4;
  position: THREE.Vector3;
  parentPosition: THREE.Vector3 | null;
}

interface StoredEdge {
  parent: string;
  localMatrix: THREE.Matrix4;
}

export function normalizeFrameId(frameId: string): string {
  return frameId.replace(/^\/+/, "");
}

export class TFTree {
  private edges = new Map<string, StoredEdge>();

  updateFromTFMessage(msg: RosTFMessage): void {
    if (!msg?.transforms) return;
    for (const tf of msg.transforms) {
      const parent = normalizeFrameId(tf.header?.frame_id ?? "");
      const child = normalizeFrameId(tf.child_frame_id ?? "");
      if (!parent || !child) continue;

      const t = tf.transform.translation;
      const r = tf.transform.rotation;
      const localMatrix = new THREE.Matrix4().compose(
        new THREE.Vector3(t.x, t.y, t.z),
        new THREE.Quaternion(r.x, r.y, r.z, r.w).normalize(),
        new THREE.Vector3(1, 1, 1)
      );

      this.edges.set(child, { parent, localMatrix });
    }
  }

  getWorldMatrix(frameId: string, fixedFrame = "map"): THREE.Matrix4 {
    const target = normalizeFrameId(frameId);
    const root = normalizeFrameId(fixedFrame);
    const result = new THREE.Matrix4();

    if (!target || target === root) {
      return result;
    }

    const chain: THREE.Matrix4[] = [];
    const visited = new Set<string>();
    let current = target;

    while (current && current !== root) {
      if (visited.has(current)) break;
      visited.add(current);
      const edge = this.edges.get(current);
      if (!edge) break;
      chain.push(edge.localMatrix);
      current = edge.parent;
    }

    for (let i = chain.length - 1; i >= 0; i--) {
      result.multiply(chain[i]);
    }
    return result;
  }

  getFrameStates(frames: readonly string[], fixedFrame = "map"): FrameState[] {
    const known = new Set<string>(frames);
    for (const [child, edge] of this.edges.entries()) {
      known.add(child);
      known.add(edge.parent);
    }

    const states: FrameState[] = [];
    for (const frameId of known) {
      const matrix = this.getWorldMatrix(frameId, fixedFrame);
      const position = new THREE.Vector3().setFromMatrixPosition(matrix);
      const edge = this.edges.get(frameId);
      const parentId = edge ? edge.parent : null;
      const parentPosition = parentId
        ? new THREE.Vector3().setFromMatrixPosition(this.getWorldMatrix(parentId, fixedFrame))
        : null;

      states.push({
        frameId,
        parentId,
        matrix,
        position,
        parentPosition,
      });
    }
    return states;
  }

  clear(): void {
    this.edges.clear();
  }
}

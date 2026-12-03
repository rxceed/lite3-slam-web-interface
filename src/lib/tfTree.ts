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

export function normalizeFrameId(frameId: string): string {
  return frameId.replace(/^\/+/, "");
}

export class TFTree {
  private adj = new Map<string, Map<string, THREE.Matrix4>>();
  private parents = new Map<string, string>();

  updateFromTFMessage(msg: RosTFMessage): void {
    if (!msg?.transforms) return;
    for (const tf of msg.transforms) {
      const parent = normalizeFrameId(tf.header?.frame_id ?? "");
      const child = normalizeFrameId(tf.child_frame_id ?? "");
      if (!parent || !child || parent === child) continue;

      const t = tf.transform.translation;
      const r = tf.transform.rotation;
      const localMatrix = new THREE.Matrix4().compose(
        new THREE.Vector3(t.x, t.y, t.z),
        new THREE.Quaternion(r.x, r.y, r.z, r.w).normalize(),
        new THREE.Vector3(1, 1, 1)
      );

      const prevParent = this.parents.get(child);
      if (prevParent && prevParent !== parent && prevParent !== "map") {
        this.adj.get(prevParent)?.delete(child);
        this.adj.get(child)?.delete(prevParent);
      }
      if (prevParent !== "map" || parent === "map") {
        this.parents.set(child, parent);
      }

      let parentMap = this.adj.get(parent);
      if (!parentMap) {
        parentMap = new Map();
        this.adj.set(parent, parentMap);
      }
      parentMap.set(child, localMatrix);

      let childMap = this.adj.get(child);
      if (!childMap) {
        childMap = new Map();
        this.adj.set(child, childMap);
      }
      childMap.set(parent, localMatrix.clone().invert());
    }
  }

  private findTransform(fromFrame: string, toFrame: string): THREE.Matrix4 | null {
    const start = normalizeFrameId(fromFrame);
    const goal = normalizeFrameId(toFrame);
    if (!start || !goal) return null;
    if (start === goal) return new THREE.Matrix4();

    const direct = this.adj.get(start)?.get(goal);
    if (direct) return direct.clone();

    const queue: string[] = [start];
    const visited = new Set<string>([start]);
    const prev = new Map<string, { node: string; mat: THREE.Matrix4 }>();

    for (let head = 0; head < queue.length; head++) {
      const curr = queue[head];
      const neighbors = this.adj.get(curr);
      if (!neighbors) continue;

      for (const [next, mat] of neighbors.entries()) {
        if (visited.has(next)) continue;
        visited.add(next);
        prev.set(next, { node: curr, mat });
        if (next === goal) {
          const chain: THREE.Matrix4[] = [];
          let trace = goal;
          while (trace !== start) {
            const step = prev.get(trace);
            if (!step) break;
            chain.push(step.mat);
            trace = step.node;
          }
          const result = new THREE.Matrix4();
          for (let i = chain.length - 1; i >= 0; i--) {
            result.multiply(chain[i]);
          }
          return result;
        }
        queue.push(next);
      }
    }

    return null;
  }

  canTransform(frameId: string, fixedFrame = "map"): boolean {
    return this.findTransform(fixedFrame, frameId) !== null;
  }

  getWorldMatrix(frameId: string, fixedFrame = "map"): THREE.Matrix4 {
    return this.findTransform(fixedFrame, frameId) ?? new THREE.Matrix4();
  }

  getFrameStates(frames: readonly string[], fixedFrame = "map"): FrameState[] {
    const known = new Set<string>(frames);
    for (const [child, parent] of this.parents.entries()) {
      known.add(child);
      known.add(parent);
    }

    const states: FrameState[] = [];
    for (const frameId of known) {
      const matrix = this.getWorldMatrix(frameId, fixedFrame);
      const position = new THREE.Vector3().setFromMatrixPosition(matrix);
      const parentId = this.parents.get(frameId) ?? null;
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
    this.adj.clear();
    this.parents.clear();
  }
}

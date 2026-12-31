import type { PointCloudTopicConfig } from "./rvizConfig";

export interface RosPointField {
  name: string;
  offset: number;
  datatype: number;
  count: number;
}

export interface RosPointCloud2Message {
  header?: {
    frame_id?: string;
  };
  height: number;
  width: number;
  fields: RosPointField[];
  is_bigendian: boolean;
  point_step: number;
  row_step: number;
  data: string | number[] | Uint8Array;
  is_dense?: boolean;
}

export interface ParsedPointCloud {
  positions: Float32Array;
  colors: Float32Array;
  count: number;
}

function decodeBytes(data: string | number[] | Uint8Array): Uint8Array {
  if (data instanceof Uint8Array) return data;
  if (Array.isArray(data)) return Uint8Array.from(data);
  if (typeof data === "string") {
    return Uint8Array.from(atob(data), (c) => c.charCodeAt(0));
  }
  return new Uint8Array(0);
}

function fieldByteSize(datatype: number): number {
  switch (datatype) {
    case 1:
    case 2:
      return 1;
    case 3:
    case 4:
      return 2;
    case 5:
    case 6:
    case 7:
      return 4;
    case 8:
      return 8;
    default:
      return 0;
  }
}

function readScalar(
  view: DataView,
  byteOffset: number,
  datatype: number,
  littleEndian: boolean
): number {
  switch (datatype) {
    case 1:
      return view.getInt8(byteOffset);
    case 2:
      return view.getUint8(byteOffset);
    case 3:
      return view.getInt16(byteOffset, littleEndian);
    case 4:
      return view.getUint16(byteOffset, littleEndian);
    case 5:
      return view.getInt32(byteOffset, littleEndian);
    case 6:
      return view.getUint32(byteOffset, littleEndian);
    case 7:
      return view.getFloat32(byteOffset, littleEndian);
    case 8:
      return view.getFloat64(byteOffset, littleEndian);
    default:
      return 0;
  }
}

export function hsvToRgb(h: number, s: number, v: number): [number, number, number] {
  const i = Math.floor(h * 6);
  const f = h * 6 - i;
  const p = v * (1 - s);
  const q = v * (1 - f * s);
  const t = v * (1 - (1 - f) * s);

  switch (i % 6) {
    case 0:
      return [v, t, p];
    case 1:
      return [q, v, p];
    case 2:
      return [p, v, t];
    case 3:
      return [p, q, v];
    case 4:
      return [t, p, v];
    default:
      return [v, p, q];
  }
}

export function parsePointCloud2(
  msg: RosPointCloud2Message,
  config: PointCloudTopicConfig
): ParsedPointCloud {
  if (
    !msg ||
    !msg.fields ||
    !Number.isInteger(msg.point_step) ||
    msg.point_step <= 0 ||
    !Number.isInteger(msg.width) ||
    msg.width <= 0 ||
    !Number.isInteger(msg.height) ||
    msg.height < 0 ||
    !msg.data
  ) {
    return { positions: new Float32Array(0), colors: new Float32Array(0), count: 0 };
  }

  const fieldMap = new Map<string, RosPointField>();
  for (const f of msg.fields) {
    fieldMap.set(f.name, f);
  }

  const xField = fieldMap.get("x");
  const yField = fieldMap.get("y");
  const zField = fieldMap.get("z");
  if (
    !xField ||
    !yField ||
    !zField ||
    xField.offset < 0 ||
    yField.offset < 0 ||
    zField.offset < 0 ||
    xField.offset + 4 > msg.point_step ||
    yField.offset + 4 > msg.point_step ||
    zField.offset + 4 > msg.point_step
  ) {
    return { positions: new Float32Array(0), colors: new Float32Array(0), count: 0 };
  }

  const bytes = decodeBytes(msg.data);
  const totalPoints = Math.min(
    msg.width * Math.max(1, msg.height),
    Math.floor(bytes.byteLength / msg.point_step)
  );
  if (totalPoints <= 0) {
    return { positions: new Float32Array(0), colors: new Float32Array(0), count: 0 };
  }

  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const littleEndian = !msg.is_bigendian;
  const rawChannelField =
    config.channel === "z" ? zField : fieldMap.get(config.channel);
  const channelSize = rawChannelField ? fieldByteSize(rawChannelField.datatype) : 0;
  const channelField =
    rawChannelField &&
    rawChannelField.offset >= 0 &&
    channelSize > 0 &&
    rawChannelField.offset + channelSize <= msg.point_step
      ? rawChannelField
      : undefined;

  const rawPositions = new Float32Array(totalPoints * 3);
  const channelValues = new Float32Array(totalPoints);
  let validCount = 0;
  let minVal = Infinity;
  let maxVal = -Infinity;

  for (let i = 0; i < totalPoints; i++) {
    const base = i * msg.point_step;
    const x = view.getFloat32(base + xField.offset, littleEndian);
    const y = view.getFloat32(base + yField.offset, littleEndian);
    const z = view.getFloat32(base + zField.offset, littleEndian);

    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      continue;
    }

    const outIdx = validCount * 3;
    rawPositions[outIdx] = x;
    rawPositions[outIdx + 1] = y;
    rawPositions[outIdx + 2] = z;

    if (config.transformer !== "FlatColor") {
      const val =
        config.channel === "z"
          ? z
          : channelField
          ? readScalar(view, base + channelField.offset, channelField.datatype, littleEndian)
          : 0;
      const cleanVal = Number.isFinite(val) ? val : 0;
      channelValues[validCount] = cleanVal;
      if (cleanVal < minVal) minVal = cleanVal;
      if (cleanVal > maxVal) maxVal = cleanVal;
    }

    validCount++;
  }

  const positions = rawPositions.subarray(0, validCount * 3);
  const colors = new Float32Array(validCount * 3);

  if (config.transformer === "FlatColor") {
    const [r, g, b] = config.flatColor ?? [1, 1, 1];
    for (let i = 0; i < validCount; i++) {
      const cIdx = i * 3;
      colors[cIdx] = r;
      colors[cIdx + 1] = g;
      colors[cIdx + 2] = b;
    }
    return { positions, colors, count: validCount };
  }

  const lo = config.autocompute && Number.isFinite(minVal) ? minVal : config.min;
  const hi = config.autocompute && Number.isFinite(maxVal) ? maxVal : config.max;
  const span = hi > lo ? hi - lo : 1;

  for (let i = 0; i < validCount; i++) {
    const norm = Math.max(0, Math.min(1, (channelValues[i] - lo) / span));
    let rgb: [number, number, number];
    if (config.transformer === "CoolGradient") {
      // Deep slate-blue -> bright cyan
      rgb = [0.18 + norm * 0.14, 0.38 + norm * 0.52, 0.68 + norm * 0.32];
    } else if (config.transformer === "WarmGradient") {
      // Crimson-orange -> bright gold
      rgb = [0.95 + norm * 0.05, 0.22 + norm * 0.63, 0.12 + norm * 0.16];
    } else {
      rgb = hsvToRgb((1 - norm) * 0.83, 1, 1);
    }
    const cIdx = i * 3;
    colors[cIdx] = rgb[0];
    colors[cIdx + 1] = rgb[1];
    colors[cIdx + 2] = rgb[2];
  }

  return { positions, colors, count: validCount };
}

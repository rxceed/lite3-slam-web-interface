export interface ParsedPgm {
  width: number;
  height: number;
  maxVal: number;
  rgba: Uint8ClampedArray;
}

export interface MapYamlMetadata {
  image?: string;
  resolution?: number;
  origin?: [number, number, number];
  negate?: number;
  occupiedThresh?: number;
  freeThresh?: number;
}

export function parsePgm(buffer: ArrayBuffer): ParsedPgm {
  const bytes = new Uint8Array(buffer);
  let pos = 0;

  const isWhitespace = (b: number) =>
    b === 0x20 || b === 0x09 || b === 0x0a || b === 0x0d;

  const readToken = (): string => {
    while (pos < bytes.length) {
      const b = bytes[pos];
      if (isWhitespace(b)) {
        pos++;
        continue;
      }
      if (b === 0x23) {
        // Skip '#' comment until newline
        while (pos < bytes.length && bytes[pos] !== 0x0a) {
          pos++;
        }
        continue;
      }
      break;
    }

    const start = pos;
    while (pos < bytes.length && !isWhitespace(bytes[pos]) && bytes[pos] !== 0x23) {
      pos++;
    }
    return new TextDecoder().decode(bytes.subarray(start, pos));
  };

  const magic = readToken();
  if (magic !== "P5" && magic !== "P2") {
    throw new Error(`Unsupported PGM format "${magic}" (expected P5 or P2).`);
  }

  const width = Number.parseInt(readToken(), 10);
  const height = Number.parseInt(readToken(), 10);
  const maxVal = Number.parseInt(readToken(), 10);

  if (
    !Number.isFinite(width) ||
    !Number.isFinite(height) ||
    !Number.isFinite(maxVal) ||
    width <= 0 ||
    height <= 0 ||
    maxVal <= 0 ||
    maxVal > 65535
  ) {
    throw new Error("Invalid PGM header dimensions or max value.");
  }

  const pixelCount = width * height;
  const MAX_PGM_PIXELS = 67_108_864; // 8192 x 8192
  if (pixelCount > MAX_PGM_PIXELS) {
    throw new Error(`PGM dimensions exceed maximum supported pixel count (${MAX_PGM_PIXELS}).`);
  }
  const rgba = new Uint8ClampedArray(pixelCount * 4);

  if (magic === "P5") {
    // Exactly one whitespace byte separates maxVal from binary pixel raster
    if (pos < bytes.length && isWhitespace(bytes[pos])) {
      pos++;
    }
    const twoByte = maxVal > 255;
    const required = pixelCount * (twoByte ? 2 : 1);
    if (bytes.length - pos < required) {
      throw new Error(
        `Truncated P5 PGM data: expected ${required} bytes, got ${bytes.length - pos}.`
      );
    }

    for (let i = 0; i < pixelCount; i++) {
      const raw = twoByte
        ? (bytes[pos + i * 2] << 8) | bytes[pos + i * 2 + 1]
        : bytes[pos + i];
      const gray = Math.round((raw / maxVal) * 255);
      const o = i * 4;
      rgba[o] = gray;
      rgba[o + 1] = gray;
      rgba[o + 2] = gray;
      rgba[o + 3] = 255;
    }
  } else {
    for (let i = 0; i < pixelCount; i++) {
      const token = readToken();
      if (!token) {
        throw new Error("Truncated P2 ASCII PGM pixel data.");
      }
      const raw = Number.parseInt(token, 10);
      const gray = Math.max(0, Math.min(255, Math.round((raw / maxVal) * 255)));
      const o = i * 4;
      rgba[o] = gray;
      rgba[o + 1] = gray;
      rgba[o + 2] = gray;
      rgba[o + 3] = 255;
    }
  }

  return { width, height, maxVal, rgba };
}

export function parseMapYaml(text: string): MapYamlMetadata {
  const result: MapYamlMetadata = {};
  for (const rawLine of text.split(/\r?\n/)) {
    const line = rawLine.trim();
    if (!line || line.startsWith("#")) continue;
    const colon = line.indexOf(":");
    if (colon < 0) continue;
    const key = line.slice(0, colon).trim();
    const val = line.slice(colon + 1).trim();
    switch (key) {
      case "image":
        result.image = val.replace(/^['"]|['"]$/g, "");
        break;
      case "resolution":
        result.resolution = Number.parseFloat(val);
        break;
      case "negate":
        result.negate = Number.parseInt(val, 10);
        break;
      case "occupied_thresh":
        result.occupiedThresh = Number.parseFloat(val);
        break;
      case "free_thresh":
        result.freeThresh = Number.parseFloat(val);
        break;
      case "origin": {
        const match = val.match(/\[([^\]]+)\]/);
        if (match) {
          const parts = match[1].split(",").map((p) => Number.parseFloat(p.trim()));
          if (parts.length >= 3 && parts.every((n) => Number.isFinite(n))) {
            result.origin = [parts[0], parts[1], parts[2]];
          }
        }
        break;
      }
    }
  }
  return result;
}

import path from "node:path";
import { NextResponse } from "next/server";
import { DEFAULT_NAV_SCRIPT_PATH } from "@/lib/rvizConfig";
import {
  parseJsonPostRequest,
  parseSshCredentials,
  shellSingleQuote,
  toBashHomePath,
  withSshClient,
} from "@/lib/ssh";

const MAX_BYTES = 262144; // 256 KB
const MAX_STDERR_BYTES = 4096;

function normalizeScriptPath(raw: unknown): string | null {
  if (raw === undefined || raw === null) return DEFAULT_NAV_SCRIPT_PATH;
  if (typeof raw !== "string") return null;
  const trimmed = raw.trim();
  if (!trimmed) return DEFAULT_NAV_SCRIPT_PATH;
  if (/[\r\n\0]/.test(trimmed)) return null;
  const base = path.posix.basename(trimmed);
  if (!base || base === "." || base === ".." || base.startsWith(".env")) {
    return null;
  }
  return trimmed;
}

// ponytail: dev-mode allows reading arbitrary non-.env files readable by the SSH user; restrict to a canonicalized nav scripts directory before production.
export async function POST(request: Request) {
  const parsed = await parseJsonPostRequest(request);
  if (!parsed.ok) return parsed.response;
  const { body } = parsed;

  const creds = parseSshCredentials(body);
  const scriptPath = normalizeScriptPath(body.scriptPath);

  if (!creds || !scriptPath) {
    return NextResponse.json(
      {
        ok: false,
        error:
          "Valid host, port, username, password, and non-sensitive scriptPath are required.",
      },
      { status: 400 }
    );
  }

  const script = [
    `SCRIPT_PATH=${toBashHomePath(scriptPath)}`,
    `REAL_PATH="$(realpath -e -- "$SCRIPT_PATH" 2>/dev/null)"`,
    `if [ -z "$REAL_PATH" ] || [ ! -f "$REAL_PATH" ]; then`,
    `  echo "Script not found." >&2`,
    `  exit 2`,
    `fi`,
    `BASE_NAME="$(basename -- "$REAL_PATH")"`,
    `if [[ "$BASE_NAME" == .env* ]]; then`,
    `  echo "Access to sensitive files is denied." >&2`,
    `  exit 4`,
    `fi`,
    `if [ ! -r "$REAL_PATH" ]; then`,
    `  echo "Permission denied." >&2`,
    `  exit 3`,
    `fi`,
    `head -c ${MAX_BYTES + 1} -- "$REAL_PATH"`,
  ].join("\n");

  const command = `bash -lc ${shellSingleQuote(script)}`;

  return await withSshClient(creds, (conn, { finish, fail }) => {
    conn.exec(command, (execErr, channel) => {
      if (execErr) {
        fail(502, execErr.message || "Failed to read script.");
        return;
      }

      const stdoutChunks: Buffer[] = [];
      let stdoutLen = 0;
      const stderrChunks: Buffer[] = [];
      let stderrLen = 0;

      channel.on("data", (chunk: Buffer) => {
        if (stdoutLen >= MAX_BYTES + 1) return;
        const remaining = MAX_BYTES + 1 - stdoutLen;
        const slice = chunk.length > remaining ? chunk.subarray(0, remaining) : chunk;
        stdoutChunks.push(slice);
        stdoutLen += slice.length;
      });

      channel.stderr.on("data", (chunk: Buffer) => {
        if (stderrLen >= MAX_STDERR_BYTES) return;
        const remaining = MAX_STDERR_BYTES - stderrLen;
        const slice = chunk.length > remaining ? chunk.subarray(0, remaining) : chunk;
        stderrChunks.push(slice);
        stderrLen += slice.length;
      });

      channel.on("close", (code: number | null) => {
        const stderrText = Buffer.concat(stderrChunks).toString("utf8").trim();
        if (code === 2) {
          fail(404, stderrText || "Script not found.");
          return;
        }
        if (code === 3 || code === 4) {
          fail(403, stderrText || "Permission denied.");
          return;
        }
        if (code !== 0) {
          fail(502, stderrText || "Failed to read script.");
          return;
        }

        const rawBuf = Buffer.concat(stdoutChunks);
        const truncated = rawBuf.length > MAX_BYTES;
        const content = (
          truncated ? rawBuf.subarray(0, MAX_BYTES) : rawBuf
        ).toString("utf8");

        finish(
          NextResponse.json(
            { ok: true, path: scriptPath, content, truncated },
            { status: 200, headers: { "Cache-Control": "no-store" } }
          )
        );
      });
    });
  });
}

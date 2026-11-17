import path from "node:path";
import { NextResponse } from "next/server";
import { Client } from "ssh2";
import { DEFAULT_MAP_SAVE_PATH } from "@/lib/rvizConfig";

interface MapFilesRequest {
  host?: unknown;
  port?: unknown;
  username?: unknown;
  password?: unknown;
  mapSavePath?: unknown;
  mode?: unknown;
  fileName?: unknown;
}

export interface RemoteMapFileEntry {
  name: string;
  size: number;
  mtime: number;
}

const ALLOWED_EXT = /\.(pgm|pcd|yaml)$/i;

function normalizeMapSavePath(raw: unknown): string | null {
  if (raw === undefined || raw === null) return DEFAULT_MAP_SAVE_PATH;
  if (typeof raw !== "string") return null;
  const trimmed = raw.trim();
  if (!trimmed) return DEFAULT_MAP_SAVE_PATH;
  if (/[\r\n\0]/.test(trimmed)) return null;
  const stripped = trimmed.length > 1 ? trimmed.replace(/\/+$/, "") : trimmed;
  return stripped || DEFAULT_MAP_SAVE_PATH;
}

function validateFileName(raw: unknown): string | null {
  if (typeof raw !== "string") return null;
  const trimmed = raw.trim();
  if (!trimmed || trimmed.includes("/") || trimmed.includes("\\") || trimmed.includes("..")) {
    return null;
  }
  if (path.posix.basename(trimmed) !== trimmed || !ALLOWED_EXT.test(trimmed)) {
    return null;
  }
  return trimmed;
}

export async function POST(request: Request) {
  let body: MapFilesRequest;
  try {
    body = (await request.json()) as MapFilesRequest;
  } catch {
    return NextResponse.json(
      { ok: false, error: "Invalid JSON payload" },
      { status: 400 }
    );
  }

  const host = typeof body.host === "string" ? body.host.trim() : "";
  const port =
    typeof body.port === "number" ? body.port : Number(body.port) || 22;
  const username = typeof body.username === "string" ? body.username.trim() : "";
  const password = typeof body.password === "string" ? body.password : "";
  const mapSavePath = normalizeMapSavePath(body.mapSavePath);
  const mode = body.mode === "list" || body.mode === "read" ? body.mode : null;

  if (
    !host ||
    !username ||
    !password ||
    !mapSavePath ||
    !mode ||
    !Number.isInteger(port) ||
    port < 1 ||
    port > 65535
  ) {
    return NextResponse.json(
      { ok: false, error: "Valid host, port, username, password, mapSavePath, and mode are required." },
      { status: 400 }
    );
  }

  const fileName = mode === "read" ? validateFileName(body.fileName) : null;
  if (mode === "read" && !fileName) {
    return NextResponse.json(
      { ok: false, error: "A valid .pgm, .pcd, or .yaml fileName is required." },
      { status: 400 }
    );
  }

  return await new Promise<Response>((resolve) => {
    const conn = new Client();
    let settled = false;

    const closeConn = () => {
      try {
        conn.end();
      } catch {
        conn.destroy();
      }
    };

    const fail = (status: number, error: string) => {
      if (settled) return;
      settled = true;
      conn.removeAllListeners();
      closeConn();
      resolve(NextResponse.json({ ok: false, error }, { status }));
    };

    conn.on("ready", () => {
      conn.sftp((sftpErr, sftp) => {
        if (sftpErr) {
          fail(502, sftpErr.message || "Failed to initialize SFTP.");
          return;
        }

        if (mode === "list") {
          sftp.readdir(mapSavePath, (dirErr, list) => {
            if (dirErr) {
              const code = (dirErr as Error & { code?: number }).code;
              if (code === 2) {
                if (settled) return;
                settled = true;
                closeConn();
                resolve(
                  NextResponse.json({
                    ok: true,
                    path: mapSavePath,
                    notFound: true,
                    files: [],
                  })
                );
                return;
              }
              fail(502, dirErr.message || "Failed to list map directory.");
              return;
            }

            const files: RemoteMapFileEntry[] = list
              .filter((item) => ALLOWED_EXT.test(item.filename))
              .map((item) => ({
                name: item.filename,
                size: item.attrs?.size ?? 0,
                mtime: item.attrs?.mtime ?? 0,
              }))
              .sort((a, b) => a.name.localeCompare(b.name));

            if (settled) return;
            settled = true;
            closeConn();
            resolve(
              NextResponse.json({
                ok: true,
                path: mapSavePath,
                notFound: false,
                files,
              })
            );
          });
          return;
        }

        const remoteFilePath = path.posix.join(mapSavePath, fileName!);
        const readStream = sftp.createReadStream(remoteFilePath);

        readStream.once("error", (readErr: Error) => {
          fail(404, readErr.message || `Could not read ${fileName}`);
        });

        readStream.once("open", () => {
          if (settled) {
            readStream.destroy();
            closeConn();
            return;
          }
          settled = true;

          const bodyStream = new ReadableStream<Uint8Array>({
            start(controller) {
              let closed = false;
              const safeClose = () => {
                if (closed) return;
                closed = true;
                try {
                  controller.close();
                } catch {
                  // ignore already closed
                }
                closeConn();
              };

              readStream.on("data", (chunk: Buffer) => {
                if (!closed) {
                  try {
                    controller.enqueue(new Uint8Array(chunk));
                  } catch {
                    // ignore
                  }
                }
              });

              readStream.on("end", safeClose);
              readStream.on("error", (err: Error) => {
                if (!closed) {
                  closed = true;
                  try {
                    controller.error(err);
                  } catch {
                    // ignore
                  }
                }
                closeConn();
              });
            },
            cancel() {
              readStream.destroy();
              closeConn();
            },
          });

          resolve(
            new Response(bodyStream, {
              status: 200,
              headers: {
                "Content-Type": "application/octet-stream",
                "Cache-Control": "no-store",
              },
            })
          );
        });
      });
    });

    conn.on("error", (err: Error & { level?: string }) => {
      const isAuthError =
        err.level === "client-authentication" ||
        err.message.toLowerCase().includes("authentication");
      fail(
        isAuthError ? 401 : 502,
        err.message || "SSH connection failed"
      );
    });

    conn.on("close", () => {
      fail(502, "SSH connection closed unexpectedly.");
    });

    conn.connect({
      host,
      port,
      username,
      password,
      readyTimeout: 8000,
    });
  });
}

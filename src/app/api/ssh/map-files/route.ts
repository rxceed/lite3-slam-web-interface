import path from "node:path";
import { NextResponse } from "next/server";
import { DEFAULT_MAP_SAVE_PATH, type RemoteMapFileEntry } from "@/lib/rvizConfig";
import {
  parseJsonPostRequest,
  parseSshCredentials,
  withSshClient,
} from "@/lib/ssh";

const ALLOWED_EXT = /\.(pgm|pcd|yaml)$/i;
const MAX_MAP_FILE_BYTES = 100 * 1024 * 1024; // 100 MB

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

// ponytail: dev-mode allows arbitrary mapSavePath directories; restrict to canonicalized map root before production.
export async function POST(request: Request) {
  const parsed = await parseJsonPostRequest(request);
  if (!parsed.ok) return parsed.response;
  const { body } = parsed;

  const creds = parseSshCredentials(body);
  const mapSavePath = normalizeMapSavePath(body.mapSavePath);
  const mode = body.mode === "list" || body.mode === "read" ? body.mode : null;

  if (!creds || !mapSavePath || !mode) {
    return NextResponse.json(
      {
        ok: false,
        error:
          "Valid host, port, username, password, mapSavePath, and mode are required.",
      },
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

  return await withSshClient(creds, (conn, { finish, stream, fail, closeConn }) => {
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
              finish(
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

          finish(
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
      sftp.stat(remoteFilePath, (statErr, stats) => {
        if (statErr) {
          fail(404, `Could not stat ${fileName}`);
          return;
        }
        if (!stats.isFile()) {
          fail(400, "Requested path is not a regular file.");
          return;
        }
        if (stats.size > MAX_MAP_FILE_BYTES) {
          fail(413, `File exceeds maximum size (${MAX_MAP_FILE_BYTES} bytes).`);
          return;
        }

        const readStream = sftp.createReadStream(remoteFilePath);

        readStream.once("error", () => {
          fail(404, `Could not read ${fileName}`);
        });

        readStream.once("open", () => {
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

          stream(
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
  });
}

import { NextResponse } from "next/server";
import { Client } from "ssh2";
import { DEFAULT_MAP_SAVE_PATH, type SlamActionId } from "@/lib/rvizConfig";

interface ExecRequest {
  host?: unknown;
  port?: unknown;
  username?: unknown;
  password?: unknown;
  action?: unknown;
  mapSavePath?: unknown;
}

const VALID_ACTIONS = new Set<SlamActionId>([
  "start-slam",
  "create-gridmap",
  "save-map",
  "stop-slam",
]);

function shellSingleQuote(value: string): string {
  return `'${value.replace(/'/g, `'\\''`)}'`;
}

function normalizeMapSavePath(raw: unknown): string | null {
  if (raw === undefined || raw === null) return DEFAULT_MAP_SAVE_PATH;
  if (typeof raw !== "string") return null;
  const trimmed = raw.trim();
  if (!trimmed) return DEFAULT_MAP_SAVE_PATH;
  if (/[\r\n\0]/.test(trimmed)) return null;
  const stripped = trimmed.length > 1 ? trimmed.replace(/\/+$/, "") : trimmed;
  return stripped || DEFAULT_MAP_SAVE_PATH;
}

function buildActionScript(
  action: SlamActionId,
  mapSavePath: string
): { script: string; stdinInput?: string } {
  const quotedMapDir = shellSingleQuote(mapSavePath);

  switch (action) {
    case "start-slam":
      return {
        script: [
          `MAP_DIR=${quotedMapDir}`,
          `mkdir -p "$MAP_DIR"`,
          `echo "Ensured map directory exists: $MAP_DIR"`,
          `# 1. Menjalankan hdl_graph_slam`,
          `cd /home/ysc/lite_cog/slam`,
          `source devel/setup.bash`,
          `# Sesuaikan nama file .launch di bawah ini karena di script lama terpotong`,
          `roslaunch hdl_graph_slam mapping_rslidar_indoor.launch &`,
        ].join("\n"),
      };

    case "create-gridmap":
      return {
        stdinInput: "2\n",
        script: [
          `#!/bin/bash`,
          ``,
          `#输入save时才保存地图`,
          `echo "INPUT: 2 (when you want to creat the grid map )"`,
          `read COMMAND`,
          `case "$COMMAND" in`,
          `    "2")`,
          `        echo "YYYYYY"`,
          `        cd /home/ysc/lite_cog/slam`,
          `        source devel/setup.bash`,
          `        roslaunch hdl_graph_slam octomap.launch `,
          `        ;;`,
          `    *)`,
          `        echo "wrong"`,
          `        ;;`,
          `esac`,
        ].join("\n"),
      };

    case "save-map":
      return {
        stdinInput: "3\n",
        script: [
          `#!/bin/bash`,
          ``,
          `MAP_DIR=${quotedMapDir}`,
          `#输入save时才保存地图`,
          `echo "INPUT: 3 (when you want to save the grid map and the point cloud)"`,
          `read COMMAND`,
          `case "$COMMAND" in`,
          `    "3")`,
          `        echo "YYYYYY"`,
          `        mkdir -p "$MAP_DIR"`,
          `        cd /home/ysc/lite_cog/slam`,
          `        source devel/setup.bash`,
          `        rosservice call /hdl_graph_slam/save_map "utm: true`,
          `resolution: 0.05`,
          `destination: $MAP_DIR/lite3.pcd"`,
          `        rosrun map_server map_saver  map:=/projected_map -f "$MAP_DIR/lite3"`,
          `        ;;`,
          `    *)`,
          `        echo "wrong"`,
          `        ;;`,
          `esac`,
        ].join("\n"),
      };

    case "stop-slam":
      return {
        script: [
          `cd /home/ysc/lite_cog/slam`,
          `source devel/setup.bash`,
          `for node in $(rosnode list 2>/dev/null | grep -E 'hdl_graph_slam|prefiltering|scan_matching|floor_detection|nodelet_manager|octomap|map2odom'); do`,
          `  rosnode kill "$node" 2>/dev/null || true`,
          `done`,
          `pkill -SIGINT -f "roslaunch hdl_graph_slam" 2>/dev/null || true`,
          `sleep 1`,
          `pkill -SIGTERM -f "roslaunch hdl_graph_slam" 2>/dev/null || true`,
          `echo "Stopped hdl_graph_slam and octomap nodes/processes."`,
        ].join("\n"),
      };
  }
}

export async function POST(request: Request) {
  let body: ExecRequest;
  try {
    body = (await request.json()) as ExecRequest;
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
  const action =
    typeof body.action === "string" &&
    VALID_ACTIONS.has(body.action as SlamActionId)
      ? (body.action as SlamActionId)
      : null;
  const mapSavePath = normalizeMapSavePath(body.mapSavePath);

  if (
    !host ||
    !username ||
    !password ||
    !action ||
    !mapSavePath ||
    !Number.isInteger(port) ||
    port < 1 ||
    port > 65535
  ) {
    return NextResponse.json(
      {
        ok: false,
        error:
          "Valid host, port, username, password, action, and mapSavePath are required.",
      },
      { status: 400 }
    );
  }

  const { script, stdinInput } = buildActionScript(action, mapSavePath);
  const command = `bash -lc ${shellSingleQuote(script)}`;
  const encoder = new TextEncoder();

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

    const failBeforeStream = (status: number, error: string) => {
      if (settled) return;
      settled = true;
      conn.removeAllListeners();
      closeConn();
      resolve(NextResponse.json({ ok: false, error }, { status }));
    };

    conn.on("ready", () => {
      conn.exec(command, (execErr, channel) => {
        if (execErr) {
          failBeforeStream(502, execErr.message || "Failed to execute command.");
          return;
        }

        if (settled) {
          channel.close();
          closeConn();
          return;
        }
        settled = true;

        const stream = new ReadableStream<Uint8Array>({
          start(controller) {
            let closed = false;
            const safeClose = () => {
              if (closed) return;
              closed = true;
              try {
                controller.close();
              } catch {
                // stream already closed
              }
              closeConn();
            };

            const enqueueText = (text: string) => {
              if (closed || !text) return;
              try {
                controller.enqueue(encoder.encode(text));
              } catch {
                // controller closed
              }
            };

            const abortHandler = () => {
              try {
                channel.close();
              } catch {
                // ignore
              }
              safeClose();
            };
            request.signal.addEventListener("abort", abortHandler, {
              once: true,
            });

            channel.on("data", (chunk: Buffer) => {
              enqueueText(chunk.toString("utf8"));
            });

            channel.stderr.on("data", (chunk: Buffer) => {
              enqueueText(chunk.toString("utf8"));
            });

            channel.on("close", (code: number | null) => {
              request.signal.removeEventListener("abort", abortHandler);
              if (typeof code === "number" && code !== 0) {
                enqueueText(`\n[exit code ${code}]\n`);
              }
              safeClose();
            });

            conn.on("error", (err: Error) => {
              enqueueText(`\n[ssh error] ${err.message}\n`);
              safeClose();
            });

            if (stdinInput) {
              channel.write(stdinInput);
            }
            channel.end();
          },
          cancel() {
            try {
              channel.close();
            } catch {
              // ignore
            }
            closeConn();
          },
        });

        resolve(
          new Response(stream, {
            status: 200,
            headers: {
              "Content-Type": "text/plain; charset=utf-8",
              "Cache-Control": "no-store",
            },
          })
        );
      });
    });

    conn.on("error", (err: Error & { level?: string }) => {
      const isAuthError =
        err.level === "client-authentication" ||
        err.message.toLowerCase().includes("authentication");
      failBeforeStream(
        isAuthError ? 401 : 502,
        err.message || "SSH connection failed"
      );
    });

    conn.on("close", () => {
      failBeforeStream(502, "SSH connection closed unexpectedly.");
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

import { NextResponse } from "next/server";
import {
  DEFAULT_MAP_SAVE_PATH,
  DEFAULT_NAV_LOG_DIR,
  DEFAULT_NAV_SCRIPT_PATH,
  type SlamActionId,
} from "@/lib/rvizConfig";
import {
  parseJsonPostRequest,
  parseSshCredentials,
  shellSingleQuote,
  toBashHomePath,
  withSshClient,
} from "@/lib/ssh";

const VALID_ACTIONS = new Set<SlamActionId>([
  "start-slam",
  "create-gridmap",
  "save-map",
  "stop-slam",
  "start-nav",
  "stop-nav",
]);

function normalizePathInput(raw: unknown, fallback: string): string | null {
  if (raw === undefined || raw === null) return fallback;
  if (typeof raw !== "string") return null;
  const trimmed = raw.trim();
  if (!trimmed) return fallback;
  if (/[\r\n\0"\\]/.test(trimmed) || trimmed.startsWith("-")) return null;
  const stripped = trimmed.length > 1 ? trimmed.replace(/\/+$/, "") : trimmed;
  return stripped || fallback;
}

function buildActionScript(
  action: SlamActionId,
  mapSavePath: string,
  navLogDir: string,
  navScriptPath: string
): { script: string; stdinInput?: string } {
  const quotedMapDir = shellSingleQuote(mapSavePath);
  const quotedNavLogDir = toBashHomePath(navLogDir);
  const quotedNavScript = toBashHomePath(navScriptPath);

  switch (action) {
    case "start-slam":
      return {
        script: [
          `MAP_DIR=${quotedMapDir}`,
          `mkdir -p -- "$MAP_DIR"`,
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
          `        mkdir -p -- "$MAP_DIR"`,
          `        cd /home/ysc/lite_cog/slam`,
          `        source devel/setup.bash`,
          `        rosservice call /hdl_graph_slam/save_map "utm: true`,
          `resolution: 0.05`,
          `destination: \"$MAP_DIR/lite3.pcd\""`,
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
          `rosnode list 2>/dev/null | grep -E 'hdl_graph_slam|prefiltering|scan_matching|floor_detection|nodelet_manager|octomap|map2odom' | while IFS= read -r node; do`,
          `  rosnode kill "$node" 2>/dev/null || true`,
          `done`,
          `pkill -SIGINT -f "roslaunch hdl_graph_slam" 2>/dev/null || true`,
          `sleep 1`,
          `pkill -SIGTERM -f "roslaunch hdl_graph_slam" 2>/dev/null || true`,
          `echo "Stopped hdl_graph_slam and octomap nodes/processes."`,
        ].join("\n"),
      };

    // ponytail: dev-mode keeps exact start-nav script (arbitrary navScriptPath and /tmp/nav_process.pid); restrict to allowlisted script dir and user-private runtime dir before production.
    case "start-nav":
      return {
        script: [
          `#!/bin/bash`,
          ``,
          `# Define paths for ROS and PIDs`,
          `source /opt/ros/noetic/setup.bash`,
          ``,
          `NAV_PID="/tmp/nav_process.pid"`,
          `LOG_DIR=${quotedNavLogDir}`,
          `NAV_SCRIPT=${quotedNavScript}`,
          `NAV_DIR="$(dirname "$NAV_SCRIPT")"`,
          `NAV_FILE="$(basename "$NAV_SCRIPT")"`,
          ``,
          `mkdir -p "$LOG_DIR"`,
          ``,
          `# 4. Start Navigation`,
          `echo "Starting Navigation..."`,
          `cd "$NAV_DIR" || exit`,
          `./"$NAV_FILE" > "$LOG_DIR/nav.log" 2>&1 &`,
          `echo $! > "$NAV_PID"`,
          ``,
          `echo "---------------------------------------"`,
          `echo "Nav are running in background!"`,
          `echo "Check logs at: $LOG_DIR"`,
          `echo "---------------------------------------"`,
        ].join("\n"),
      };

    case "stop-nav":
      return {
        script: [
          `#!/bin/bash`,
          `source /opt/ros/noetic/setup.bash`,
          `NAV_PID="/tmp/nav_process.pid"`,
          `if [ -f "$NAV_PID" ]; then`,
          `  PID="$(cat "$NAV_PID" 2>/dev/null)"`,
          `  if [[ "$PID" =~ ^[0-9]+$ ]]; then`,
          `    pkill -TERM -P "$PID" 2>/dev/null || true`,
          `    kill -TERM "$PID" 2>/dev/null || true`,
          `  fi`,
          `  rm -f "$NAV_PID"`,
          `fi`,
          `rosnode list 2>/dev/null | grep -E 'hdl_localization|globalmap_server|velodyne_nodelet_manager|rslidar_nodelet_manager|move_base|map_server|amcl' | while IFS= read -r node; do`,
          `  rosnode kill "$node" 2>/dev/null || true`,
          `done`,
          `pkill -SIGINT -f "hdl_localization|start_nav_map_tes_tf" 2>/dev/null || true`,
          `echo "Stopped Navigation and hdl_localization processes."`,
        ].join("\n"),
      };
  }
}

export async function POST(request: Request) {
  const parsed = await parseJsonPostRequest(request);
  if (!parsed.ok) return parsed.response;
  const { body } = parsed;

  const creds = parseSshCredentials(body);
  const action =
    typeof body.action === "string" &&
    VALID_ACTIONS.has(body.action as SlamActionId)
      ? (body.action as SlamActionId)
      : null;
  const mapSavePath = normalizePathInput(body.mapSavePath, DEFAULT_MAP_SAVE_PATH);
  const navLogDir = normalizePathInput(body.navLogDir, DEFAULT_NAV_LOG_DIR);
  const navScriptPath = normalizePathInput(
    body.navScriptPath,
    DEFAULT_NAV_SCRIPT_PATH
  );

  if (!creds || !action || !mapSavePath || !navLogDir || !navScriptPath) {
    return NextResponse.json(
      {
        ok: false,
        error:
          "Valid host, port, username, password, action, mapSavePath, navLogDir, and navScriptPath are required.",
      },
      { status: 400 }
    );
  }

  const { script, stdinInput } = buildActionScript(
    action,
    mapSavePath,
    navLogDir,
    navScriptPath
  );
  const command = `bash -lc ${shellSingleQuote(script)}`;
  const encoder = new TextEncoder();

  return await withSshClient(creds, (conn, { stream, fail, closeConn }) => {
    conn.exec(command, (execErr, channel) => {
      if (execErr) {
        fail(502, execErr.message || "Failed to execute command.");
        return;
      }

      const bodyStream = new ReadableStream<Uint8Array>({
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

      stream(
        new Response(bodyStream, {
          status: 200,
          headers: {
            "Content-Type": "text/plain; charset=utf-8",
            "Cache-Control": "no-store",
          },
        })
      );
    });
  });
}

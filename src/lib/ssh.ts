import { createHash, timingSafeEqual } from "node:crypto";
import { isIPv6 } from "node:net";
import { NextResponse } from "next/server";
import { Client } from "ssh2";
import { normalizeSshHost } from "@/lib/rvizConfig";

const MAX_CONCURRENT_SSH = 16;
let activeSshConnections = 0;

export interface SshCredentials {
  host: string;
  port: number;
  username: string;
  password: string;
}

export interface SshSessionHelpers {
  finish: (response: Response) => void;
  stream: (response: Response) => void;
  fail: (status: number, error: string) => void;
  closeConn: () => void;
}

export async function parseJsonPostRequest(
  request: Request
): Promise<
  | { ok: true; body: Record<string, unknown> }
  | { ok: false; response: NextResponse }
> {
  const contentType = request.headers.get("content-type") ?? "";
  if (!contentType.toLowerCase().includes("application/json")) {
    return {
      ok: false,
      response: NextResponse.json(
        { ok: false, error: "Content-Type must be application/json." },
        { status: 415 }
      ),
    };
  }

  const origin = request.headers.get("origin");
  if (origin) {
    const rawRequestHost = (
      request.headers.get("x-forwarded-host") ||
      request.headers.get("host") ||
      ""
    )
      .split(",")[0]
      .trim();
    let requestHost = "";
    try {
      requestHost = new URL(`http://${rawRequestHost}`).host.toLowerCase();
    } catch {
      requestHost = "";
    }
    let originHost = "";
    try {
      originHost = new URL(origin).host.toLowerCase();
    } catch {
      originHost = "";
    }
    if (!originHost || !requestHost || originHost !== requestHost) {
      return {
        ok: false,
        response: NextResponse.json(
          { ok: false, error: "Cross-origin request rejected." },
          { status: 403 }
        ),
      };
    }
  }

  let parsed: unknown;
  try {
    parsed = await request.json();
  } catch {
    return {
      ok: false,
      response: NextResponse.json(
        { ok: false, error: "Invalid JSON payload" },
        { status: 400 }
      ),
    };
  }

  if (typeof parsed !== "object" || parsed === null || Array.isArray(parsed)) {
    return {
      ok: false,
      response: NextResponse.json(
        { ok: false, error: "Invalid JSON payload" },
        { status: 400 }
      ),
    };
  }

  return { ok: true, body: parsed as Record<string, unknown> };
}

// ponytail: dev-mode accepts client-supplied SSH host/port and per-request plaintext password (SSRF/relay/exposure risk); lock to env allowlist + HttpOnly server session before production.
export function parseSshCredentials(
  body: Record<string, unknown>
): SshCredentials | null {
  const host = typeof body.host === "string" ? normalizeSshHost(body.host) : "";
  const port =
    typeof body.port === "number" ? body.port : Number(body.port) || 22;
  const username = typeof body.username === "string" ? body.username.trim() : "";
  const password = typeof body.password === "string" ? body.password : "";

  if (
    !host ||
    /[\s\r\n\0[\]]/.test(host) ||
    (host.includes(":") && !isIPv6(host)) ||
    !username ||
    !password ||
    !Number.isInteger(port) ||
    port < 1 ||
    port > 65535
  ) {
    return null;
  }

  return { host, port, username, password };
}

export function shellSingleQuote(value: string): string {
  return `'${value.replace(/'/g, `'\\''`)}'`;
}

export function toBashHomePath(value: string): string {
  if (value === "~" || value === "$HOME") return `"$HOME"`;
  if (value.startsWith("~/")) return `"$HOME"/${shellSingleQuote(value.slice(2))}`;
  if (value.startsWith("$HOME/")) {
    return `"$HOME"/${shellSingleQuote(value.slice(6))}`;
  }
  return shellSingleQuote(value);
}

function buildHostVerifier(): ((key: Buffer) => boolean) | undefined {
  const pinned = process.env.SSH_HOST_FINGERPRINT?.trim();
  if (!pinned) return undefined;

  const isSha256B64 = pinned.startsWith("SHA256:");
  const expectedBuf = Buffer.from(
    isSha256B64 ? pinned.slice("SHA256:".length) : pinned.toLowerCase(),
    "utf8"
  );

  return (key: Buffer): boolean => {
    const hash = createHash("sha256").update(key);
    const actual = isSha256B64
      ? hash.digest("base64").replace(/=+$/, "")
      : hash.digest("hex");
    const normExpected = isSha256B64
      ? Buffer.from(pinned.slice("SHA256:".length).replace(/=+$/, ""), "utf8")
      : expectedBuf;
    const actualBuf = Buffer.from(actual, "utf8");
    if (actualBuf.length !== normExpected.length) return false;
    return timingSafeEqual(actualBuf, normExpected);
  };
}

export async function withSshClient(
  creds: SshCredentials,
  onReady: (conn: Client, helpers: SshSessionHelpers) => void
): Promise<Response> {
  if (activeSshConnections >= MAX_CONCURRENT_SSH) {
    return NextResponse.json(
      { ok: false, error: "Too many concurrent SSH sessions." },
      { status: 429 }
    );
  }
  activeSshConnections++;

  return await new Promise<Response>((resolve) => {
    const conn = new Client();
    let settled = false;
    let released = false;

    const releaseSlot = () => {
      if (released) return;
      released = true;
      activeSshConnections = Math.max(0, activeSshConnections - 1);
    };

    const closeConn = () => {
      releaseSlot();
      try {
        conn.end();
      } catch {
        conn.destroy();
      }
    };

    const finish = (response: Response) => {
      if (settled) return;
      settled = true;
      conn.removeAllListeners();
      closeConn();
      resolve(response);
    };

    const stream = (response: Response) => {
      if (settled) {
        closeConn();
        return;
      }
      settled = true;
      resolve(response);
    };

    const fail = (status: number, error: string) => {
      finish(NextResponse.json({ ok: false, error }, { status }));
    };

    conn.on("ready", () => {
      onReady(conn, { finish, stream, fail, closeConn });
    });

    conn.on("error", (err: Error & { level?: string }) => {
      const isAuthError =
        err.level === "client-authentication" ||
        err.message.toLowerCase().includes("authentication");
      releaseSlot();
      fail(
        isAuthError ? 401 : 502,
        isAuthError ? "SSH authentication failed." : "SSH connection failed."
      );
    });

    conn.on("close", () => {
      releaseSlot();
      fail(502, "SSH connection closed unexpectedly.");
    });

    // ponytail: dev-mode skips SSH host key verification when SSH_HOST_FINGERPRINT is unset (MITM risk); require pinned fingerprint before production.
    const hostVerifier = buildHostVerifier();
    conn.connect({
      ...creds,
      forceIPv6: isIPv6(creds.host),
      readyTimeout: 8000,
      ...(hostVerifier ? { hostVerifier } : {}),
    });
  });
}

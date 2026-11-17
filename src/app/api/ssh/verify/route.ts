import { NextResponse } from "next/server";
import { Client } from "ssh2";

interface VerifyRequest {
  host?: unknown;
  port?: unknown;
  username?: unknown;
  password?: unknown;
}

export async function POST(request: Request) {
  let body: VerifyRequest;
  try {
    body = (await request.json()) as VerifyRequest;
  } catch {
    return NextResponse.json({ ok: false, error: "Invalid JSON payload" }, { status: 400 });
  }

  const host = typeof body.host === "string" ? body.host.trim() : "";
  const port = typeof body.port === "number" ? body.port : Number(body.port) || 22;
  const username = typeof body.username === "string" ? body.username.trim() : "";
  const password = typeof body.password === "string" ? body.password : "";

  if (!host || !username || !password || !Number.isInteger(port) || port < 1 || port > 65535) {
    return NextResponse.json(
      { ok: false, error: "Host, valid port, username, and password are required." },
      { status: 400 }
    );
  }

  const result = await new Promise<{ ok: boolean; status: number; error?: string }>((resolve) => {
    const conn = new Client();
    let settled = false;

    const finish = (outcome: { ok: boolean; status: number; error?: string }) => {
      if (settled) return;
      settled = true;
      conn.removeAllListeners();
      try {
        conn.end();
      } catch {
        conn.destroy();
      }
      resolve(outcome);
    };

    conn.on("ready", () => {
      finish({ ok: true, status: 200 });
    });

    conn.on("error", (err: Error & { level?: string }) => {
      const isAuthError =
        err.level === "client-authentication" ||
        err.message.toLowerCase().includes("authentication");
      finish({
        ok: false,
        status: isAuthError ? 401 : 502,
        error: err.message || "SSH connection failed",
      });
    });

    conn.on("close", () => {
      finish({ ok: false, status: 502, error: "SSH connection closed before authentication completed." });
    });

    conn.connect({
      host,
      port,
      username,
      password,
      readyTimeout: 8000,
    });
  });

  if (!result.ok) {
    return NextResponse.json({ ok: false, error: result.error }, { status: result.status });
  }
  return NextResponse.json({ ok: true });
}

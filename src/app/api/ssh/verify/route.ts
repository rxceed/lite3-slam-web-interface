import { NextResponse } from "next/server";
import {
  parseJsonPostRequest,
  parseSshCredentials,
  withSshClient,
} from "@/lib/ssh";

export async function POST(request: Request) {
  const parsed = await parseJsonPostRequest(request);
  if (!parsed.ok) return parsed.response;

  const creds = parseSshCredentials(parsed.body);
  if (!creds) {
    return NextResponse.json(
      { ok: false, error: "Host, valid port, username, and password are required." },
      { status: 400 }
    );
  }

  return await withSshClient(creds, (_conn, { finish }) => {
    finish(NextResponse.json({ ok: true }));
  });
}

import { headers } from "next/headers";
import { NextResponse } from "next/server";
import { normalizeSshHost } from "@/lib/rvizConfig";

export async function GET() {
  await headers();
  return NextResponse.json({
    rosbridgeUrl: process.env.ROSBRIDGE_URL || "ws://localhost:9090",
    sshHost: normalizeSshHost(process.env.SSH_HOST || "localhost") || "localhost",
    sshPort: Number(process.env.SSH_PORT) || 22,
  });
}

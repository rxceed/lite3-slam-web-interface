import { headers } from "next/headers";
import { NextResponse } from "next/server";

export async function GET() {
  await headers();
  return NextResponse.json({
    rosbridgeUrl: process.env.ROSBRIDGE_URL || "ws://localhost:9090",
    sshHost: process.env.SSH_HOST || "localhost",
    sshPort: Number(process.env.SSH_PORT) || 22,
  });
}

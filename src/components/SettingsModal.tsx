"use client";

import { useState } from "react";
import { normalizeSshHost, type AppSettings } from "@/lib/rvizConfig";

interface SettingsModalProps {
  open: boolean;
  current: AppSettings;
  defaults: AppSettings;
  onSave: (next: AppSettings) => void;
  onReset: () => void;
  onClose: () => void;
}

export function SettingsModal({
  open,
  current,
  defaults,
  onSave,
  onReset,
  onClose,
}: SettingsModalProps) {
  const [rosbridgeUrl, setRosbridgeUrl] = useState(current.rosbridgeUrl);
  const [sshHost, setSshHost] = useState(current.sshHost);
  const [sshPort, setSshPort] = useState(String(current.sshPort));
  const [error, setError] = useState<string | null>(null);

  if (!open) return null;

  const handleSubmit = (e: React.FormEvent) => {
    e.preventDefault();
    const parsedPort = Number(sshPort);
    const normalizedHost = normalizeSshHost(sshHost);
    let validWsUrl = false;
    try {
      const u = new URL(rosbridgeUrl.trim());
      validWsUrl = u.protocol === "ws:" || u.protocol === "wss:";
    } catch {
      validWsUrl = false;
    }
    if (
      !validWsUrl ||
      !normalizedHost ||
      /[\s[\]]/.test(normalizedHost) ||
      !Number.isInteger(parsedPort) ||
      parsedPort < 1 ||
      parsedPort > 65535
    ) {
      setError("Provide a valid ws:// or wss:// rosbridge URL, SSH host, and port (1–65535).");
      return;
    }
    onSave({
      rosbridgeUrl: rosbridgeUrl.trim(),
      sshHost: normalizedHost,
      sshPort: parsedPort,
    });
    onClose();
  };

  const handleReset = () => {
    setRosbridgeUrl(defaults.rosbridgeUrl);
    setSshHost(defaults.sshHost);
    setSshPort(String(defaults.sshPort));
    setError(null);
    onReset();
  };

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/70 p-4">
      <div className="w-full max-w-md rounded-lg border border-zinc-700 bg-zinc-900 p-6 text-zinc-100 shadow-2xl">
        <div className="mb-4 flex items-center justify-between">
          <h2 className="text-lg font-semibold">Connection Settings</h2>
          <button
            type="button"
            onClick={onClose}
            className="rounded px-2 py-1 text-sm text-zinc-400 hover:bg-zinc-800 hover:text-zinc-100"
          >
            ✕
          </button>
        </div>

        <form onSubmit={handleSubmit} className="space-y-4">
          <div>
            <label className="mb-1 block text-xs font-medium uppercase tracking-wide text-zinc-400">
              Rosbridge WebSocket URL
            </label>
            <input
              type="text"
              value={rosbridgeUrl}
              onChange={(e) => setRosbridgeUrl(e.target.value)}
              placeholder={defaults.rosbridgeUrl}
              className="w-full rounded border border-zinc-700 bg-zinc-950 px-3 py-2 font-mono text-sm text-zinc-100 focus:border-sky-500 focus:outline-none"
            />
          </div>

          <div className="grid grid-cols-3 gap-3">
            <div className="col-span-2">
              <label className="mb-1 block text-xs font-medium uppercase tracking-wide text-zinc-400">
                SSH Host (IPv4 / IPv6 / Hostname)
              </label>
              <input
                type="text"
                value={sshHost}
                onChange={(e) => setSshHost(e.target.value)}
                placeholder={defaults.sshHost}
                className="w-full rounded border border-zinc-700 bg-zinc-950 px-3 py-2 font-mono text-sm text-zinc-100 focus:border-sky-500 focus:outline-none"
              />
            </div>
            <div>
              <label className="mb-1 block text-xs font-medium uppercase tracking-wide text-zinc-400">
                SSH Port
              </label>
              <input
                type="number"
                min={1}
                max={65535}
                value={sshPort}
                onChange={(e) => setSshPort(e.target.value)}
                className="w-full rounded border border-zinc-700 bg-zinc-950 px-3 py-2 font-mono text-sm text-zinc-100 focus:border-sky-500 focus:outline-none"
              />
            </div>
          </div>

          {error && (
            <p className="rounded border border-red-800 bg-red-950/60 px-3 py-2 text-xs text-red-300">
              {error}
            </p>
          )}

          <div className="flex items-center justify-between pt-2">
            <button
              type="button"
              onClick={handleReset}
              className="rounded border border-zinc-700 px-3 py-1.5 text-xs text-zinc-300 hover:bg-zinc-800"
            >
              Reset to .env Defaults
            </button>
            <div className="flex gap-2">
              <button
                type="button"
                onClick={onClose}
                className="rounded px-3 py-1.5 text-sm text-zinc-300 hover:bg-zinc-800"
              >
                Cancel
              </button>
              <button
                type="submit"
                className="rounded bg-sky-600 px-4 py-1.5 text-sm font-medium text-white hover:bg-sky-500"
              >
                Save
              </button>
            </div>
          </div>
        </form>
      </div>
    </div>
  );
}

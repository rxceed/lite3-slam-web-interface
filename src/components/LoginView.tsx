"use client";

import { useState } from "react";
import {
  formatHostPort,
  type AppSettings,
  type SessionCredentials,
} from "@/lib/rvizConfig";

interface LoginViewProps {
  settings: AppSettings;
  configLoaded: boolean;
  onOpenSettings: () => void;
  onAuthenticated: (creds: SessionCredentials) => void;
}

export function LoginView({
  settings,
  configLoaded,
  onOpenSettings,
  onAuthenticated,
}: LoginViewProps) {
  const [username, setUsername] = useState("");
  const [password, setPassword] = useState("");
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const handleSubmit = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!username.trim() || !password) {
      setError("Username and password are required.");
      return;
    }

    setLoading(true);
    setError(null);
    try {
      const res = await fetch("/api/ssh/verify", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          host: settings.sshHost,
          port: settings.sshPort,
          username: username.trim(),
          password,
        }),
      });
      const data = (await res.json()) as { ok: boolean; error?: string };
      if (!res.ok || !data.ok) {
        setError(data.error || "SSH login failed.");
        return;
      }
      onAuthenticated({ username: username.trim(), password });
    } catch {
      setError("Failed to reach SSH verification endpoint.");
    } finally {
      setLoading(false);
    }
  };

  return (
    <div className="flex min-h-screen flex-col items-center justify-center bg-[#1f1f1f] px-4 text-zinc-100">
      <div className="w-full max-w-md rounded-xl border border-zinc-800 bg-zinc-900 p-8 shadow-2xl">
        <div className="mb-6 flex items-start justify-between gap-4">
          <div>
            <p className="text-xs font-semibold uppercase tracking-widest text-sky-400">
              Lite3 Robodog
            </p>
            <h1 className="mt-1 text-2xl font-bold tracking-tight">
              HDL Graph SLAM
            </h1>
            <p className="mt-1 text-xs text-zinc-400">
              SSH authentication is required on every session and tab refresh.
            </p>
          </div>
          <button
            type="button"
            onClick={onOpenSettings}
            className="shrink-0 rounded-md border border-zinc-700 bg-zinc-800 px-3 py-1.5 text-xs font-medium text-zinc-200 hover:bg-zinc-700"
          >
            Settings
          </button>
        </div>

        <div className="mb-5 rounded-md border border-zinc-800 bg-zinc-950/70 px-3 py-2.5 font-mono text-xs text-zinc-400">
          <div className="flex justify-between gap-2">
            <span>SSH Target:</span>
            <span className="truncate text-zinc-200">
              {configLoaded ? formatHostPort(settings.sshHost, settings.sshPort) : "Loading..."}
            </span>
          </div>
          <div className="mt-1 flex justify-between gap-2">
            <span>Rosbridge:</span>
            <span className="truncate text-zinc-200">
              {configLoaded ? settings.rosbridgeUrl : "Loading..."}
            </span>
          </div>
        </div>

        <form onSubmit={handleSubmit} className="space-y-4">
          <div>
            <label className="mb-1 block text-xs font-medium uppercase tracking-wide text-zinc-400">
              Ubuntu 20 Username
            </label>
            <input
              type="text"
              autoComplete="username"
              value={username}
              onChange={(e) => setUsername(e.target.value)}
              disabled={loading || !configLoaded}
              placeholder="e.g. ysc"
              className="w-full rounded-md border border-zinc-700 bg-zinc-950 px-3 py-2 text-sm text-zinc-100 focus:border-sky-500 focus:outline-none disabled:opacity-50"
            />
          </div>

          <div>
            <label className="mb-1 block text-xs font-medium uppercase tracking-wide text-zinc-400">
              Password
            </label>
            <input
              type="password"
              autoComplete="current-password"
              value={password}
              onChange={(e) => setPassword(e.target.value)}
              disabled={loading || !configLoaded}
              placeholder="••••••••"
              className="w-full rounded-md border border-zinc-700 bg-zinc-950 px-3 py-2 text-sm text-zinc-100 focus:border-sky-500 focus:outline-none disabled:opacity-50"
            />
          </div>

          {error && (
            <div className="rounded-md border border-red-800/80 bg-red-950/60 px-3 py-2 text-xs text-red-300">
              {error}
            </div>
          )}

          <button
            type="submit"
            disabled={loading || !configLoaded}
            className="w-full rounded-md bg-sky-600 py-2.5 text-sm font-semibold text-white transition hover:bg-sky-500 disabled:cursor-not-allowed disabled:opacity-50"
          >
            {loading ? "Verifying SSH Credentials..." : "Connect & Sign In"}
          </button>
        </form>
      </div>
    </div>
  );
}

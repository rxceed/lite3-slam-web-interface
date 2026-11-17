"use client";

import { useEffect, useState } from "react";
import { LoginView } from "@/components/LoginView";
import { MainInterface } from "@/components/MainInterface";
import { SettingsModal } from "@/components/SettingsModal";
import type { AppSettings, SessionCredentials } from "@/lib/rvizConfig";

const OVERRIDE_STORAGE_KEY = "robodog-slam-settings-override";

const FALLBACK_SETTINGS: AppSettings = {
  rosbridgeUrl: "ws://localhost:9090",
  sshHost: "localhost",
  sshPort: 22,
};

export default function Home() {
  // Credentials remain strictly in React memory so every tab open/refresh requires re-login.
  const [session, setSession] = useState<SessionCredentials | null>(null);
  const [defaults, setDefaults] = useState<AppSettings>(FALLBACK_SETTINGS);
  const [settings, setSettings] = useState<AppSettings>(FALLBACK_SETTINGS);
  const [configLoaded, setConfigLoaded] = useState(false);
  const [settingsOpen, setSettingsOpen] = useState(false);

  useEffect(() => {
    let active = true;
    fetch("/api/config", { cache: "no-store" })
      .then((res) => res.json() as Promise<AppSettings>)
      .then((envDefaults) => {
        if (!active) return;
        setDefaults(envDefaults);
        try {
          const raw = localStorage.getItem(OVERRIDE_STORAGE_KEY);
          if (raw) {
            const parsed = JSON.parse(raw) as Partial<AppSettings>;
            setSettings({
              rosbridgeUrl: parsed.rosbridgeUrl || envDefaults.rosbridgeUrl,
              sshHost: parsed.sshHost || envDefaults.sshHost,
              sshPort: Number(parsed.sshPort) || envDefaults.sshPort,
            });
          } else {
            setSettings(envDefaults);
          }
        } catch {
          setSettings(envDefaults);
        }
        setConfigLoaded(true);
      })
      .catch(() => {
        if (active) setConfigLoaded(true);
      });

    return () => {
      active = false;
    };
  }, []);

  const handleSaveSettings = (next: AppSettings) => {
    setSettings(next);
    try {
      localStorage.setItem(OVERRIDE_STORAGE_KEY, JSON.stringify(next));
    } catch {
      // ignore storage quota errors
    }
  };

  const handleResetSettings = () => {
    setSettings(defaults);
    try {
      localStorage.removeItem(OVERRIDE_STORAGE_KEY);
    } catch {
      // ignore storage errors
    }
  };

  return (
    <>
      {!session ? (
        <LoginView
          settings={settings}
          configLoaded={configLoaded}
          onOpenSettings={() => setSettingsOpen(true)}
          onAuthenticated={setSession}
        />
      ) : (
        <MainInterface
          session={session}
          settings={settings}
          onOpenSettings={() => setSettingsOpen(true)}
          onLogout={() => setSession(null)}
        />
      )}

      <SettingsModal
        key={settingsOpen ? `open-${settings.rosbridgeUrl}-${settings.sshHost}-${settings.sshPort}` : "closed"}
        open={settingsOpen}
        current={settings}
        defaults={defaults}
        onSave={handleSaveSettings}
        onReset={handleResetSettings}
        onClose={() => setSettingsOpen(false)}
      />
    </>
  );
}

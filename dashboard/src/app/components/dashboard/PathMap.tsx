"use client";

import { useEffect, useState } from "react";
import type { NavigationSnapshot } from "../../types/telemetry";

// Expire old snapshots even when dashboard polling has stopped.
const MAX_AGE_MS = 2000;
const WIDTH = 280;
const HEIGHT = 150;
const PADDING = 18;

export function PathMap({ navigation }: { navigation?: NavigationSnapshot | null }) {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const timer = window.setInterval(() => setNow(Date.now()), 250);
    return () => window.clearInterval(timer);
  }, []);

  const age = navigation ? now - navigation.timestampMs : Infinity;
  const pose = navigation?.pose;
  const validPose = pose && [pose.x, pose.y, pose.yaw].every(Number.isFinite);
  const fresh = navigation && Number.isFinite(navigation.timestampMs) && age >= -1000 && age <= MAX_AGE_MS;
  const usable = !!fresh && !!validPose;
  const path = usable && Array.isArray(navigation.path) &&
    navigation.path.every((p) => Number.isFinite(p.x) && Number.isFinite(p.y)) ? navigation.path : [];
  const points = usable && pose ? [pose, ...path] : [];
  const minX = points.length ? Math.min(...points.map((p) => p.x)) : 0;
  const maxX = points.length ? Math.max(...points.map((p) => p.x)) : 0;
  const minY = points.length ? Math.min(...points.map((p) => p.y)) : 0;
  const maxY = points.length ? Math.max(...points.map((p) => p.y)) : 0;
  const scale = Math.min((WIDTH - 2 * PADDING) / Math.max(5, maxX - minX),
                         (HEIGHT - 2 * PADDING) / Math.max(5, maxY - minY));
  const project = (x: number, y: number) => ({
    x: WIDTH / 2 + (x - (minX + maxX) / 2) * scale,
    y: HEIGHT / 2 - (y - (minY + maxY) / 2) * scale,
  });
  const car = usable && pose ? project(pose.x, pose.y) : null;
  const status = !navigation ? "WAITING FOR DATA" : !fresh ? "DATA STALE" : !validPose ? "POSITION UNAVAILABLE" : path.length < 2 ? "NO PATH" : "LIVE";

  return (
    <section className="path-map" aria-label="Vehicle position and planned path">
      <div className="path-map__heading"><span>PATH MAP</span><span className={status === "LIVE" ? "path-map__live" : "path-map__status"}>{status}</span></div>
      <div className="path-map__canvas">
        <svg viewBox={`0 0 ${WIDTH} ${HEIGHT}`} role="img" aria-label={usable ? "Current vehicle position and planned path" : status}>
          <defs><pattern id="path-map-grid" width="28" height="28" patternUnits="userSpaceOnUse"><path d="M 28 0 L 0 0 0 28" fill="none" stroke="rgba(255,255,255,.055)" strokeWidth="1" /></pattern></defs>
          <rect width={WIDTH} height={HEIGHT} fill="url(#path-map-grid)" />
          {path.length > 1 && <polyline points={path.map((p) => { const q = project(p.x, p.y); return `${q.x},${q.y}`; }).join(" ")} fill="none" stroke="#8bd8ca" strokeWidth="3" strokeLinecap="round" strokeLinejoin="round" />}
          {car && pose && <g transform={`translate(${car.x} ${car.y}) rotate(${-pose.yaw * 180 / Math.PI})`}><circle r="10" fill="rgba(139,216,202,.14)" /><path d="M 9 0 L -7 -6 L -4 0 L -7 6 Z" fill="#f4f2ea" stroke="#0b0c0a" strokeWidth="1.5" /></g>}
        </svg>
        {!usable && <div className="path-map__empty">{status === "DATA STALE" ? "Awaiting a fresh update" : "Waiting for position and path"}</div>}
      </div>
      <div className="path-map__footer"><span><i /> Planned path</span><span>LOCAL VIEW · m</span></div>
    </section>
  );
}

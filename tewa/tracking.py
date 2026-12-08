"""Moduł śledzenia celów i filtracji Kalmana w układzie ENU."""

from __future__ import annotations

from collections import deque
import math
import threading
from typing import Any, Optional

TRAIL_LENGTH = 80
HQ_POS = (0.0, 0.0, 15.0)
MAX_COAST_SEC = 1.5
RESET_JUMP_M = 3000.0
RESET_GAP_SEC = 5.0


class AxisKalmanFilter:
    """Jednowymiarowy filtr Kalmana (pozycja, prędkość) dla osi ENU."""

    def __init__(self, p0: float, r_var: float = 10000.0, q_accel: float = 9.0) -> None:
        self.p = p0
        self.v = 0.0
        self.p00 = r_var
        self.p01 = 0.0
        self.p11 = 300.0 ** 2
        self.q_accel = q_accel

    def update(self, z_meas: float, dt: float, r_var: float) -> tuple[float, float]:
        if dt > 0.0:
            self.p += self.v * dt
            dt2 = dt * dt
            self.p00 += 2.0 * dt * self.p01 + dt2 * self.p11 + 0.25 * dt2 * dt2 * self.q_accel
            self.p01 += dt * self.p11 + 0.5 * dt2 * dt * self.q_accel
            self.p11 += dt2 * self.q_accel

        innov = z_meas - self.p
        s = self.p00 + r_var
        k0 = self.p00 / s
        k1 = self.p01 / s

        self.p += k0 * innov
        self.v += k1 * innov
        p00 = (1.0 - k0) * self.p00
        p01 = (1.0 - k0) * self.p01
        p11 = self.p11 - k1 * self.p01
        self.p00, self.p01, self.p11 = p00, p01, p11
        return self.p, self.v


def _create_track(msg: dict[str, Any], r_var: float, now_mono: float) -> dict[str, Any]:
    return {
        "radar_id": msg["radar_id"],
        "target_id": msg["target_id"],
        "kf_x": AxisKalmanFilter(msg["x"], r_var=r_var),
        "kf_y": AxisKalmanFilter(msg["y"], r_var=r_var),
        "kf_z": AxisKalmanFilter(msg["z"], r_var=r_var),
        "vr": msg["vr"],
        "samples": 1,
        "last_ts": msg["ts"],
        "last_recv_mono": now_mono,
        "trail": deque([(msg["x"], msg["y"])], maxlen=TRAIL_LENGTH),
        "last": msg,
    }


class TrackerManager:
    """Zarządza rejestrem radarów i śledzonymi celami z wielowątkową synchronizacją."""

    def __init__(self, hq_pos: tuple[float, float, float] = HQ_POS) -> None:
        self.hq_pos = hq_pos
        self.lock = threading.Lock()
        self.radars: dict[int, dict[str, float]] = {}
        self.targets: dict[tuple[int, int], dict[str, Any]] = {}

    def process_message(self, msg: dict[str, Any], now_mono: float) -> Optional[list[tuple[int, int]]]:
        """Przetwarza komunikat JSON z serwera. Zwraca usunięte klucze celów (jeśli wystąpił reset radaru)."""
        with self.lock:
            event = msg.get("event")
            if event == "radar":
                return self._handle_radar(msg)
            if event == "detection":
                self._handle_detection(msg, now_mono)
        return None

    def _handle_radar(self, msg: dict[str, Any]) -> list[tuple[int, int]]:
        r_id = msg["radar_id"]
        if msg.get("active", 0) == 1:
            self.radars[r_id] = {"x": msg["x"], "y": msg["y"], "z": msg["z"]}
            stale_keys = [k for k in self.targets if k[0] == r_id]
            for k in stale_keys:
                self.targets.pop(k, None)
            return stale_keys
        self.radars.pop(r_id, None)
        return []

    def _handle_detection(self, msg: dict[str, Any], now_mono: float) -> None:
        r_id = msg["radar_id"]
        t_id = msg["target_id"]
        key = (r_id, t_id)

        r_pos = self.radars.get(r_id)
        if r_pos is not None:
            dist_r = math.hypot(msg["x"] - r_pos["x"], msg["y"] - r_pos["y"])
        else:
            dist_r = math.hypot(msg["x"], msg["y"])
        r_var = max(30.0, 0.006 * dist_r) ** 2

        track = self.targets.get(key)
        if track is None:
            self.targets[key] = _create_track(msg, r_var, now_mono)
            return

        if msg["ts"] < track["last_ts"]:
            return

        dt = (msg["ts"] - track["last_ts"]) / 1000.0
        jump = math.hypot(msg["x"] - track["kf_x"].p, msg["y"] - track["kf_y"].p)
        if dt > RESET_GAP_SEC or jump > RESET_JUMP_M:
            self.targets[key] = _create_track(msg, r_var, now_mono)
            return

        ex, _ = track["kf_x"].update(msg["x"], dt, r_var)
        ey, _ = track["kf_y"].update(msg["y"], dt, r_var)
        track["kf_z"].update(msg["z"], dt, r_var)
        track["vr"] = 0.3 * msg["vr"] + 0.7 * track["vr"]
        track["samples"] += 1
        track["last_ts"] = msg["ts"]
        track["last_recv_mono"] = now_mono
        track["trail"].append((ex, ey))
        track["last"] = msg

    def clear_trails(self) -> None:
        with self.lock:
            for track in self.targets.values():
                track["trail"].clear()

    def snapshot(self, now_mono: float) -> tuple[dict[int, dict[str, float]], dict[tuple[int, int], dict[str, Any]]]:
        """Zwraca bezpieczną kopię radarów i ekstrapolowanych pozycji celów na chwilę now_mono."""
        with self.lock:
            radars_copy = dict(self.radars)
            targets_copy: dict[tuple[int, int], dict[str, Any]] = {}
            for key, track in self.targets.items():
                dt_coast = min(max(0.0, now_mono - track["last_recv_mono"]), MAX_COAST_SEC)
                px = track["kf_x"].p + track["kf_x"].v * dt_coast
                py = track["kf_y"].p + track["kf_y"].v * dt_coast
                pz = track["kf_z"].p + track["kf_z"].v * dt_coast
                dist_hq = math.sqrt(
                    (px - self.hq_pos[0]) ** 2
                    + (py - self.hq_pos[1]) ** 2
                    + (pz - self.hq_pos[2]) ** 2
                )
                targets_copy[key] = {
                    "radar_id": track["radar_id"],
                    "target_id": track["target_id"],
                    "x": px,
                    "y": py,
                    "z": pz,
                    "vx": track["kf_x"].v,
                    "vy": track["kf_y"].v,
                    "samples": track["samples"],
                    "dist_hq": dist_hq,
                    "vr": track["vr"],
                    "trail": list(track["trail"]),
                }
            return radars_copy, targets_copy

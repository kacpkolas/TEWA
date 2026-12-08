import os
import time
import socket
import json
import math
import threading
from collections import deque
import matplotlib
matplotlib.use("QtAgg")
import matplotlib.pyplot as plt
import matplotlib.animation as animation

from threat_assessment import LinearThreatModel, ObjectState

# Wyłączenie domyślnych skrótów Matplotlib kolidujących z 'R' (home) i 'C' (back)
plt.rcParams["keymap.home"] = []
plt.rcParams["keymap.back"] = []
plt.rcParams["keymap.forward"] = []

UDP_IP = "127.0.0.1"
UDP_PORT = 12346
DEFAULT_RANGE_M = 25000.0
TRAIL_LENGTH = 80
HQ_POS = (0.0, 0.0, 15.0)
MAX_COAST_SEC = 1.5
RESET_JUMP_M = 3000.0
RESET_GAP_SEC = 5.0
THREAT_C_MAX_M = 10000.0
THREAT_TBH_MAX_S = 120.0

threat_model = LinearThreatModel()
defended_asset = ObjectState(position=(HQ_POS[0], HQ_POS[1]), velocity=(0.0, 0.0))

lock = threading.Lock()
radars = {}   # radar_id -> {"x": float, "y": float, "z": float}
targets = {}  # (radar_id, target_id) -> stan filtru Kalmana i ślad

# Stan interakcji UI
ui_state = {
    "selected_type": None,  # "target" | "radar" | None
    "selected_id": None,    # int dla radaru | (radar_id, target_id) dla celu
    "paused": False,
    "pause_mono": None,
    "range_limit": DEFAULT_RANGE_M,
    "reset_view": True,
}


class AxisKalmanFilter:
    """Jednowymiarowy filtr Kalmana (pozycja, prędkość) dla osi ENU."""

    def __init__(self, p0, r_var=10000.0, q_accel=9.0):
        self.p = p0
        self.v = 0.0
        self.p00 = r_var
        self.p01 = 0.0
        self.p11 = 300.0 ** 2
        self.q_accel = q_accel

    def update(self, z_meas, dt, r_var):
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


def _create_track(msg, r_var, now_mono):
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


def udp_listener():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"[GUI] Nasłuchiwanie danych z serwera TEWA na UDP {UDP_IP}:{UDP_PORT}...")

    while True:
        data, _ = sock.recvfrom(2048)
        try:
            msg = json.loads(data.decode("utf-8"))
        except json.JSONDecodeError:
            continue

        now_mono = time.monotonic()
        with lock:
            event = msg.get("event")
            if event == "radar":
                r_id = msg["radar_id"]
                if msg.get("active", 0) == 1:
                    radars[r_id] = {"x": msg["x"], "y": msg["y"], "z": msg["z"]}
                    # Usunięcie starych śladów z tego radaru przy ponownej rejestracji
                    stale_keys = [k for k in targets if k[0] == r_id]
                    for k in stale_keys:
                        targets.pop(k, None)
                    if ui_state["selected_type"] == "target" and ui_state["selected_id"] in stale_keys:
                        ui_state["selected_type"] = None
                        ui_state["selected_id"] = None
                else:
                    radars.pop(r_id, None)

            elif event == "detection":
                r_id = msg["radar_id"]
                t_id = msg["target_id"]
                key = (r_id, t_id)

                r_pos = radars.get(r_id)
                if r_pos is not None:
                    dist_r = math.hypot(msg["x"] - r_pos["x"], msg["y"] - r_pos["y"])
                else:
                    dist_r = math.hypot(msg["x"], msg["y"])
                r_var = max(30.0, 0.006 * dist_r) ** 2

                track = targets.get(key)
                if track is None:
                    targets[key] = _create_track(msg, r_var, now_mono)
                    continue

                if msg["ts"] < track["last_ts"]:
                    continue

                dt = (msg["ts"] - track["last_ts"]) / 1000.0
                jump = math.hypot(msg["x"] - track["kf_x"].p, msg["y"] - track["kf_y"].p)
                if dt > RESET_GAP_SEC or jump > RESET_JUMP_M:
                    targets[key] = _create_track(msg, r_var, now_mono)
                    continue

                ex, _ = track["kf_x"].update(msg["x"], dt, r_var)
                ey, _ = track["kf_y"].update(msg["y"], dt, r_var)
                track["kf_z"].update(msg["z"], dt, r_var)
                track["vr"] = 0.3 * msg["vr"] + 0.7 * track["vr"]
                track["samples"] += 1
                track["last_ts"] = msg["ts"]
                track["last_recv_mono"] = now_mono
                track["trail"].append((ex, ey))
                track["last"] = msg


listener_thread = threading.Thread(target=udp_listener, daemon=True)
listener_thread.start()

plt.style.use("dark_background")
fig = plt.figure(figsize=(14, 8))
fig.canvas.manager.set_window_title("TEWA - Interaktywny Ekran Taktyczny (ENU)")

gs = fig.add_gridspec(1, 2, width_ratios=[1.8, 1.0], left=0.06, right=0.98, top=0.93, bottom=0.09, wspace=0.08)
ax_map = fig.add_subplot(gs[0])
ax_info = fig.add_subplot(gs[1])

COLORS = ["#ff4d4d", "#ffd11a", "#00e676", "#00b0ff", "#e040fb", "#ff9100"]


def set_map_limits(limit):
    ax_map.set_xlim(-limit, limit)
    ax_map.set_ylim(-limit, limit)


set_map_limits(DEFAULT_RANGE_M)
if getattr(fig.canvas, "toolbar", None) is not None:
    fig.canvas.toolbar.update()
    fig.canvas.toolbar.push_current()


def on_scroll(event):
    if event.inaxes != ax_map or event.xdata is None or event.ydata is None:
        return

    if getattr(event, "step", 0) > 0 or event.button == "up":
        scale_factor = 0.8
    elif getattr(event, "step", 0) < 0 or event.button == "down":
        scale_factor = 1.25
    else:
        return

    cur_xlim = ax_map.get_xlim()
    cur_ylim = ax_map.get_ylim()

    new_width = (cur_xlim[1] - cur_xlim[0]) * scale_factor
    new_height = (cur_ylim[1] - cur_ylim[0]) * scale_factor

    if new_width < 500 or new_width > 500000:
        return

    relx = (cur_xlim[1] - event.xdata) / (cur_xlim[1] - cur_xlim[0])
    rely = (cur_ylim[1] - event.ydata) / (cur_ylim[1] - cur_ylim[0])

    ax_map.set_xlim(event.xdata - new_width * (1 - relx), event.xdata + new_width * relx)
    ax_map.set_ylim(event.ydata - new_height * (1 - rely), event.ydata + new_height * rely)
    fig.canvas.draw_idle()


def on_click(event):
    if event.inaxes != ax_map or event.button != 1 or event.xdata is None:
        return

    xlim = ax_map.get_xlim()
    pick_radius = (xlim[1] - xlim[0]) * 0.03

    best_dist = pick_radius
    picked_type = None
    picked_id = None

    with lock:
        now_mono = ui_state["pause_mono"] if ui_state["paused"] and ui_state["pause_mono"] is not None else time.monotonic()
        for key, track in targets.items():
            dt_coast = min(max(0.0, now_mono - track["last_recv_mono"]), MAX_COAST_SEC)
            px = track["kf_x"].p + track["kf_x"].v * dt_coast
            py = track["kf_y"].p + track["kf_y"].v * dt_coast
            d = math.hypot(px - event.xdata, py - event.ydata)
            if d < best_dist:
                best_dist = d
                picked_type = "target"
                picked_id = key

        for r_id, r_pos in radars.items():
            d = math.hypot(r_pos["x"] - event.xdata, r_pos["y"] - event.ydata)
            if d < best_dist:
                best_dist = d
                picked_type = "radar"
                picked_id = r_id

    ui_state["selected_type"] = picked_type
    ui_state["selected_id"] = picked_id
    if ui_state["paused"]:
        render_scene()
    fig.canvas.draw_idle()


def on_key(event):
    if event.key in ("r", "R"):
        ui_state["range_limit"] = DEFAULT_RANGE_M
        ui_state["reset_view"] = True
        set_map_limits(DEFAULT_RANGE_M)
        if ui_state["paused"]:
            render_scene()
    elif event.key in ("+", "=", "-", "_"):
        factor = 0.75 if event.key in ("+", "=") else 1.33
        cx_min, cx_max = ax_map.get_xlim()
        cy_min, cy_max = ax_map.get_ylim()
        cx, cy = (cx_min + cx_max) / 2.0, (cy_min + cy_max) / 2.0
        half_w = (cx_max - cx_min) * 0.5 * factor
        half_h = (cy_max - cy_min) * 0.5 * factor
        if 250.0 <= half_w <= 250000.0:
            ax_map.set_xlim(cx - half_w, cx + half_w)
            ax_map.set_ylim(cy - half_h, cy + half_h)
            ui_state["reset_view"] = False
    elif event.key == " ":
        ui_state["paused"] = not ui_state["paused"]
        ui_state["pause_mono"] = time.monotonic() if ui_state["paused"] else None
    elif event.key in ("c", "C"):
        with lock:
            for t in targets.values():
                t["trail"].clear()
        if ui_state["paused"]:
            render_scene()
    elif event.key == "escape":
        os._exit(0)
    fig.canvas.draw_idle()


def on_close(_event):
    os._exit(0)


fig.canvas.mpl_connect("scroll_event", on_scroll)
fig.canvas.mpl_connect("button_press_event", on_click)
fig.canvas.mpl_connect("key_press_event", on_key)
fig.canvas.mpl_connect("close_event", on_close)


def render_scene():
    if ui_state["reset_view"]:
        cur_xlim = (-DEFAULT_RANGE_M, DEFAULT_RANGE_M)
        cur_ylim = (-DEFAULT_RANGE_M, DEFAULT_RANGE_M)
        ui_state["reset_view"] = False
    else:
        cur_xlim = ax_map.get_xlim()
        cur_ylim = ax_map.get_ylim()

    ax_map.clear()
    ax_info.clear()

    ax_map.set_facecolor("#0b131e")
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.set_autoscale_on(False)
    ax_map.set_xlim(cur_xlim)
    ax_map.set_ylim(cur_ylim)
    ax_map.grid(True, color="#1c3144", linestyle="--", linewidth=0.7)
    ax_map.set_xlabel("East - X [m]")
    ax_map.set_ylabel("North - Y [m]")
    ax_map.set_title("Mapa Taktyczna ENU | Scroll: Zoom | Klik: Wybierz | R: Reset | Spacja: Pauza | Esc: Wyjdź")

    # Okręgi odległości wokół HQ (co 5 km do 50 km)
    for r in range(5000, 55000, 5000):
        circle = plt.Circle((0, 0), r, color="#1f4068", fill=False, linestyle=":", linewidth=1.0)
        ax_map.add_patch(circle)
        ax_map.text(0, r + 300, f"{r // 1000} km", color="#4f86c6", fontsize=8, ha="center")

    # Jednostka Główna (HQ)
    ax_map.scatter([0], [0], marker="s", s=110, color="#00ffcc", zorder=5, label="HQ (0, 0, 15m)")
    ax_map.text(350, -850, "HQ", color="#00ffcc", fontweight="bold", fontsize=9)

    now_mono = ui_state["pause_mono"] if ui_state["paused"] and ui_state["pause_mono"] is not None else time.monotonic()
    with lock:
        radars_copy = dict(radars)
        targets_copy = {}
        for key, track in targets.items():
            dt_coast = min(max(0.0, now_mono - track["last_recv_mono"]), MAX_COAST_SEC)
            px = track["kf_x"].p + track["kf_x"].v * dt_coast
            py = track["kf_y"].p + track["kf_y"].v * dt_coast
            pz = track["kf_z"].p + track["kf_z"].v * dt_coast
            dist_hq = math.sqrt((px - HQ_POS[0]) ** 2 + (py - HQ_POS[1]) ** 2 + (pz - HQ_POS[2]) ** 2)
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

    # Radary
    for idx, (r_id, r_pos) in enumerate(sorted(radars_copy.items())):
        ax_map.scatter(
            [r_pos["x"]], [r_pos["y"]],
            marker="^", s=100, color="#3399ff", zorder=5,
            label="Radar" if idx == 0 else ""
        )
        ax_map.text(r_pos["x"] + 350, r_pos["y"] + 350, f"R{r_id}", color="#66b3ff", fontsize=9)

        if ui_state["selected_type"] == "radar" and ui_state["selected_id"] == r_id:
            ax_map.scatter([r_pos["x"]], [r_pos["y"]], s=320, facecolors="none", edgecolors="#ffffff", linewidths=1.5, zorder=7)

    # Cele i ślady
    info_lines = [
        "=== TELEMETRIA JEDNOSTKI GŁÓWNEJ ===",
        "Pozycja HQ     : (0.0, 0.0, 15.0) m",
        f"Aktywne radary : {len(radars_copy)}",
        f"Śledzone cele  : {len(targets_copy)}",
        "-" * 42,
        "",
    ]

    multi_radar_ids = {}
    for _, t_id in targets_copy:
        multi_radar_ids[t_id] = multi_radar_ids.get(t_id, 0) + 1

    for idx, (key, t_data) in enumerate(sorted(targets_copy.items())):
        r_id, t_id = key
        color = COLORS[idx % len(COLORS)]
        trail = t_data["trail"]
        px, py, pz = t_data["x"], t_data["y"], t_data["z"]

        if trail:
            smooth_line = trail + [(px, py)]
            xs, ys = zip(*smooth_line)
            ax_map.plot(xs, ys, linestyle="-", alpha=0.5, color=color, linewidth=1.4)
            if len(trail) > 1:
                txs, tys = zip(*trail)
                ax_map.scatter(txs[:-1], tys[:-1], s=8, alpha=0.3, color=color)

        label_str = f"R{r_id}:#{t_id}" if multi_radar_ids.get(t_id, 1) > 1 else f"#{t_id}"
        ax_map.scatter([px], [py], s=75, color=color, zorder=6)
        ax_map.text(px + 400, py + 400, label_str, color=color, fontweight="bold", fontsize=10)

        is_selected = ui_state["selected_type"] == "target" and ui_state["selected_id"] == key
        if is_selected:
            ax_map.scatter([px], [py], s=340, facecolors="none", edgecolors="#ffffff", linewidths=1.6, zorder=7)

        threat = threat_model.evaluate(
            defended_asset,
            ObjectState(position=(px, py), velocity=(t_data["vx"], t_data["vy"])),
            c_max=THREAT_C_MAX_M,
            tbh_max=THREAT_TBH_MAX_S,
        )
        t_data["threat"] = threat
        m = threat.metrics
        sc = threat.scores

        # Wizualizacja punktu CPA oraz odcinka DCPA dla obiektów zbliżających się
        if t_data["samples"] >= 2 and m.tcpa_status == "APPROACHING" and m.tcpa <= 600.0:
            cpa_x, cpa_y = m.cpa
            alpha_cpa = 0.75 if is_selected else 0.3
            ax_map.plot([px, cpa_x], [py, cpa_y], linestyle="--", linewidth=1.0, color=color, alpha=alpha_cpa, zorder=4)
            ax_map.scatter([cpa_x], [cpa_y], marker="x", s=55, color=color, alpha=alpha_cpa, zorder=5)
            if is_selected:
                ax_map.plot([cpa_x, HQ_POS[0]], [cpa_y, HQ_POS[1]], linestyle=":", linewidth=1.2, color="#ffffff", alpha=0.7, zorder=4)

        dist_km = t_data["dist_hq"] / 1000.0
        if m.tcpa_status == "APPROACHING":
            if sc.combined_score >= 0.7 or (dist_km < 10.0 and t_data["vr"] < 0):
                status = "ALARM (WYSOKIE ZAGROŻENIE)"
            else:
                status = "ZBLIŻANIE DO CPA"
        elif m.tcpa_status == "PAST_CPA":
            status = "CPA MINIĘTY / ODDALANIE"
        elif m.tcpa_status == "AT_CPA":
            status = "W PUNKCIE CPA"
        else:
            status = "BRAK RUCHU WZGL."

        tbh_str = f"{m.tbh:6.1f} s" if math.isfinite(m.tbh) else "   N/D  "
        cpaiuot_str = f"{m.cpaiuot:6.1f} s" if math.isfinite(m.cpaiuot) else "   N/D  "
        marker_sel = " [WYBRANY]" if is_selected else ""
        info_lines.extend([
            f"CEL #{t_id}{marker_sel} (Radar {r_id})",
            f"  ENU (X,Y,Z) : ({px:7.0f}, {py:7.0f}, {pz:5.0f}) m",
            f"  Dystans HQ  : {t_data['dist_hq']:8.1f} m ({dist_km:.2f} km)",
            f"  Prędkość Vr : {t_data['vr']:+7.1f} m/s",
            f"  DCPA / TCPA : {m.dcpa:7.0f} m / {m.tcpa:+6.1f} s",
            f"  TBH/CPAIUOT : {tbh_str} / {cpaiuot_str}",
            f"  Ocena [0-1] : CPA={sc.score_cpa:.2f} TBH={sc.score_tbh:.2f}",
            f"  Status      : {status}",
            "",
        ])

    if ui_state["selected_type"] == "radar" and ui_state["selected_id"] in radars_copy:
        r_id = ui_state["selected_id"]
        r = radars_copy[r_id]
        dist_r_hq = math.hypot(r["x"], r["y"])
        info_lines.extend([
            "=" * 42,
            f"SZCZEGÓŁY RADARU #{r_id}:",
            f"  Pozycja ENU : ({r['x']:.1f}, {r['y']:.1f}, {r['z']:.1f}) m",
            f"  Odległość od HQ: {dist_r_hq:.1f} m",
        ])
    elif ui_state["selected_type"] == "target" and ui_state["selected_id"] in targets_copy:
        key = ui_state["selected_id"]
        t_data = targets_copy[key]
        m = t_data["threat"].metrics
        sc = t_data["threat"].scores
        tbh_ins = f"{m.tbh:.1f} s" if math.isfinite(m.tbh) else "N/D"
        cpaiuot_ins = f"{m.cpaiuot:.1f} s" if math.isfinite(m.cpaiuot) else "N/D"
        info_lines.extend([
            "=" * 42,
            f"INSPEKCJA CELU #{t_data['target_id']} (Radar {t_data['radar_id']}):",
            f"  CPA (X, Y)  : ({m.cpa[0]:.0f}, {m.cpa[1]:.0f}) m",
            f"  d_CPA / DCPA: {m.d_cpa:.1f} m / {m.dcpa:.1f} m",
            f"  TCPA / TBH  : {m.tcpa:+.1f} s / {tbh_ins}",
            f"  CPAIUOT     : {cpaiuot_ins}",
            f"  Score_CPA   : {sc.score_cpa:.3f} | Score_TBH: {sc.score_tbh:.3f}",
            f"  Długość śladu: {len(t_data['trail'])} próbek",
        ])

    ax_map.legend(loc="upper right", facecolor="#0b131e", edgecolor="#1f4068")

    ax_info.set_facecolor("#0b131e")
    ax_info.axis("off")
    ax_info.text(
        0.02, 0.98, "\n".join(info_lines),
        va="top", ha="left", family="monospace", fontsize=9.5, color="#e0e6ed"
    )


def update_plot(_frame):
    if ui_state["paused"]:
        return
    render_scene()


ani = animation.FuncAnimation(fig, update_plot, interval=50, cache_frame_data=False)
plt.show()
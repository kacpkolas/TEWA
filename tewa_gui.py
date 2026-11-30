import os
import socket
import json
import math
import threading
from collections import deque
import matplotlib
matplotlib.use("QtAgg")
import matplotlib.pyplot as plt
import matplotlib.animation as animation

UDP_IP = "127.0.0.1"
UDP_PORT = 12346
DEFAULT_RANGE_M = 25000.0
TRAIL_LENGTH = 80

lock = threading.Lock()
radars = {}   # radar_id -> {"x": float, "y": float, "z": float}
targets = {}  # target_id -> {"trail": deque([(x, y)]), "last": dict}

# Stan interakcji UI
ui_state = {
    "selected_type": None,  # "target" | "radar" | None
    "selected_id": None,
    "paused": False,
    "range_limit": DEFAULT_RANGE_M,
    "reset_view": True,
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

        with lock:
            event = msg.get("event")
            if event == "radar":
                r_id = msg["radar_id"]
                if msg.get("active", 0) == 1:
                    radars[r_id] = {"x": msg["x"], "y": msg["y"], "z": msg["z"]}
                else:
                    radars.pop(r_id, None)

            elif event == "detection":
                t_id = msg["target_id"]
                if t_id not in targets:
                    targets[t_id] = {
                        "trail": deque(maxlen=TRAIL_LENGTH),
                        "last": msg,
                    }
                targets[t_id]["trail"].append((msg["x"], msg["y"]))
                targets[t_id]["last"] = msg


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
        for t_id, t_data in targets.items():
            last = t_data["last"]
            d = math.hypot(last["x"] - event.xdata, last["y"] - event.ydata)
            if d < best_dist:
                best_dist = d
                picked_type = "target"
                picked_id = t_id

        for r_id, r_pos in radars.items():
            d = math.hypot(r_pos["x"] - event.xdata, r_pos["y"] - event.ydata)
            if d < best_dist:
                best_dist = d
                picked_type = "radar"
                picked_id = r_id

    ui_state["selected_type"] = picked_type
    ui_state["selected_id"] = picked_id
    fig.canvas.draw_idle()


def on_key(event):
    if event.key in ("r", "R"):
        ui_state["range_limit"] = DEFAULT_RANGE_M
        set_map_limits(DEFAULT_RANGE_M)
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
    elif event.key == " ":
        ui_state["paused"] = not ui_state["paused"]
    elif event.key in ("c", "C"):
        with lock:
            for t in targets.values():
                t["trail"].clear()
    elif event.key == "escape":
        os._exit(0)
    fig.canvas.draw_idle()


def on_close(_event):
    os._exit(0)


fig.canvas.mpl_connect("scroll_event", on_scroll)
fig.canvas.mpl_connect("button_press_event", on_click)
fig.canvas.mpl_connect("key_press_event", on_key)
fig.canvas.mpl_connect("close_event", on_close)


def update_plot(_frame):
    if ui_state["paused"]:
        return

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

    with lock:
        radars_copy = dict(radars)
        targets_copy = {
            k: {"trail": list(v["trail"]), "last": dict(v["last"])}
            for k, v in targets.items()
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

    for idx, (t_id, t_data) in enumerate(sorted(targets_copy.items())):
        color = COLORS[idx % len(COLORS)]
        trail = t_data["trail"]
        last = t_data["last"]

        if len(trail) > 1:
            xs, ys = zip(*trail)
            ax_map.plot(xs, ys, linestyle="-", alpha=0.45, color=color, linewidth=1.2)
            ax_map.scatter(xs[:-1], ys[:-1], s=10, alpha=0.35, color=color)

        ax_map.scatter([last["x"]], [last["y"]], s=75, color=color, zorder=6)
        ax_map.text(last["x"] + 400, last["y"] + 400, f"#{t_id}", color=color, fontweight="bold", fontsize=10)

        if ui_state["selected_type"] == "target" and ui_state["selected_id"] == t_id:
            ax_map.scatter([last["x"]], [last["y"]], s=340, facecolors="none", edgecolors="#ffffff", linewidths=1.6, zorder=7)

        dist_km = last["dist_hq"] / 1000.0
        approaching = last["vr"] < 0
        if approaching and dist_km < 10.0:
            status = "ALARM (BLISKO HQ)"
        elif approaching:
            status = "ZBLIŻANIE"
        else:
            status = "ODDALANIE"

        marker_sel = " [WYBRANY]" if (ui_state["selected_type"] == "target" and ui_state["selected_id"] == t_id) else ""
        info_lines.extend([
            f"CEL #{t_id}{marker_sel} (Radar {last['radar_id']})",
            f"  ENU (X,Y,Z) : ({last['x']:7.0f}, {last['y']:7.0f}, {last['z']:5.0f}) m",
            f"  Dystans HQ  : {last['dist_hq']:8.1f} m ({dist_km:.2f} km)",
            f"  Prędkość Vr : {last['vr']:+7.1f} m/s",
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
        t_id = ui_state["selected_id"]
        last = targets_copy[t_id]["last"]
        tti_str = f"{last['dist_hq'] / abs(last['vr']):.1f} s" if last["vr"] < -1.0 else "N/D (oddala się)"
        info_lines.extend([
            "=" * 42,
            f"INSPEKCJA CELU #{t_id}:",
            f"  Szac. czas do HQ (TTI): {tti_str}",
            f"  Długość śladu: {len(targets_copy[t_id]['trail'])} próbek",
        ])

    ax_map.legend(loc="upper right", facecolor="#0b131e", edgecolor="#1f4068")

    ax_info.set_facecolor("#0b131e")
    ax_info.axis("off")
    ax_info.text(
        0.02, 0.98, "\n".join(info_lines),
        va="top", ha="left", family="monospace", fontsize=9.5, color="#e0e6ed"
    )


ani = animation.FuncAnimation(fig, update_plot, interval=200, cache_frame_data=False)
plt.show()
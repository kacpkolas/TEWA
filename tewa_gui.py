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
from matplotlib.collections import LineCollection
from matplotlib.colors import to_rgba
from matplotlib.patches import FancyBboxPatch, Rectangle
from matplotlib.ticker import FuncFormatter
from matplotlib.widgets import Button

from threat_assessment import LinearThreatModel, ObjectState

# Wyłączenie domyślnych skrótów Matplotlib kolidujących z 'R' (home), 'H' (home) i 'C' (back)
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

# Paleta kolorystyczna interfejsu C2 / PPI
BG_FIG = "#060b12"
BG_MAP = "#08111c"
BG_CARD = "#0c1726"
BG_CARD_ALT = "#102034"
BG_CARD_ALARM = "#1e1017"
BORDER_SUBTLE = "#1b334d"
BORDER_ACTIVE = "#38bdf8"
BORDER_ALARM = "#ff4d4d"
TEXT_PRIMARY = "#e6f1ff"
TEXT_MUTED = "#7e9bb8"
ACCENT_HQ = "#00f5d4"
ACCENT_RADAR = "#38bdf8"
ACCENT_GOOD = "#00e676"
ACCENT_WARN = "#ffd11a"
ACCENT_ALARM = "#ff4d4d"

COLORS = ["#ff5c5c", "#ffd166", "#06d6a0", "#38bdf8", "#c77dff", "#ff9f1c"]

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
    "show_help": False,
    "range_limit": DEFAULT_RANGE_M,
    "reset_view": True,
}

HELP_SECTIONS = [
    ("UKŁAD I PODSTAWY", ACCENT_RADAR, [
        ("ENU (X, Y, Z)", "pozycja [m]: X=Wschód(+), Y=Północ(+), Z=Wys.(+)"),
        ("HQ", "Jednostka Główna (chroniona) w punkcie (0, 0, 15 m)"),
        ("Vr [m/s]", "prędkość radialna: (-) zbliża się, (+) oddala się"),
    ]),
    ("PARAMETRY ZBLIŻENIA (THREAT EVALUATION)", ACCENT_HQ, [
        ("CPA", "punkt na przewidywanej trasie celu najbliżej HQ"),
        ("DCPA [m]", "min. dystans od HQ w CPA (im mniej, tym gorzej)"),
        ("d_CPA [m]", "dystans z obecnej pozycji celu do punktu CPA"),
        ("TCPA [s]", "czas do CPA: > 0 zbliża się; < 0 już się oddala"),
        ("CPAIUOT [s]", "czas dolotu z CPA do HQ po skręcie o 90° (DCPA/V)"),
        ("TBH [s]", "Time Before Hit — czas do uderzenia (TCPA+CPAIUOT)"),
    ]),
    ("OCENA ZAGROŻENIA [0.00 - 1.00]", ACCENT_WARN, [
        ("Skala [0 - 1]", "0.00 = brak ryzyka, 1.00 = najwyższe zagrożenie"),
        ("Score_CPA", "ocena wg DCPA względem progu 10 km"),
        ("Score_TBH", "ocena wg TBH względem 120 s (dla TCPA<0: 0.00)"),
    ]),
    ("STEROWANIE", TEXT_MUTED, [
        ("Scroll / +,-", "płynne przybliżanie i oddalanie widoku mapy"),
        ("Lewy klik", "wybór celu lub radaru i podgląd szczegółów"),
        ("R / C", "R: reset widoku (±25 km) | C: wyczyść ślady"),
        ("Spacja/H/Esc", "Spacja: pauza | H (F1): pomoc | Esc: wyjście"),
    ]),
]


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
fig = plt.figure(figsize=(14.5, 8.4), facecolor=BG_FIG)
fig.canvas.manager.set_window_title("TEWA - Taktyczny Ekran Oceny Zagrożeń (ENU)")

gs = fig.add_gridspec(1, 2, width_ratios=[1.72, 1.08], left=0.055, right=0.985, top=0.91, bottom=0.075, wspace=0.045)
ax_map = fig.add_subplot(gs[0])
ax_info = fig.add_subplot(gs[1])

# Nagłówek i pasek skrótów na poziomie okna
fig.text(
    0.055, 0.955,
    "TEWA  //  TAKTYCZNY EKRAN PPI & OCENA ZAGROŻEŃ (ENU)",
    fontsize=12.5, fontweight="bold", color=TEXT_PRIMARY, va="center", ha="left",
)
header_status_text = fig.text(
    0.58, 0.955,
    "LIVE  •  RADARY: 0  •  CELE: 0",
    fontsize=9.5, family="monospace", fontweight="bold", color=ACCENT_GOOD, va="center", ha="left",
)
fig.text(
    0.50, 0.018,
    "Scroll / +,- : Zoom   •   Klik : Wybierz obiekt   •   R : Reset (±25 km)   •   C : Wyczyść ślady   •   Spacja : Pauza   •   H : Pomoc   •   Esc : Wyjdź",
    fontsize=8.8, color=TEXT_MUTED, va="center", ha="center",
)

ax_help_btn = fig.add_axes([0.885, 0.935, 0.10, 0.042])
btn_help = Button(ax_help_btn, "Help (H)", color="#102236", hovercolor="#1c3c5e")
btn_help.label.set_color(TEXT_PRIMARY)
btn_help.label.set_fontsize(9.5)
btn_help.label.set_fontweight("bold")
for spine in ax_help_btn.spines.values():
    spine.set_edgecolor(BORDER_ACTIVE)
    spine.set_linewidth(1.0)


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
    ui_state["reset_view"] = False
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
        render_scene()
    elif event.key in ("c", "C"):
        with lock:
            for t in targets.values():
                t["trail"].clear()
        if ui_state["paused"]:
            render_scene()
    elif event.key in ("h", "H", "f1"):
        toggle_help()
        return
    elif event.key == "escape":
        os._exit(0)
    fig.canvas.draw_idle()


def toggle_help(_event=None):
    ui_state["show_help"] = not ui_state["show_help"]
    btn_help.label.set_text("Telemetria (H)" if ui_state["show_help"] else "Help (H)")
    if ui_state["paused"]:
        render_scene()
    fig.canvas.draw_idle()


btn_help.on_clicked(toggle_help)


def on_close(_event):
    os._exit(0)


fig.canvas.mpl_connect("scroll_event", on_scroll)
fig.canvas.mpl_connect("button_press_event", on_click)
fig.canvas.mpl_connect("key_press_event", on_key)
fig.canvas.mpl_connect("close_event", on_close)


def _threat_color(score):
    if score >= 0.7:
        return ACCENT_ALARM
    if score >= 0.35:
        return ACCENT_WARN
    return ACCENT_GOOD


def _draw_card(ax, x, y, w, h, facecolor=BG_CARD, edgecolor=BORDER_SUBTLE, linewidth=1.0, rounding=0.014):
    patch = FancyBboxPatch(
        (x, y), w, h,
        boxstyle=f"round,pad=0.0,rounding_size={rounding}",
        facecolor=facecolor, edgecolor=edgecolor, linewidth=linewidth,
        transform=ax.transAxes, zorder=1,
    )
    ax.add_patch(patch)
    return patch


def _draw_score_bar(ax, x, y, w, h, value, label):
    clamped = max(0.0, min(1.0, value))
    bar_color = _threat_color(clamped)
    ax.text(x, y + h * 0.5, label, fontsize=8.0, family="monospace", color=TEXT_MUTED, va="center", ha="left", transform=ax.transAxes, zorder=3)

    track_x = x + 0.19
    track_w = max(0.05, w - 0.31)
    ax.add_patch(Rectangle((track_x, y), track_w, h, facecolor="#142438", edgecolor="#1e3652", linewidth=0.6, transform=ax.transAxes, zorder=2))
    if clamped > 0.0:
        ax.add_patch(Rectangle((track_x, y), track_w * clamped, h, facecolor=bar_color, edgecolor="none", alpha=0.9, transform=ax.transAxes, zorder=3))
    ax.text(track_x + track_w + 0.018, y + h * 0.5, f"{clamped:.2f}", fontsize=8.2, family="monospace", fontweight="bold", color=bar_color, va="center", ha="left", transform=ax.transAxes, zorder=3)


def _render_radar_scope(radars_copy, targets_copy, cur_xlim, cur_ylim):
    ax_map.clear()
    ax_map.set_facecolor(BG_MAP)
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.set_autoscale_on(False)
    ax_map.set_xlim(cur_xlim)
    ax_map.set_ylim(cur_ylim)

    for spine in ax_map.spines.values():
        spine.set_edgecolor(BORDER_SUBTLE)
        spine.set_linewidth(1.2)

    span = cur_xlim[1] - cur_xlim[0]
    ax_map.xaxis.set_major_formatter(FuncFormatter(lambda v, _p: "0" if abs(v) < 1e-3 else (f"{v / 1000:.0f} km" if span >= 5000 else f"{v:.0f} m")))
    ax_map.yaxis.set_major_formatter(FuncFormatter(lambda v, _p: "0" if abs(v) < 1e-3 else (f"{v / 1000:.0f} km" if span >= 5000 else f"{v:.0f} m")))
    ax_map.tick_params(colors=TEXT_MUTED, labelsize=8.3)
    ax_map.grid(True, color="#122438", linestyle="--", linewidth=0.6, alpha=0.8)
    ax_map.set_xlabel("East - X", fontsize=9.2, color=TEXT_MUTED, labelpad=6)
    ax_map.set_ylabel("North - Y", fontsize=9.2, color=TEXT_MUTED, labelpad=6)

    # Główne osie i promienie azymutalne co 45°
    ax_map.axhline(0, color="#16324f", linewidth=0.8, zorder=1)
    ax_map.axvline(0, color="#16324f", linewidth=0.8, zorder=1)
    diag = 50000.0 / math.sqrt(2.0)
    ax_map.plot([-diag, diag], [-diag, diag], color="#0e2238", linewidth=0.65, linestyle=":", zorder=1)
    ax_map.plot([-diag, diag], [diag, -diag], color="#0e2238", linewidth=0.65, linestyle=":", zorder=1)

    # Okręgi odległości wokół HQ (co 5 km do 50 km) + strefa zagrożenia 10 km
    for r in range(5000, 55000, 5000):
        is_major = (r % 10000 == 0)
        is_threat_ring = (r == int(THREAT_C_MAX_M))
        ring_color = "#6b2530" if is_threat_ring else ("#1e4268" if is_major else "#132c47")
        ring_style = "--" if is_threat_ring else (":" if not is_major else "-.")
        ring_alpha = 0.75 if is_threat_ring else (0.7 if is_major else 0.45)
        ax_map.add_patch(plt.Circle((0, 0), r, color=ring_color, fill=False, linestyle=ring_style, linewidth=1.0 if is_major else 0.8, alpha=ring_alpha, zorder=1))
        if is_major:
            lx = r * 0.7071
            if cur_xlim[0] < lx < cur_xlim[1] and cur_ylim[0] < lx < cur_ylim[1]:
                ax_map.text(lx, lx, f"{r // 1000} km", color="#5a8bbd" if not is_threat_ring else "#b85c67", fontsize=7.8, ha="center", va="center",
                            bbox=dict(boxstyle="round,pad=0.15", facecolor=BG_MAP, edgecolor="none", alpha=0.85), clip_on=True, zorder=2)

    # Oznaczenia kierunków świata na obrzeżu zasięgu 25 km
    comp_offset = DEFAULT_RANGE_M * 0.94
    for cx, cy, lbl in [(0, comp_offset, "N 000°"), (comp_offset, 0, "E 090°"), (0, -comp_offset, "S 180°"), (-comp_offset, 0, "W 270°")]:
        ax_map.text(cx, cy, lbl, color="#3b638c", fontsize=8.0, fontweight="bold", ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.18", facecolor=BG_MAP, edgecolor="none", alpha=0.8), clip_on=True, zorder=2)

    # Jednostka Główna (HQ) z poświatą
    ax_map.scatter([0], [0], marker="s", s=260, color=ACCENT_HQ, alpha=0.16, zorder=4)
    ax_map.scatter([0], [0], marker="s", s=105, color=ACCENT_HQ, edgecolors="#ffffff", linewidths=0.8, zorder=6, label="HQ (0, 0, 15m)")
    ax_map.text(0, -span * 0.028, "HQ", color=ACCENT_HQ, fontweight="bold", fontsize=8.5, ha="center", va="top",
                bbox=dict(boxstyle="round,pad=0.18", facecolor=BG_MAP, edgecolor=ACCENT_HQ, linewidth=0.7, alpha=0.85), clip_on=True, zorder=7)

    # Radary
    for idx, (r_id, r_pos) in enumerate(sorted(radars_copy.items())):
        rx, ry = r_pos["x"], r_pos["y"]
        ax_map.scatter([rx], [ry], marker="^", s=240, color=ACCENT_RADAR, alpha=0.18, zorder=4)
        ax_map.scatter([rx], [ry], marker="^", s=95, color=ACCENT_RADAR, edgecolors="#ffffff", linewidths=0.7, zorder=6, label="Radar" if idx == 0 else "")
        ax_map.text(rx + span * 0.015, ry + span * 0.015, f"R{r_id}", color="#93d5ff", fontsize=8.5, fontweight="bold",
                    bbox=dict(boxstyle="round,pad=0.16", facecolor=BG_MAP, edgecolor=ACCENT_RADAR, linewidth=0.6, alpha=0.85), clip_on=True, zorder=7)

        if ui_state["selected_type"] == "radar" and ui_state["selected_id"] == r_id:
            ax_map.scatter([rx], [ry], s=360, facecolors="none", edgecolors="#ffffff", linewidths=1.6, zorder=8)

    # Cele, zanikające ślady (LineCollection), wektory kursu i CPA
    multi_radar_ids = {}
    for _, t_id in targets_copy:
        multi_radar_ids[t_id] = multi_radar_ids.get(t_id, 0) + 1

    for idx, (key, t_data) in enumerate(sorted(targets_copy.items())):
        r_id, t_id = key
        color = COLORS[idx % len(COLORS)]
        trail = t_data["trail"]
        px, py = t_data["x"], t_data["y"]
        m = t_data["threat"].metrics
        sc = t_data["threat"].scores
        is_selected = ui_state["selected_type"] == "target" and ui_state["selected_id"] == key
        is_alarm = (m.tcpa_status == "APPROACHING") and (sc.combined_score >= 0.7 or (t_data["dist_hq"] < 10000.0 and t_data["vr"] < 0))

        # Zanikający ślad fosforowy
        pts = trail + [(px, py)] if trail else [(px, py)]
        if len(pts) >= 2:
            segs = [[pts[i], pts[i + 1]] for i in range(len(pts) - 1)]
            n_seg = len(segs)
            base_rgba = to_rgba(color)
            seg_colors = [(base_rgba[0], base_rgba[1], base_rgba[2], 0.08 + 0.77 * ((i + 1) / n_seg)) for i in range(n_seg)]
            seg_widths = [0.8 + 1.4 * ((i + 1) / n_seg) for i in range(n_seg)]
            lc = LineCollection(segs, colors=seg_colors, linewidths=seg_widths, capstyle="round", zorder=4)
            ax_map.add_collection(lc)

        # Wektor kursu / prędkości (15 s do przodu)
        speed = math.hypot(t_data["vx"], t_data["vy"])
        if t_data["samples"] >= 2 and speed > 1.0:
            lead_sec = 15.0
            ax_map.plot([px, px + t_data["vx"] * lead_sec], [py, py + t_data["vy"] * lead_sec],
                        color=color, linewidth=1.2, alpha=0.8, zorder=5)

        # Poświata alarmowa oraz znacznik celu
        if is_alarm:
            ax_map.scatter([px], [py], s=260, facecolors="none", edgecolors=ACCENT_ALARM, linewidths=1.4, linestyle="--", alpha=0.85, zorder=6)
        ax_map.scatter([px], [py], s=180, color=color, alpha=0.22, zorder=5)
        ax_map.scatter([px], [py], s=70, color=color, edgecolors="#ffffff", linewidths=0.8, zorder=7)

        label_str = f"R{r_id}:#{t_id}" if multi_radar_ids.get(t_id, 1) > 1 else f"#{t_id}"
        ax_map.text(
            px + span * 0.016, py + span * 0.016, label_str,
            color=color, fontweight="bold", fontsize=9.0,
            bbox=dict(boxstyle="round,pad=0.2", facecolor=BG_MAP, edgecolor=ACCENT_ALARM if is_alarm else color, linewidth=0.8, alpha=0.88),
            clip_on=True, zorder=8,
        )

        if is_selected:
            ax_map.scatter([px], [py], s=380, facecolors="none", edgecolors="#ffffff", linewidths=1.8, zorder=9)

        # Wizualizacja punktu CPA oraz odcinka DCPA
        if t_data["samples"] >= 2 and m.tcpa_status == "APPROACHING" and m.tcpa <= 600.0:
            cpa_x, cpa_y = m.cpa
            alpha_cpa = 0.85 if is_selected else 0.35
            ax_map.plot([px, cpa_x], [py, cpa_y], linestyle="--", linewidth=1.1, color=color, alpha=alpha_cpa, zorder=4)
            ax_map.scatter([cpa_x], [cpa_y], marker="x", s=65, color=color, linewidths=1.6, alpha=alpha_cpa, zorder=6)
            if is_selected:
                ax_map.plot([cpa_x, HQ_POS[0]], [cpa_y, HQ_POS[1]], linestyle=":", linewidth=1.3, color="#ffffff", alpha=0.8, zorder=5)
                if m.dcpa >= span * 0.04:
                    mid_x, mid_y = 0.5 * (cpa_x + HQ_POS[0]), 0.5 * (cpa_y + HQ_POS[1])
                    ax_map.text(mid_x, mid_y, f"DCPA {m.dcpa:.0f} m", color="#ffffff", fontsize=7.8, ha="center", va="center",
                                bbox=dict(boxstyle="round,pad=0.16", facecolor=BG_MAP, edgecolor="#ffffff", linewidth=0.6, alpha=0.85), clip_on=True, zorder=8)

    leg = ax_map.legend(loc="upper right", facecolor=BG_CARD, edgecolor=BORDER_SUBTLE, fontsize=8.5, framealpha=0.92)
    for text in leg.get_texts():
        text.set_color(TEXT_PRIMARY)


def _render_help_panel():
    ax_info.clear()
    ax_info.set_facecolor(BG_FIG)
    ax_info.set_xlim(0.0, 1.0)
    ax_info.set_ylim(0.0, 1.0)
    ax_info.axis("off")

    _draw_card(ax_info, 0.0, 0.0, 1.0, 1.0, facecolor=BG_CARD, edgecolor=BORDER_ACTIVE, linewidth=1.1)
    ax_info.text(0.04, 0.96, "POMOC  //  OCENA ZAGROŻEŃ (TEWA)", fontsize=10.8, fontweight="bold", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
    ax_info.text(0.04, 0.922, "Naciśnij H lub kliknij 'Telemetria (H)', aby wrócić do danych na żywo", fontsize=8.2, color=TEXT_MUTED, va="top", ha="left", transform=ax_info.transAxes, zorder=3)

    y_cur = 0.875
    for title, accent, items in HELP_SECTIONS:
        ax_info.plot([0.04, 0.96], [y_cur, y_cur], color=BORDER_SUBTLE, linewidth=0.8, transform=ax_info.transAxes, zorder=2)
        y_cur -= 0.022
        ax_info.text(0.04, y_cur, title, fontsize=8.8, fontweight="bold", color=accent, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
        y_cur -= 0.030
        for term, desc in items:
            ax_info.text(0.045, y_cur, f"• {term}:", fontsize=7.8, family="monospace", fontweight="bold", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
            ax_info.text(0.295, y_cur, desc, fontsize=7.6, color="#c2d6eb", va="top", ha="left", transform=ax_info.transAxes, zorder=3)
            y_cur -= 0.036
        y_cur -= 0.012


def _render_telemetry_panel(radars_copy, targets_copy):
    ax_info.clear()
    ax_info.set_facecolor(BG_FIG)
    ax_info.set_xlim(0.0, 1.0)
    ax_info.set_ylim(0.0, 1.0)
    ax_info.axis("off")

    # Karta HQ (góra)
    _draw_card(ax_info, 0.0, 0.885, 1.0, 0.115, facecolor=BG_CARD, edgecolor=BORDER_SUBTLE, linewidth=1.0)
    status_lbl = "PAUZA" if ui_state["paused"] else "LIVE"
    status_col = ACCENT_WARN if ui_state["paused"] else ACCENT_GOOD
    ax_info.text(0.035, 0.965, "TELEMETRIA JEDNOSTKI GŁÓWNEJ (HQ)", fontsize=9.8, fontweight="bold", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
    ax_info.text(0.965, 0.965, status_lbl, fontsize=8.5, family="monospace", fontweight="bold", color=status_col, va="top", ha="right",
                 bbox=dict(boxstyle="round,pad=0.22", facecolor=BG_MAP, edgecolor=status_col, linewidth=0.9), transform=ax_info.transAxes, zorder=3)
    ax_info.text(0.035, 0.918, f"HQ: (0, 0, 15) m   |   Aktywne radary: {len(radars_copy)}   |   Śledzone cele: {len(targets_copy)}",
                 fontsize=8.3, family="monospace", color=TEXT_MUTED, va="top", ha="left", transform=ax_info.transAxes, zorder=3)

    has_inspection = (
        (ui_state["selected_type"] == "radar" and ui_state["selected_id"] in radars_copy)
        or (ui_state["selected_type"] == "target" and ui_state["selected_id"] in targets_copy)
    )
    bottom_limit = 0.205 if has_inspection else 0.01
    avail_h = 0.865 - bottom_limit

    if not targets_copy:
        _draw_card(ax_info, 0.0, bottom_limit, 1.0, avail_h, facecolor=BG_CARD, edgecolor=BORDER_SUBTLE, linewidth=0.9)
        ax_info.text(0.5, bottom_limit + avail_h * 0.55, "Oczekiwanie na wykrycia celów...", fontsize=10.0, fontweight="bold", color=TEXT_MUTED, ha="center", va="center", transform=ax_info.transAxes, zorder=3)
        ax_info.text(0.5, bottom_limit + avail_h * 0.43, f"Nasłuch UDP: {UDP_IP}:{UDP_PORT}", fontsize=8.5, family="monospace", color="#4e6b88", ha="center", va="center", transform=ax_info.transAxes, zorder=3)
    else:
        sorted_items = list(enumerate(sorted(targets_copy.items())))
        max_cards = 3 if has_inspection else 4
        visible_items = sorted_items[:max_cards]
        hidden_count = len(sorted_items) - len(visible_items)
        footer_h = 0.035 if hidden_count > 0 else 0.0
        gap = 0.015
        card_h = min(0.215, (avail_h - footer_h - gap * (len(visible_items) - 1)) / len(visible_items))
        compact = card_h < 0.165

        y_top = 0.865
        for idx, (key, t_data) in visible_items:
            r_id, t_id = key
            color = COLORS[idx % len(COLORS)]
            m = t_data["threat"].metrics
            sc = t_data["threat"].scores
            dist_km = t_data["dist_hq"] / 1000.0
            is_selected = ui_state["selected_type"] == "target" and ui_state["selected_id"] == key

            if m.tcpa_status == "APPROACHING":
                if sc.combined_score >= 0.7 or (dist_km < 10.0 and t_data["vr"] < 0):
                    badge_txt, badge_col = "ALARM", ACCENT_ALARM
                else:
                    badge_txt, badge_col = "ZBLIŻANIE", ACCENT_WARN
            elif m.tcpa_status == "PAST_CPA":
                badge_txt, badge_col = "CPA MINIĘTY", TEXT_MUTED
            elif m.tcpa_status == "AT_CPA":
                badge_txt, badge_col = "W PUNKCIE CPA", ACCENT_WARN
            else:
                badge_txt, badge_col = "BRAK RUCHU", TEXT_MUTED

            card_y = y_top - card_h
            bg = BG_CARD_ALARM if badge_txt == "ALARM" else (BG_CARD_ALT if is_selected else BG_CARD)
            edge = "#ffffff" if is_selected else (BORDER_ALARM if badge_txt == "ALARM" else BORDER_SUBTLE)
            lw = 1.5 if (is_selected or badge_txt == "ALARM") else 0.9
            _draw_card(ax_info, 0.0, card_y, 1.0, card_h, facecolor=bg, edgecolor=edge, linewidth=lw)

            # Lewy pasek akcentu koloru celu
            ax_info.add_patch(Rectangle((0.008, card_y + 0.012), 0.010, card_h - 0.024, facecolor=color, edgecolor="none", transform=ax_info.transAxes, zorder=2))

            # Nagłówek karty celu
            sel_mark = "  [WYBRANY]" if is_selected else ""
            ax_info.text(0.035, y_top - 0.016, f"CEL #{t_id}  (R{r_id}){sel_mark}", fontsize=9.2, fontweight="bold", color=color, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
            ax_info.text(0.968, y_top - 0.016, badge_txt, fontsize=7.6, family="monospace", fontweight="bold", color=badge_col, va="top", ha="right",
                         bbox=dict(boxstyle="round,pad=0.18", facecolor=BG_MAP, edgecolor=badge_col, linewidth=0.8), transform=ax_info.transAxes, zorder=3)

            tbh_str = f"{m.tbh:.1f} s" if math.isfinite(m.tbh) else "N/D"
            cpaiuot_str = f"{m.cpaiuot:.1f} s" if math.isfinite(m.cpaiuot) else "N/D"
            px, py, pz = t_data["x"], t_data["y"], t_data["z"]

            row_step = 0.029 if compact else 0.033
            y_r1 = y_top - 0.052
            ax_info.text(0.035, y_r1, f"ENU: ({px:6.0f},{py:6.0f},{pz:4.0f})m", fontsize=7.9, family="monospace", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
            ax_info.text(0.56, y_r1, f"Dyst: {dist_km:5.2f} km  Vr: {t_data['vr']:+6.1f}m/s", fontsize=7.9, family="monospace", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)

            y_r2 = y_r1 - row_step
            ax_info.text(0.035, y_r2, f"DCPA: {m.dcpa:6.0f} m   TCPA: {m.tcpa:+6.1f} s", fontsize=7.9, family="monospace", color="#cfe3f7", va="top", ha="left", transform=ax_info.transAxes, zorder=3)
            ax_info.text(0.56, y_r2, f"TBH: {tbh_str:>7}  CPAIUOT: {cpaiuot_str:>6}", fontsize=7.9, family="monospace", color="#cfe3f7", va="top", ha="left", transform=ax_info.transAxes, zorder=3)

            # Paski postępu Score_CPA i Score_TBH
            bar_y = card_y + 0.016
            bar_h = 0.016
            _draw_score_bar(ax_info, 0.035, bar_y, 0.44, bar_h, sc.score_cpa, "Score_CPA")
            _draw_score_bar(ax_info, 0.525, bar_y, 0.44, bar_h, sc.score_tbh, "Score_TBH")

            y_top = card_y - gap

        if hidden_count > 0:
            ax_info.text(0.5, bottom_limit + 0.012, f"+ {hidden_count} kolejne cele poza listą (kliknij na mapie, aby podejrzeć)",
                         fontsize=8.0, color=TEXT_MUTED, ha="center", va="center", transform=ax_info.transAxes, zorder=3)

    # Karta inspekcji wybranego obiektu (dół)
    if ui_state["selected_type"] == "radar" and ui_state["selected_id"] in radars_copy:
        r_id = ui_state["selected_id"]
        r = radars_copy[r_id]
        dist_r_hq = math.hypot(r["x"], r["y"])
        _draw_card(ax_info, 0.0, 0.0, 1.0, 0.185, facecolor=BG_CARD_ALT, edgecolor=ACCENT_RADAR, linewidth=1.2)
        ax_info.text(0.035, 0.158, f"INSPEKCJA RADARU #{r_id}", fontsize=9.2, fontweight="bold", color=ACCENT_RADAR, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
        ax_info.text(0.035, 0.112, f"Pozycja ENU     : ({r['x']:.1f}, {r['y']:.1f}, {r['z']:.1f}) m", fontsize=8.3, family="monospace", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
        ax_info.text(0.035, 0.068, f"Odległość od HQ : {dist_r_hq:.1f} m", fontsize=8.3, family="monospace", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
    elif ui_state["selected_type"] == "target" and ui_state["selected_id"] in targets_copy:
        t_data = targets_copy[ui_state["selected_id"]]
        m = t_data["threat"].metrics
        sc = t_data["threat"].scores
        tbh_ins = f"{m.tbh:.1f} s" if math.isfinite(m.tbh) else "N/D"
        cpaiuot_ins = f"{m.cpaiuot:.1f} s" if math.isfinite(m.cpaiuot) else "N/D"
        _draw_card(ax_info, 0.0, 0.0, 1.0, 0.185, facecolor=BG_CARD_ALT, edgecolor=BORDER_ACTIVE, linewidth=1.2)
        ax_info.text(0.035, 0.160, f"INSPEKCJA CELU #{t_data['target_id']}  (Radar {t_data['radar_id']})", fontsize=9.2, fontweight="bold", color=BORDER_ACTIVE, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
        ax_info.text(0.035, 0.118, f"CPA (X, Y)   : ({m.cpa[0]:.0f}, {m.cpa[1]:.0f}) m   |   Ślad: {len(t_data['trail'])} próbek", fontsize=8.1, family="monospace", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
        ax_info.text(0.035, 0.078, f"d_CPA / DCPA : {m.d_cpa:.1f} m / {m.dcpa:.1f} m   |   TCPA: {m.tcpa:+.1f} s", fontsize=8.1, family="monospace", color=TEXT_PRIMARY, va="top", ha="left", transform=ax_info.transAxes, zorder=3)
        ax_info.text(0.035, 0.038, f"TBH / CPAIUOT: {tbh_ins} / {cpaiuot_ins}   |   Score: {sc.score_cpa:.3f} / {sc.score_tbh:.3f}", fontsize=8.1, family="monospace", color="#cfe3f7", va="top", ha="left", transform=ax_info.transAxes, zorder=3)


def render_scene():
    if ui_state["reset_view"]:
        cur_xlim = (-DEFAULT_RANGE_M, DEFAULT_RANGE_M)
        cur_ylim = (-DEFAULT_RANGE_M, DEFAULT_RANGE_M)
        ui_state["reset_view"] = False
    else:
        cur_xlim = ax_map.get_xlim()
        cur_ylim = ax_map.get_ylim()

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

    max_score = 0.0
    for t_data in targets_copy.values():
        threat = threat_model.evaluate(
            defended_asset,
            ObjectState(position=(t_data["x"], t_data["y"]), velocity=(t_data["vx"], t_data["vy"])),
            c_max=THREAT_C_MAX_M,
            tbh_max=THREAT_TBH_MAX_S,
        )
        t_data["threat"] = threat
        if threat.scores.combined_score > max_score:
            max_score = threat.scores.combined_score

    mode_str = "PAUZA" if ui_state["paused"] else ("ALARM" if max_score >= 0.7 else "LIVE")
    mode_col = ACCENT_WARN if ui_state["paused"] else (ACCENT_ALARM if max_score >= 0.7 else ACCENT_GOOD)
    header_status_text.set_text(f"{mode_str}  •  RADARY: {len(radars_copy)}  •  CELE: {len(targets_copy)}")
    header_status_text.set_color(mode_col)

    _render_radar_scope(radars_copy, targets_copy, cur_xlim, cur_ylim)
    if ui_state["show_help"]:
        _render_help_panel()
    else:
        _render_telemetry_panel(radars_copy, targets_copy)


def update_plot(_frame):
    if ui_state["paused"]:
        return
    render_scene()


ani = animation.FuncAnimation(fig, update_plot, interval=50, cache_frame_data=False)
plt.show()

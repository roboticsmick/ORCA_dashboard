#!/usr/bin/env python3
"""
ORCA Dashboard — Generic ROS2 Terminal Monitor
https://github.com/roboticsmick/ORCA_dashboard

Config-driven curses dashboard for any ROS2 robot. All topics, panels, fields,
thresholds, and ASCII art are defined in a YAML file — no code changes needed
to adapt it to a new robot.

Usage:
    python3 orca_dashboard.py                              # uses config.yaml next to script
    python3 orca_dashboard.py --config configs/orca_engineer.yaml

Controls:
    q           Quit
    Ctrl+A D    Detach screen session
    screen -r orca-dashboard    Reattach
"""

import argparse
import collections
import curses
import json
import os
import socket
import subprocess
import threading
import time
from pathlib import Path

import math
import random

import yaml

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    _HAS_ROS2 = True
except ImportError:
    _HAS_ROS2 = False


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------

DEFAULTS = {
    "robot": {
        "name": "ROS2 ROBOT",
        "subtitle": "",
        "ascii_art": [],
    },
    "ros": {
        "domain_id": 0,
        "stale_warn_s": 3.0,
        "stale_lost_s": 10.0,
    },
    "display": {
        "refresh_hz": 1.0,
    },
    "topics": [],
    "panels": {"left": [], "right": []},
}


def load_config(path: str) -> dict:
    with open(path) as f:
        user = yaml.safe_load(f) or {}
    cfg = dict(DEFAULTS)
    for k, v in user.items():
        if isinstance(v, dict) and k in cfg and isinstance(cfg[k], dict):
            cfg[k] = {**cfg[k], **v}
        else:
            cfg[k] = v
    return cfg


# ---------------------------------------------------------------------------
# Field helpers
# ---------------------------------------------------------------------------

def _dig(data, path: str):
    """Dot-notation access into nested dict. Returns None if missing."""
    cur = data
    for key in path.split("."):
        if not isinstance(cur, dict):
            return None
        cur = cur.get(key)
        if cur is None:
            return None
    return cur


def _format_value(raw, row_cfg: dict) -> str:
    scale = row_cfg.get("scale", 1.0)
    fmt   = row_cfg.get("fmt", "{}")
    unit  = row_cfg.get("unit", "")
    try:
        v    = float(raw) * scale
        text = fmt.format(v)
    except (ValueError, TypeError):
        text = str(raw)
    return f"{text} {unit}".strip() if unit else text


def _value_colour(raw, row_cfg: dict, C_OK, C_WARN, C_ERR):
    """Choose colour based on threshold config keys."""
    ok_values  = row_cfg.get("ok_values")
    err_values = row_cfg.get("err_values")
    str_raw    = str(raw)

    if err_values and str_raw in [str(v) for v in err_values]:
        return C_ERR
    if ok_values is not None:
        return C_OK if str_raw in [str(v) for v in ok_values] else C_ERR

    try:
        v = float(raw) * row_cfg.get("scale", 1.0)
    except (ValueError, TypeError):
        return C_OK

    if "err_above" in row_cfg and v >= row_cfg["err_above"]:
        return C_ERR
    if "err_below" in row_cfg and v <= row_cfg["err_below"]:
        return C_ERR
    if "warn_above" in row_cfg and v >= row_cfg["warn_above"]:
        return C_WARN
    if "warn_below" in row_cfg and v <= row_cfg["warn_below"]:
        return C_WARN
    return C_OK


# ---------------------------------------------------------------------------
# Curses helpers
# ---------------------------------------------------------------------------

def _addstr(scr, row, col, text, attr=0):
    max_y, max_x = scr.getmaxyx()
    if row < 0 or row >= max_y or col < 0 or col >= max_x:
        return
    spare = max_x - col
    if spare <= 0:
        return
    try:
        scr.addstr(row, col, text[:spare], attr)
    except curses.error:
        pass


def _hline(scr, row, col, char, length):
    max_y, max_x = scr.getmaxyx()
    if row < 0 or row >= max_y:
        return
    try:
        scr.hline(row, col, char, min(length, max_x - col))
    except curses.error:
        pass


# ---------------------------------------------------------------------------
# ROS2 node
# ---------------------------------------------------------------------------

class DashboardNode(Node):
    def __init__(self, topic_defs, state, lock):
        super().__init__("orca_dashboard")
        self._state = state
        self._lock  = lock
        for tdef in topic_defs:
            key   = tdef["key"]
            topic = tdef["topic"]
            self.create_subscription(
                String, topic,
                lambda msg, k=key: self._cb(msg, k),
                10,
            )

    def _cb(self, msg, key):
        now = time.time()
        with self._lock:
            try:
                self._state["data"][key] = json.loads(msg.data)
            except (json.JSONDecodeError, TypeError):
                self._state["data"][key] = msg.data
            self._state["last_update"][key] = now
            self._state["hz"].setdefault(key, collections.deque(maxlen=20)).append(now)


def _refresh_nodes(state, lock, stop_event):
    while not stop_event.is_set():
        try:
            result = subprocess.run(
                ["ros2", "node", "list"],
                capture_output=True, text=True, timeout=4,
            )
            nodes = [n.strip() for n in result.stdout.splitlines() if n.strip()]
        except Exception:
            nodes = ["(error querying nodes)"]
        with lock:
            state["node_list"] = nodes
        stop_event.wait(5.0)


# ---------------------------------------------------------------------------
# Topic rate
# ---------------------------------------------------------------------------

def _hz(timestamps):
    if len(timestamps) < 2:
        return 0.0
    elapsed = timestamps[-1] - timestamps[0]
    return 0.0 if elapsed <= 0 else (len(timestamps) - 1) / elapsed


def _age(last_update: dict, key: str):
    t = last_update.get(key)
    return None if t is None else time.monotonic() - t


# ---------------------------------------------------------------------------
# Panel renderer
# ---------------------------------------------------------------------------

def _draw_panel(scr, row, col, width, panel_cfg, snap, colours):
    C_SEC, C_LBL, C_OK, C_WARN, C_ERR = colours
    stale_warn = snap["stale_warn"]
    stale_lost = snap["stale_lost"]

    title     = panel_cfg.get("title", "PANEL")
    title_str = f"\u2500\u2500 {title} "
    _addstr(scr, row, col, title_str, C_SEC)
    _hline(scr, row, col + len(title_str), curses.ACS_HLINE, width - len(title_str))
    row += 1

    label_width = panel_cfg.get("label_width", 18)

    for row_cfg in panel_cfg.get("rows", []):
        label     = row_cfg.get("label", "")
        topic_key = row_cfg.get("topic", "")
        field     = row_cfg.get("field", "")

        age  = _age(snap["last_update"], topic_key)
        data = snap["data"].get(topic_key)

        label_str = f"  {(label + ':'):<{label_width}}"
        _addstr(scr, row, col, label_str, C_LBL)
        val_col = col + len(label_str)

        if age is None:
            _addstr(scr, row, val_col, "(WAITING...)", C_WARN)
        elif age > stale_lost:
            _addstr(scr, row, val_col, f"LOST ({age:.0f}s ago)", C_ERR | curses.A_BOLD)
        elif age > stale_warn:
            _addstr(scr, row, val_col, f"STALE ({age:.0f}s ago)", C_WARN)
        else:
            raw = _dig(data, field) if (isinstance(data, dict) and field) else (
                data if not field else None
            )
            if raw is None:
                _addstr(scr, row, val_col, "----", C_WARN)
            else:
                text   = _format_value(raw, row_cfg)
                colour = _value_colour(raw, row_cfg, C_OK, C_WARN, C_ERR)
                bold   = row_cfg.get("bold_on_err", False) and colour == C_ERR
                _addstr(scr, row, val_col, text, colour | curses.A_BOLD if bold else colour)

        row += 1

    return row


# ---------------------------------------------------------------------------
# Main draw loop
# ---------------------------------------------------------------------------

def _draw(scr, cfg, state, lock):
    curses.curs_set(0)
    scr.nodelay(True)
    curses.start_color()
    curses.use_default_colors()

    # Custom brand colours: #ff0083 (hot pink) and #520e7d (deep purple).
    # curses init_color uses 0-1000 range.
    C_PINK_IDX   = 8
    C_PURPLE_IDX = 9
    if curses.can_change_color() and curses.COLORS >= 16:
        curses.init_color(C_PINK_IDX,   1000,    0,  514)  # #ff0083
        curses.init_color(C_PURPLE_IDX,  321,   55,  490)  # #520e7d
        PINK   = C_PINK_IDX
        PURPLE = C_PURPLE_IDX
    else:
        PINK   = curses.COLOR_MAGENTA
        PURPLE = curses.COLOR_CYAN

    curses.init_pair(1, PINK,                -1)  # ASCII art / header
    curses.init_pair(2, curses.COLOR_GREEN,  -1)  # OK
    curses.init_pair(3, curses.COLOR_YELLOW, -1)  # WARN
    curses.init_pair(4, curses.COLOR_RED,    -1)  # ERR
    curses.init_pair(5, PURPLE,              -1)  # labels / text
    curses.init_pair(6, PINK,                -1)  # section frames

    C_HDR = curses.color_pair(1) | curses.A_BOLD
    C_OK  = curses.color_pair(2)
    C_WARN= curses.color_pair(3)
    C_ERR = curses.color_pair(4)
    C_LBL = curses.color_pair(5)
    C_SEC = curses.color_pair(6) | curses.A_BOLD
    colours = (C_SEC, C_LBL, C_OK, C_WARN, C_ERR)

    robot_cfg   = cfg.get("robot", {})
    ros_cfg     = cfg.get("ros", {})
    disp_cfg    = cfg.get("display", {})
    topic_defs  = cfg.get("topics", [])
    left_panels = cfg.get("panels", {}).get("left", [])
    right_panels= cfg.get("panels", {}).get("right", [])

    ascii_art  = robot_cfg.get("ascii_art", [])
    subtitle   = robot_cfg.get("subtitle", "")
    refresh    = max(0.1, disp_cfg.get("refresh_hz", 1.0))
    stale_warn = ros_cfg.get("stale_warn_s", 3.0)
    stale_lost = ros_cfg.get("stale_lost_s", 10.0)

    hostname   = socket.gethostname()
    domain_id  = os.environ.get("ROS_DOMAIN_ID", str(ros_cfg.get("domain_id", 0)))
    start_time = time.monotonic()

    while True:
        k = scr.getch()
        if k == ord("q"):
            break

        scr.erase()
        max_y, max_x = scr.getmaxyx()

        with lock:
            snap = {
                "data":        dict(state["data"]),
                "last_update": dict(state["last_update"]),
                "hz":          {k: list(v) for k, v in state["hz"].items()},
                "node_list":   list(state.get("node_list", [])),
                "stale_warn":  stale_warn,
                "stale_lost":  stale_lost,
            }

        row = 0

        # Header
        for line in ascii_art:
            _addstr(scr, row, 0, line, C_HDR)
            row += 1
        if subtitle:
            _addstr(scr, row, 2, subtitle, curses.color_pair(1))
            row += 1
        _hline(scr, row, 0, curses.ACS_HLINE, max_x)
        row += 1

        # System bar
        up_s   = int(time.monotonic() - start_time)
        up_str = f"{up_s // 3600:02d}h{(up_s % 3600) // 60:02d}m{up_s % 60:02d}s"
        info   = (f"  Host: {hostname:<20} ROS Domain: {domain_id:<4} "
                  f"Up: {up_str:<12} {time.strftime('%Y-%m-%d %H:%M:%S')}")
        _addstr(scr, row, 0, info, C_LBL)
        row += 1
        _hline(scr, row, 0, curses.ACS_HLINE, max_x)
        row += 1

        col_split  = max(50, max_x // 2)
        panel_top  = row
        left_end   = panel_top
        right_end  = panel_top

        # Left panels
        r = panel_top
        for panel in left_panels:
            r = _draw_panel(scr, r, 0, col_split - 1, panel, snap, colours)
            r += 1
        left_end = r

        # Right panels
        r    = panel_top
        rcol = col_split + 1
        rw   = max_x - rcol - 1
        for panel in right_panels:
            r = _draw_panel(scr, r, rcol, rw, panel, snap, colours)
            r += 1
        right_end = r

        # Bottom section
        bot = max(left_end, right_end) + 1
        _hline(scr, bot, 0, curses.ACS_HLINE, max_x)
        bot += 1

        # Node list
        _addstr(scr, bot, 0, "\u2500\u2500 ROS2 NODES ", C_SEC)
        r = bot + 1
        for n in snap["node_list"] or ["(querying...)"]:
            if r >= max_y - 1:
                break
            colour = C_WARN if n.startswith("(") else C_OK
            _addstr(scr, r, 2, n, colour)
            r += 1

        # Hz table
        hz_col = col_split + 1
        _addstr(scr, bot, hz_col, "\u2500\u2500 TOPIC Hz ", C_SEC)
        tr = bot + 1
        for tdef in topic_defs:
            if tr >= max_y - 1:
                break
            key   = tdef["key"]
            topic = tdef["topic"]
            hz_v  = _hz(snap["hz"].get(key, []))
            age   = _age(snap["last_update"], key)
            if age is None:
                hz_str, tc = "---", C_WARN
            elif age > stale_warn:
                hz_str, tc = "STALE", C_WARN
            else:
                hz_str, tc = f"{hz_v:.1f} Hz", C_OK
            _addstr(scr, tr, hz_col, f"  {topic:<35}", C_LBL)
            _addstr(scr, tr, hz_col + 37, hz_str, tc)
            tr += 1

        # Footer
        footer = ("  q=quit  |  Ctrl+A D = detach  |  "
                  "screen -r orca-dashboard = reattach")
        _addstr(scr, max_y - 1, 0, footer[:max_x - 1], C_LBL)

        scr.refresh()
        time.sleep(1.0 / refresh)


# ---------------------------------------------------------------------------
# Demo mode — fake data, no ROS2 required
# ---------------------------------------------------------------------------

def _demo_thread(topic_defs, state, lock, stop_event):
    """Populate state with plausible fake sensor data every second."""
    t0 = time.time()
    while not stop_event.is_set():
        now = time.time()
        t   = now - t0
        with lock:
            for tdef in topic_defs:
                key = tdef["key"]
                # Generate a small dict of fake numeric fields
                data = {
                    "value":       round(10.0 + 5.0 * math.sin(t * 0.3 + hash(key) % 10), 2),
                    "temperature": round(25.0 + 3.0 * math.sin(t * 0.1), 1),
                    "voltage":     round(12.4 + 0.4 * math.sin(t * 0.2), 2),
                    "current":     round(abs(2.0 + random.gauss(0, 0.2)), 2),
                    "status":      "OK",
                    "mode":        random.choice(["AUTO", "MANUAL"]),
                    "speed_rpm":   round(1200 + 200 * math.sin(t * 0.5), 0),
                    "thrust":      round(50 + 20 * math.sin(t * 0.4 + hash(key) % 5), 1),
                    "lat":         -27.4698 + 0.0001 * math.sin(t * 0.05),
                    "lon":         153.0251 + 0.0001 * math.cos(t * 0.05),
                    "heading":     round((t * 5) % 360, 1),
                    "speed":       round(1.5 + 0.5 * math.sin(t * 0.3), 2),
                    "hdop":        round(0.8 + 0.2 * abs(math.sin(t * 0.1)), 2),
                    "satellites":  int(9 + 3 * abs(math.sin(t * 0.02))),
                }
                state["data"][key] = data
                state["last_update"][key] = time.monotonic()
                state["hz"].setdefault(key, collections.deque(maxlen=20)).append(now)
            state["node_list"] = [
                "/orca/thruster_controller",
                "/orca/nav_node",
                "/orca/battery_monitor",
                "/orca/heartbeat_node",
                "/orca/mission_control",
            ]
        stop_event.wait(1.0)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="ORCA Dashboard — Generic ROS2 Terminal Monitor"
    )
    parser.add_argument(
        "--config", "-c",
        default=str(Path(__file__).parent / "config.yaml"),
        help="YAML config file (default: config.yaml beside this script)",
    )
    parser.add_argument(
        "--demo", action="store_true",
        help="Run with simulated data — no ROS2 required",
    )
    args = parser.parse_args()

    config_path = args.config
    if not Path(config_path).exists():
        config_path = str(Path(__file__).parent / "configs" / "orca_asv.yaml")
    cfg = load_config(config_path)

    topic_defs = cfg.get("topics", [])
    state = {"data": {}, "last_update": {}, "hz": {}, "node_list": []}
    lock  = threading.Lock()
    stop_event = threading.Event()

    if args.demo:
        demo_t = threading.Thread(
            target=_demo_thread, args=(topic_defs, state, lock, stop_event), daemon=True
        )
        demo_t.start()
        try:
            curses.wrapper(lambda scr: _draw(scr, cfg, state, lock))
        finally:
            stop_event.set()
        return

    if not _HAS_ROS2:
        print("rclpy not found — run with --demo for a live preview without ROS2.")
        return

    rclpy.init()
    node     = DashboardNode(topic_defs, state, lock)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    node_thread = threading.Thread(
        target=_refresh_nodes, args=(state, lock, stop_event), daemon=True
    )
    node_thread.start()

    try:
        curses.wrapper(lambda scr: _draw(scr, cfg, state, lock))
    finally:
        stop_event.set()
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

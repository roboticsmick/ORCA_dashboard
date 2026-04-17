# ORCA Dashboard

A generic, config-driven terminal dashboard for ROS2 robots. Displays live topic
data, message rates, and node status in a split-panel curses interface — similar
to `btop` but for your robot. No code changes needed to adapt it to a new
platform: everything is defined in a YAML config file.

Built from experience monitoring the ATLAS UGV and ORCA ASV platforms at
[QUT SAEF](https://research.qut.edu.au/saef/).

---

## What it looks like

```text
╔══════════════════════════════════════════════════════════════════════════════╗
║  ORCA ASV  —  Open Research Control Architecture                           ║
║  Host: m2                   ROS Domain: 0    Up: 00h05m32s   2025-04-17   ║
╠══════════════════╦═══════════════════════════════════════════════════════════╣
║ ── THRUSTERS     ║ ── GPS / NAV                                            ║
║   Port throttle: 24.3 %    ║   Latitude:   -27.4975123°                   ║
║   Port current:   3.1 A    ║   Longitude:  +153.013456°                   ║
║   Stbd throttle: 22.7 %    ║   Heading:      182.34°                      ║
║                             ║   Fix type:   3  (3D FIX)                   ║
║ ── BATTERY        ║   Satellites:  12                                      ║
║   Voltage:       14.8 V    ║   Speed:        0.423 m/s                    ║
║   Current:        8.2 A    ╠══════════════════════════════════════════════╣
║   Power:        121.4 W    ║ ── HEARTBEAT                                 ║
╠══════════════════╬══════════════════════════════════════════════════════════╣
║ ── ROS2 NODES    ║ ── TOPIC Hz                                            ║
║   /orca_control  ║   /orca/thruster/port          10.0 Hz                ║
║   /gps_node      ║   /orca/nav/position            5.0 Hz                ║
╚══════════════════╩══════════════════════════════════════════════════════════╝
  q=quit  |  Ctrl+A D = detach  |  screen -r orca-dashboard = reattach
```

### Colour coding

- Green — data current, values within normal range
- Yellow — data stale (>3s) or value approaching threshold
- Red — data lost (>10s) or value exceeded threshold
- Bold red — fault/error condition (e.g. motor fault flags)

---

## Project goal and status

**Goal:** A drop-in terminal monitor for any ROS2 robot. Point it at your topics
with a YAML file, see live data without writing any code. Future versions will
add matplotlib-based graph panels (rolling plots of RPM, current, GPS track, etc.)
similar to the ATLAS audio visualiser pattern.

**Current build:**

- Single Python script + YAML config — no install, no ROS2 package needed
- Subscribes to any `std_msgs/String` topics carrying JSON payloads
- Dot-notation field paths into nested JSON (e.g. `motor0.speed_rpm`)
- Per-field thresholds: `warn_above`, `err_above`, `warn_below`, `err_below`
- String-match colouring: `ok_values`, `err_values` (for fault codes)
- Numeric scaling before display (e.g. GPS integer coords × 1e-7)
- Live Hz measurement for all subscribed topics
- Background `ros2 node list` refresh
- Left + right panel columns, arbitrary number of panels per side

**Example configs included:**

- `configs/orca_asv.yaml` — 2-thruster ASV (port + starboard ESC)
- `configs/orca_ugv.yaml` — 4-wheel UGV (FL/FR/RL/RR motors via CAN bus)

**Planned:**

- Matplotlib graph panels (rolling plots) in a separate terminal window
- `config.yaml` auto-discovery from current directory
- Colour theme config
- Conditional panels (show/hide based on topic presence)

---

## Requirements

Requirements:

- ROS2 (Jazzy or later)
- Python 3.10+
- `pyyaml` — `pip install pyyaml`
- `screen` — `sudo apt install screen`
- Your robot nodes must publish `std_msgs/String` topics with JSON payloads

> **No PickNik, no SAMBA, no ROS2 workspace build needed.** The dashboard is a
> standalone Python script. It only subscribes to topics — it publishes nothing.

---

## Quick start

```bash
# Clone
git clone https://github.com/roboticsmick/ORCA_dashboard.git
cd ORCA_dashboard

# Install Python dependency
pip install pyyaml

# Make sure ROS2 is sourced
source /opt/ros/jazzy/setup.bash
source ~/your_ws/install/setup.bash   # if using custom packages

# Copy and edit a config for your robot
cp configs/orca_asv.yaml config.yaml
nano config.yaml   # edit topic names and fields to match your robot

# Launch
bash launch_dashboard.sh              # uses config.yaml
# or specify a config directly:
bash launch_dashboard.sh configs/orca_ugv.yaml
```

---

## Config file reference

All configuration lives in a YAML file. The script searches for `config.yaml`
next to itself by default; pass `--config path/to/file.yaml` to override.

### `robot` section

```yaml
robot:
  name: "MY ROBOT"                  # displayed in system bar
  subtitle: "Short description"     # displayed under ASCII art
  ascii_art:                        # list of strings, one per line
    - " ██████  ██████   ██████ "
    - "██    ██ ██   ██ ██      "
```

Generate ASCII art with [patorjk.com/software/taag](https://patorjk.com/software/taag)
(use the "Block" or "ANSI Shadow" fonts), then paste each line as a YAML list entry.
Wrap the whole string in double quotes if it contains special characters.

### `ros` section

```yaml
ros:
  domain_id: 0        # must match ROS_DOMAIN_ID on your robot
  stale_warn_s: 3.0   # seconds before topic turns yellow
  stale_lost_s: 10.0  # seconds before topic turns red
```

### `display` section

```yaml
display:
  refresh_hz: 2.0   # screen redraw rate
```

### `topics` section

```yaml
topics:
  - key: "thruster_port"          # short internal identifier (used in panels)
    topic: "/orca/thruster/port"  # full ROS2 topic name
  - key: "battery"
    topic: "/orca/battery"
```

Every topic you want to monitor or display must be listed here.
The `key` is how you reference it in panel rows.

### `panels` section

Two columns: `left` and `right`. Each column is a list of panels.

```yaml
panels:
  left:
    - title: "THRUSTERS"
      label_width: 16    # optional, default 18
      rows:
        - label: "Port throttle"
          topic: "thruster_port"    # matches a key in topics list
          field: "throttle_pct"     # dot-notation path into JSON
          fmt: "{:.1f}"             # Python format string
          unit: "%"                 # appended after value
```

### Row field options

| Key | Type | Description |
| --- | --- | --- |
| `label` | string | Display name |
| `topic` | string | Topic key from `topics` list |
| `field` | string | Dot-notation path into JSON payload. Omit to display raw message. |
| `fmt` | string | Python format string applied to numeric value. Default: `"{}"` |
| `unit` | string | Appended after formatted value. e.g. `"V"`, `"A"`, `"m/s"` |
| `scale` | float | Multiply raw value by this before formatting. e.g. `1.0e-7` for GPS integer coords |

### Row threshold colouring

All threshold keys are optional and can be combined.

```yaml
# Numeric thresholds
warn_above: 80.0    # value >= 80  → yellow
err_above:  95.0    # value >= 95  → red
warn_below: 14.0    # value <= 14  → yellow
err_below:  12.0    # value <= 12  → red

# String/flag matching (good for fault codes, status enums)
ok_values: ["0x00", "0"]   # if value NOT in list → red
err_values: ["0xFF"]       # if value IN list → red

# Bold when red
bold_on_err: true
```

### Nested JSON fields

Use dot notation to access nested structures:

```yaml
# JSON payload: {"motor0": {"speed_rpm": 120, "fault_flags": "0x00"}}
field: "motor0.speed_rpm"
field: "motor0.fault_flags"
```

---

## Adding a new robot config

1. Copy the closest example config: `cp configs/orca_asv.yaml configs/my_robot.yaml`
2. Change `robot.name` and `robot.subtitle`
3. (Optional) Update `robot.ascii_art` — see ASCII art tip above
4. Edit the `topics` list with your actual ROS2 topic names
5. Edit the `panels` sections to match your robot's data structure
6. Run: `bash launch_dashboard.sh configs/my_robot.yaml`

### Your topics must publish JSON

The dashboard subscribes to `std_msgs/String` and parses the payload as JSON.
If your nodes publish raw strings or other message types, add a thin adapter node
or change your publisher to JSON-encode the data.

**Example publisher (Python):**

```python
import json
from std_msgs.msg import String

msg = String()
msg.data = json.dumps({
    "throttle_pct": 45.2,
    "current_a": 3.1,
    "temp_c": 38.0,
})
self.pub.publish(msg)
```

---

## Launching

### Manual (recommended)

Source your ROS2 environment first, then run the launcher:

```bash
source /opt/ros/jazzy/setup.bash
source ~/your_ws/install/setup.bash

bash launch_dashboard.sh                        # config.yaml
bash launch_dashboard.sh configs/orca_asv.yaml  # specific config
```

The launcher creates a detached `screen` session named `orca-dashboard` and
attaches to it. If the session already exists (e.g. you detached earlier), it
reattaches without restarting.

### Controls

| Key | Action |
| --- | --- |
| `q` | Quit dashboard |
| `Ctrl+A D` | Detach — leave running in background |
| `screen -r orca-dashboard` | Reattach from any SSH session |

### Why not a systemd service?

Curses apps require an interactive PTY. Systemd does not provide one at boot,
so curses fails to initialise when launched as a system service. The screen
session approach works because it runs in the context of your SSH session, which
already has a PTY.

Start your robot's ROS2 nodes as a systemd service, then launch the dashboard
manually after SSH-ing in.

---

## Adapting the ATLAS UGV config

The `configs/orca_ugv.yaml` is modelled on the ATLAS UGV setup:

- Two motor status topics, each carrying `motor0` and `motor1` objects
- `motor_status_a` → front motors (FL = motor0, FR = motor1)
- `motor_status_b` → rear motors (RL = motor0, RR = motor1)
- Aux motor topic for power monitoring
- GPS/Nav split across position, heading, velocity, and accuracy topics

Change the topic names under `topics:` to match your CAN node's output.

---

## File structure

```text
ORCA_dashboard/
├── orca_dashboard.py          # main script — read config, subscribe, render
├── launch_dashboard.sh        # screen session launcher
├── config.yaml                # symlink or copy of your active config (optional)
├── configs/
│   ├── orca_asv.yaml          # 2-thruster ASV example
│   └── orca_ugv.yaml          # 4-wheel UGV example
└── README.md
```

---

## Troubleshooting

### `ModuleNotFoundError: No module named 'yaml'`

```bash
pip install pyyaml
```

### `(WAITING...)` for all topics

Your ROS2 environment isn't sourced, domain ID doesn't match, or the robot nodes
aren't running. Check:

```bash
echo $ROS_DOMAIN_ID
ros2 topic list
ros2 topic echo /your/topic
```

### Dashboard exits immediately

Run directly to see the error:

```bash
python3 orca_dashboard.py --config configs/orca_asv.yaml
```

### `[screen is terminating]`

The Python script crashed before curses initialised. The most common cause is
a missing ROS2 environment. Source it before running the launcher.

### Topic shows `----` instead of a value

The `field` path doesn't match the JSON structure. Echo the topic to check:

```bash
ros2 topic echo /your/topic
```

Then update the `field:` path in your config to match.

---

## Contributing

Configs for new robot types are welcome — open a PR with a new file in `configs/`.
Include a comment header describing the robot and topic structure.

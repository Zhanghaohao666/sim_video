# 3-D Missile Defense Simulation — ROS1 + Gazebo

Translates the 2-D pygame missile-defense demo into a full 3-D simulation
using **ROS1** (Melodic / Noetic) and **Gazebo** (9 / 11).

---

## Architecture

```
┌──────────────────────┐       /launch_ballistic        ┌────────────────────┐
│   launch_cli.py      │ ─────────────────────────────► │ missile_manager.py │
│  (operator terminal) │                                 │                    │
└──────────────────────┘   /intercepted_missile  ◄────── │  • Physics loop    │
                                                         │  • Gazebo spawn    │
                           /missile_states       ──────► │  • SetModelState   │
                                                         └────────────────────┘
                                                                  │
                           /missile_states                        │
                                    ┌────────────────────────────►│
                                    │                             │
                           ┌────────┴───────────┐
                           │  defense_system.py │
                           │                    │
                           │  • Radar sweep     │
                           │  • Launch defense  │
                           │  • 2-phase guid.   │
                           │  • Intercept check │
                           └────────────────────┘
```

### Node descriptions

| Node | Role |
|------|------|
| `missile_manager` | Spawns ballistic missiles in Gazebo, runs projectile-motion physics, publishes positions, removes intercepted/missed missiles |
| `defense_system` | Radar detection, launches and guides defense missiles (ascend → proportional-navigation chase), detonates on proximity |
| `launch_cli` | Interactive / scripted launch terminal |

### Topic map

| Topic | Type | Direction | Purpose |
|-------|------|-----------|---------|
| `/launch_ballistic` | `std_msgs/String` | CLI → manager | JSON `{"height": 55.0}` |
| `/missile_states` | `std_msgs/String` | manager → defense | JSON dict of all ballistic positions |
| `/intercepted_missile` | `std_msgs/String` | defense → manager | Model name of intercepted missile |
| `/defense/intercept_count` | `std_msgs/Int32` | defense → all | Running intercept total |
| `/defense/miss_count` | `std_msgs/Int32` | manager → all | Running miss total |

---

## World Layout

```
Z (altitude)
│
│     ╔══════════╗   (ballistic missiles spawn here, fly left)
│     ║  ENEMY   ║ ──────────────────────────────────────────►
│     ╚══════════╝
│         X=+90
│                              🔵 radar sphere r=100m
│
│   🏛 LAUNCHER
│     X=-80
└────────────────────────────────────────────────────────── X (horizontal)
    -100     -80    -60    -40    -20     0     20    40    60    80   100
```

### Simulation parameters

| Parameter | Value | Notes |
|-----------|-------|-------|
| Gravity | 3.0 m/s² | Reduced for gameplay balance |
| Ballistic horizontal speed | 20 m/s (–X) | Constant |
| Ballistic initial vertical speed | 0 m/s | Pure parabola |
| Defense missile speed | 45 m/s | Constant magnitude |
| Ascend phase duration | 1.5 s | Vertical boost before homing |
| Radar radius | 100 m | Detection sphere around launcher |
| Intercept radius | 4 m | Proximity fuze |

---

## Prerequisites

```bash
# Ubuntu 18.04 (Melodic) or 20.04 (Noetic)
sudo apt install \
  ros-${ROS_DISTRO}-gazebo-ros-pkgs \
  ros-${ROS_DISTRO}-gazebo-ros \
  python3-catkin-tools    # for catkin build
```

---

## Build & Run

### 1. Place the package in your catkin workspace

```bash
# Assuming your workspace is ~/catkin_ws
cp -r missile_defense_ws/src/missile_defense  ~/catkin_ws/src/
```

### 2. Build

```bash
cd ~/catkin_ws
catkin_make          # or: catkin build missile_defense
source devel/setup.bash
```

### 3. Make scripts executable

```bash
chmod +x ~/catkin_ws/src/missile_defense/scripts/*.py
```

### 4. Launch the simulation

```bash
# Terminal 1 – launch everything (Gazebo + nodes)
roslaunch missile_defense missile_defense.launch

# Wait until you see:
#   [missile_manager] Ready.
#   [defense_system]  Ready. Radar active …
```

### 5. Fire missiles

**Option A – Interactive CLI (separate terminal)**

```bash
rosrun missile_defense launch_cli.py
# Then press Enter to launch, or type commands:
#   h 60        → launch at 60 m altitude
#   s 4 2       → salvo of 4 missiles, 2 s apart
#   r           → random salvo
#   q           → quit
```

**Option B – Automated salvo**

```bash
rosrun missile_defense launch_cli.py --count 5 --interval 2.5 --height 65
```

**Option C – Raw rostopic**

```bash
rostopic pub /launch_ballistic std_msgs/String '{"height": 55.0}' --once
```

**Option D – Launch with xterm CLI window**

```bash
roslaunch missile_defense missile_defense.launch launch_cli:=true
```

---

## Monitoring

```bash
# Live missile states (JSON, 50 Hz)
rostopic echo /missile_states

# Score
rostopic echo /defense/intercept_count
rostopic echo /defense/miss_count

# Node graph
rqt_graph

# Topic bandwidth
rostopic bw /missile_states
```

---

## Customisation

Edit the constants at the top of each script:

### `missile_manager.py`

```python
GRAVITY      = 3.0    # m/s² — increase for faster drop
BALLISTIC_VX = -20.0  # m/s  — increase magnitude for faster missiles
SPAWN_X      = 90.0   # m    — spawn distance from centre
```

### `defense_system.py`

```python
RADAR_RADIUS     = 100.0  # m   — detection range
DEFENSE_SPEED    = 45.0   # m/s — defense missile speed
ASCEND_DURATION  = 1.5    # s   — boost phase length
TURN_GAIN        = 3.5    #     — agility (higher = tighter turns)
HIT_RADIUS       = 4.0    # m   — proximity fuze radius
```

---

## Troubleshooting

| Problem | Fix |
|---------|-----|
| `[Errno 111] Connection refused` for Gazebo services | Wait longer after `roslaunch`; Gazebo can take 20–30 s to start |
| Models not appearing | Check `GAZEBO_MODEL_PATH` includes Gazebo default models (`/usr/share/gazebo-*/models`) |
| Python 2 errors | Use ROS Noetic (Python 3) or add `#!/usr/bin/env python2` shebang |
| Defense missile misses | Increase `DEFENSE_SPEED` or decrease `BALLISTIC_VX` |
| Simulation too slow | Reduce `UPDATE_HZ` in both scripts |

---

## Concept mapping: pygame → ROS1/Gazebo

| pygame | ROS1 / Gazebo |
|--------|--------------|
| `screen.fill("black")` | Gazebo world with sky/lighting |
| `pygame.draw.circle(screen, "red", ...)` | Red cylinder SDF model, SetModelState |
| `BallisticMissile.update()` | `BallisticMissileState.update()` in 50 Hz loop |
| `DefenceMissile` (ascend + chase) | `DefenseMissileState` (ascend + proportional nav) |
| `Radar.detect()` | `DefenseSystem._radar_detect()` |
| `pygame.MOUSEBUTTONDOWN` | `/launch_ballistic` ROS topic |
| `Explosion` sprite | Sphere SDF model, auto-deleted after 1.5 s |
| `stopped / missed` counters | `/defense/intercept_count` and `/defense/miss_count` topics |

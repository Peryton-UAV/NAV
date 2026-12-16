# Peryton GCS ↔ drone SLAM link

Newline-delimited JSON over TCP. The drone (`peryton_nav/gcs_bridge`) listens on port **14600**;
Peryton GCS connects (address set in SLAM view → Link). One JSON object per line, UTF-8.
The reference implementation and validator is `ros2_ws/src/peryton_nav/peryton_nav/core/protocol.py`;
`gcs/tests/run_tests.sh` checks the C++ client against it.

All positions are in the **SLAM map frame**: metres, x = east, y = north, z = up. Yaw in degrees,
counter-clockwise from east (ENU).

Safe actions (Hold, Land, RTL) never use this link: QGC sends them over MAVLink, so they keep
working if the companion computer or this link fails.

## Drone → GCS (`"t"` = type)

| t | Fields | When |
|---|---|---|
| `hello` | `protocol` | on connect |
| `state` | `pose {x,y,z,yaw}` or null · `health {state 0/1/2, reason, std, features, rate}` · `nav {mode, message, wp_index, target}` | 10 Hz |
| `trail` | `points [[x,y],...]` (explored path) | 1 Hz |
| `path` | `points [[x,y],...]` (current planned path) | on change |
| `map` | `w, h, res, ox, oy, png` (base64 greyscale PNG: 255 free, 128 unknown, 0 occupied; top row = north edge) | on change, ≤ 0.5 Hz |
| `mission` | `waypoints [{x,y,z,hold,name}]` | on change |
| `nogo` | `zones [{name, points [[x,y],...], zmin, zmax}]` | on change |
| `maps` | `items [{name, saved, size_kb}], active` | on change |
| `ack` | `cmd, ok, msg` | reply to every command |

`nav.mode` is one of `idle`, `goto`, `mission`, `return`, `paused`.

## GCS → drone (`"cmd"`)

| cmd | Fields | Notes |
|---|---|---|
| `hello` | | |
| `goto` | `x, y, z` (`yaw` optional) | z 0.3–120 m. Plans around obstacles and no-go zones. Drone must be airborne. |
| `mission_set` | `waypoints [{x,y,z,hold,name}]` | 1–200 waypoints |
| `mission_start` | | |
| `pause` / `resume` / `cancel` | | cancel puts PX4 in Hold |
| `return_explored` | | fly back along the explored trail |
| `nogo_set` | `zones [{name, points, zmin, zmax}]` | ≥ 3 points each, max 100 zones |
| `map_list` / `map_save {name}` / `map_load {name}` | | a saved site = map + zones + mission |
| `relocalize` | `x, y, yaw` | forwarded to the SLAM backend |

Invalid commands get `ack` with `ok: false` and a reason; nothing is executed.

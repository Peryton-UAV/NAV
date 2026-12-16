"""Peryton GCS link protocol: newline-delimited JSON over TCP (ROS-free).

One JSON object per line, UTF-8. The drone side (gcs_bridge) is the server, the GCS connects.

Drone -> GCS  ("t" = message type)
  state   {pose:{x,y,z,yaw}, health:{state,reason,std,features,rate}, nav:{mode,message,wp_index,target}}
  trail   {points:[[x,y],...]}                 explored trail, ~1 Hz
  path    {points:[[x,y],...]}                 currently planned path
  map     {w,h,res,ox,oy,png}                  occupancy map as base64 PNG (grey: unknown, black: occupied)
  mission {waypoints:[{x,y,z,hold,name}]}
  nogo    {zones:[{name,points:[[x,y],...],zmin,zmax}]}
  maps    {items:[{name,saved,size_kb}], active}
  ack     {cmd, ok, msg}

GCS -> Drone  ("cmd")
  hello | goto {x,y,z,yaw?} | mission_set {waypoints} | mission_start | pause | resume | cancel
  return_explored | nogo_set {zones} | map_list | map_save {name} | map_load {name}
  relocalize {x,y,yaw}
"""
from __future__ import annotations

import base64
import json
import struct
import zlib

PROTOCOL_VERSION = 1
DEFAULT_PORT = 14600

COMMANDS = {"hello", "goto", "mission_set", "mission_start", "pause", "resume", "cancel",
            "return_explored", "nogo_set", "map_list", "map_save", "map_load", "relocalize"}


class ProtocolError(ValueError):
    pass


def encode(msg: dict) -> bytes:
    return (json.dumps(msg, separators=(",", ":"), allow_nan=False) + "\n").encode()


def _num(d: dict, key: str, required: bool = True, default=None) -> float:
    if key not in d:
        if required:
            raise ProtocolError(f"missing '{key}'")
        return default
    v = d[key]
    if not isinstance(v, (int, float)) or isinstance(v, bool) or v != v or abs(v) > 1e6:
        raise ProtocolError(f"'{key}' must be a finite number")
    return float(v)


def _points(raw, min_len: int) -> list[tuple[float, float]]:
    if not isinstance(raw, list) or len(raw) < min_len:
        raise ProtocolError(f"need at least {min_len} points")
    out = []
    for p in raw:
        if not (isinstance(p, list) and len(p) >= 2):
            raise ProtocolError("points must be [x, y]")
        out.append((_num({"v": p[0]}, "v"), _num({"v": p[1]}, "v")))
    return out


def _name(d: dict) -> str:
    n = d.get("name")
    if not isinstance(n, str) or not n.strip() or len(n) > 64:
        raise ProtocolError("'name' must be 1-64 characters")
    if any(c in n for c in "/\\\0") or n.startswith("."):
        raise ProtocolError("'name' contains invalid characters")
    return n.strip()


def parse_command(line: bytes | str) -> dict:
    """Validate one GCS command line. Returns a normalised dict or raises ProtocolError."""
    try:
        d = json.loads(line)
    except (ValueError, UnicodeDecodeError) as e:
        raise ProtocolError(f"bad JSON: {e}") from None
    if not isinstance(d, dict) or d.get("cmd") not in COMMANDS:
        raise ProtocolError(f"unknown command {d.get('cmd') if isinstance(d, dict) else d!r}")
    cmd = d["cmd"]
    out = {"cmd": cmd}
    if cmd == "goto":
        out.update(x=_num(d, "x"), y=_num(d, "y"), z=_num(d, "z"), yaw=_num(d, "yaw", False))
        if not 0.3 <= out["z"] <= 120:
            raise ProtocolError("altitude must be 0.3-120 m")
    elif cmd == "mission_set":
        wps = d.get("waypoints")
        if not isinstance(wps, list) or not 1 <= len(wps) <= 200:
            raise ProtocolError("mission needs 1-200 waypoints")
        out["waypoints"] = []
        for i, w in enumerate(wps):
            if not isinstance(w, dict):
                raise ProtocolError("waypoint must be an object")
            z = _num(w, "z")
            if not 0.3 <= z <= 120:
                raise ProtocolError(f"waypoint {i + 1}: altitude must be 0.3-120 m")
            out["waypoints"].append({"x": _num(w, "x"), "y": _num(w, "y"), "z": z,
                                     "hold": max(0.0, _num(w, "hold", False, 0.0)),
                                     "name": str(w.get("name", f"WP{i + 1}"))[:64]})
    elif cmd == "nogo_set":
        zones = d.get("zones")
        if not isinstance(zones, list) or len(zones) > 100:
            raise ProtocolError("zones must be a list (max 100)")
        out["zones"] = []
        for z in zones:
            if not isinstance(z, dict):
                raise ProtocolError("zone must be an object")
            out["zones"].append({"name": str(z.get("name", "Zone"))[:64],
                                 "points": _points(z.get("points"), 3),
                                 "zmin": _num(z, "zmin", False, -1e5), "zmax": _num(z, "zmax", False, 1e5)})
    elif cmd in ("map_save", "map_load"):
        out["name"] = _name(d)
    elif cmd == "relocalize":
        out.update(x=_num(d, "x"), y=_num(d, "y"), yaw=_num(d, "yaw", False, 0.0))
    return out


def ack(cmd: str, ok: bool, msg: str = "") -> dict:
    return {"t": "ack", "cmd": cmd, "ok": bool(ok), "msg": msg}


class LineBuffer:
    """Splits a TCP byte stream into lines, with a hard cap so a bad client can't exhaust memory."""

    def __init__(self, max_line: int = 256 * 1024):
        self.buf = b""
        self.max_line = max_line

    def feed(self, data: bytes) -> list[bytes]:
        self.buf += data
        *lines, self.buf = self.buf.split(b"\n")
        if len(self.buf) > self.max_line:
            self.buf = b""
            raise ProtocolError("line too long")
        return [ln for ln in lines if ln.strip()]


def occupancy_to_png(width: int, height: int, data) -> bytes:
    """nav_msgs/OccupancyGrid data -> 8-bit greyscale PNG (row 0 = map bottom, so flipped for display).

    free -> 255 (white), unknown -> 128, occupied p% -> 255 * (1 - p/100).
    """
    rows = []
    for y in range(height - 1, -1, -1):
        row = bytearray(b"\x00")  # PNG filter type 0
        base = y * width
        for x in range(width):
            v = data[base + x]
            row.append(128 if v < 0 else int(255 * (1 - min(v, 100) / 100)))
        rows.append(bytes(row))

    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) +
            chunk(b"IDAT", zlib.compress(b"".join(rows), 6)) + chunk(b"IEND", b""))


def map_message(width, height, resolution, origin_x, origin_y, data) -> dict:
    return {"t": "map", "w": width, "h": height, "res": resolution, "ox": origin_x, "oy": origin_y,
            "png": base64.b64encode(occupancy_to_png(width, height, data)).decode()}

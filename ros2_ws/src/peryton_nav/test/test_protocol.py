import base64
import json
import zlib

import pytest

from peryton_nav.core.protocol import (LineBuffer, ProtocolError, encode, map_message, occupancy_to_png,
                                       parse_command)


def test_goto_ok_and_validated():
    c = parse_command(b'{"cmd":"goto","x":1,"y":2.5,"z":1.5}')
    assert c == {"cmd": "goto", "x": 1.0, "y": 2.5, "z": 1.5, "yaw": None}
    for bad in ['{"cmd":"goto","x":1,"y":2}', '{"cmd":"goto","x":"a","y":2,"z":1}',
                '{"cmd":"goto","x":1,"y":2,"z":0}', '{"cmd":"goto","x":1,"y":2,"z":500}',
                '{"cmd":"goto","x":true,"y":2,"z":1}']:
        with pytest.raises(ProtocolError):
            parse_command(bad)


def test_unknown_and_garbage():
    for bad in ['{"cmd":"rm -rf"}', 'not json', '[1,2]', '{"x":1}']:
        with pytest.raises(ProtocolError):
            parse_command(bad)


def test_mission_and_nogo():
    m = parse_command(json.dumps({"cmd": "mission_set", "waypoints": [{"x": 1, "y": 2, "z": 2, "hold": 3}]}))
    assert m["waypoints"][0] == {"x": 1.0, "y": 2.0, "z": 2.0, "hold": 3.0, "name": "WP1"}
    z = parse_command(json.dumps({"cmd": "nogo_set", "zones": [{"name": "rack", "points": [[0, 0], [1, 0], [1, 1]]}]}))
    assert z["zones"][0]["points"] == [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    with pytest.raises(ProtocolError):
        parse_command(json.dumps({"cmd": "nogo_set", "zones": [{"points": [[0, 0], [1, 0]]}]}))


def test_map_names_cannot_escape_folder():
    assert parse_command('{"cmd":"map_save","name":"Warehouse B"}')["name"] == "Warehouse B"
    for bad in ["../etc", "a/b", ".hidden", "", "x" * 65]:
        with pytest.raises(ProtocolError):
            parse_command(json.dumps({"cmd": "map_load", "name": bad}))


def test_line_buffer_splits_and_caps():
    lb = LineBuffer(max_line=100)
    assert lb.feed(b'{"a":1}\n{"b"') == [b'{"a":1}']
    assert lb.feed(b':2}\n\n') == [b'{"b":2}']
    with pytest.raises(ProtocolError):
        lb.feed(b"x" * 200)


def test_encode_rejects_nan():
    assert encode({"t": "ack"}).endswith(b"\n")
    with pytest.raises(ValueError):
        encode({"v": float("nan")})


def test_png_is_valid_and_flipped():
    # 2x2 map: bottom-left free, bottom-right occupied, top row unknown
    png = occupancy_to_png(2, 2, [0, 100, -1, -1])
    assert png.startswith(b"\x89PNG")
    idat = png[png.index(b"IDAT") + 4:png.index(b"IEND") - 8]
    raw = zlib.decompress(idat)
    assert raw == bytes([0, 128, 128, 0, 255, 0])   # top row first (unknown), then bottom (free, occupied)
    msg = map_message(2, 2, 0.05, -1.0, -2.0, [0, 100, -1, -1])
    assert base64.b64decode(msg["png"]) == png and msg["res"] == 0.05

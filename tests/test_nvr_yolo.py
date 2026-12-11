"""`nvr_yolo` — the NVR's YOLO cameras. Each test names the defect it catches.

The defects are the ones this service exists to avoid, or that it could introduce:

  * a box drawn somewhere other than where the detector put it (the reason the service
    exists: Frigate's external events drew boxes on a different frame, 2026-12-11);
  * detection left running on the GPU when Pilot is down or never said "on";
  * a Splunk stream at frame rate on a 500 MB/day shared licence;
  * a /state or /health answered without the token.

NO NETWORK, NO GPU, NO FFMPEG: the control server is exercised on a loopback port with no
workers, and the rest is pure functions over numpy arrays.

Run with nvr_yolo's own venv, which has numpy and OpenCV:
    nvr_yolo/.venv/bin/python -m pytest tests/test_nvr_yolo.py
"""
from __future__ import annotations

import http.client
import json
import sys
import threading
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

# The rest of this suite runs on the system Python, which has no OpenCV (the robot-side code is
# stdlib-only). Skipped there, visibly and with the command, instead of breaking collection.
np = pytest.importorskip("numpy", reason="run with nvr_yolo/.venv/bin/python -m pytest")
pytest.importorskip("cv2", reason="run with nvr_yolo/.venv/bin/python -m pytest")

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "nvr_yolo"))

import nvr_yolo  # noqa: E402 -- after the importorskip guards and the path insert

W, H = 320, 180


def person(bbox, conf=0.9, class_id=0):
    return {"type": "person", "confidence": conf, "bbox": bbox, "class_id": class_id}


# --------------------------------------------------------------------------- #
# The box lands where the detector said, on the frame it was given
# --------------------------------------------------------------------------- #
def test_box_is_drawn_at_the_normalised_coordinates_not_shifted():
    """A box at [0.25, 0.5, 0.75, 1.0] must outline exactly that quarter of THIS frame.
    Catches a swapped x/y, a pixel scale taken from the wrong image size, or xywh read
    as xyxy — any of which is the 'boxes are off' the operator refused."""
    frame = np.zeros((H, W, 3), np.uint8)
    assert nvr_yolo.draw_detections(frame, [person([0.25, 0.5, 0.75, 1.0])]) == 1
    x1, y1, x2, y2 = nvr_yolo.box_pixels([0.25, 0.5, 0.75, 1.0], W, H)
    color = np.array(nvr_yolo.PALETTE_BGR[0])
    # The left and right edges, below the label tab, are the box colour…
    mid_y = (y1 + y2) // 2
    assert (frame[mid_y, x1] == color).all()
    assert (frame[mid_y, x2] == color).all()
    # …and the inside and the outside of the box are untouched.
    assert (frame[mid_y, (x1 + x2) // 2] == 0).all()
    assert (frame[mid_y, x1 - 10] == 0).all()
    assert (frame[mid_y, x2 + 10] == 0).all()
    # Above the box, right of the label tab: untouched too.
    assert (frame[y1 - 10, x2 - 2] == 0).all()


@pytest.mark.parametrize(("bbox", "expected"), [
    ([0.0, 0.0, 1.0, 1.0], (0, 0, W - 1, H - 1)),
    ([-0.5, -1, 2, 3], (0, 0, W - 1, H - 1)),     # clamped, not wrapped or thrown
    ([0.5, 0.5, 0.5, 0.9], None),                 # zero width: not a box
    ([0.6, 0.2, 0.4, 0.8], None),                 # inverted
    ([0.1, 0.2, 0.3], None),                      # wrong length
    ("0.1,0.2,0.3,0.4", None),                    # a string is not a box
    ([0.1, None, 0.3, 0.4], None),
])
def test_box_pixels_clamps_and_refuses_what_is_not_a_box(bbox, expected):
    """A malformed bbox from iacore must be skipped, never crash the detector thread (which
    would silently stop the recording for that robot)."""
    assert nvr_yolo.box_pixels(bbox, W, H) == expected


def test_garbage_objects_are_skipped_and_the_rest_still_drawn():
    frame = np.zeros((H, W, 3), np.uint8)
    objs = ["person", None, {"type": "x"}, person([0.1, 0.1, 0.4, 0.4])]
    assert nvr_yolo.draw_detections(frame, objs) == 1


def test_colours_match_pilots_overlay():
    """Class 0 is #FF3838 in Pilot (AI-VL-frontend src/lib/draw.ts). BGR here, so a person
    must come out (0x38, 0x38, 0xFF) — an RGB/BGR mix-up turns people blue in the NVR."""
    assert nvr_yolo.color_for({"class_id": 0}) == (0x38, 0x38, 0xFF)
    assert nvr_yolo.color_for({"class_id": 20}) == nvr_yolo.color_for({"class_id": 0})


def test_name_hash_matches_the_frontends_for_objects_without_a_class_id():
    """`hashString` in draw.ts is a 32-bit signed rolling hash; Python ints do not overflow,
    so without the wrap a long name would get a different colour than in Pilot."""
    def js_hash(s):   # the frontend's algorithm, transcribed
        h = 0
        for ch in s:
            h = (h * 31 + ord(ch)) & 0xFFFFFFFF
            if h >= 0x80000000:
                h -= 0x100000000
        return abs(h)
    for name in ("person", "a-very-long-custom-class-name-that-overflows", ""):
        assert nvr_yolo._name_hash(name) == js_hash(name)


# --------------------------------------------------------------------------- #
# Off unless a fresh state says on
# --------------------------------------------------------------------------- #
def test_no_state_means_off():
    assert nvr_yolo.YoloState().active(now=0.0) is None


def test_a_stale_state_means_off():
    """Pilot died with YOLO on: detection must stop by itself, not run on the GPU for ever."""
    s = nvr_yolo.YoloState(ttl_s=15)
    s.update(nvr_yolo.parse_state(b'{"enabled": true}'), now=100.0)
    assert s.active(now=110.0) is not None
    assert s.active(now=115.1) is None


def test_enabled_missing_is_off():
    """An incomplete state must never switch the GPU on (fail safe)."""
    assert nvr_yolo.parse_state(b'{"model": "yolov8n.pt"}')["enabled"] is False


@pytest.mark.parametrize("body", [
    b"not json",
    b"[]",
    b'{"enabled": "yes"}',
    b'{"enabled": true, "conf": 2}',
    b'{"enabled": true, "conf": true}',
    b'{"enabled": true, "imgsz": 10}',
    b'{"enabled": true, "imgsz": 640.5}',
    b'{"enabled": true, "classes": "person"}',
    b'{"enabled": true, "classes": ["a,b"]}',
    b'{"enabled": true, "model": ""}',
    b'{"enabled": true, "pad": "' + b"x" * 5000 + b'"}',
])
def test_parse_state_refuses_anything_off_contract(body):
    with pytest.raises(ValueError):
        nvr_yolo.parse_state(body)


def test_detect_query_leaves_unset_values_to_iacore():
    """Same rule as the backend's `_detect_params`: a None must not reach iacore as the
    string 'None', and an empty class list must not filter everything out."""
    st = nvr_yolo.parse_state(b'{"enabled": true}')
    assert nvr_yolo.detect_query(st) == {}
    st = nvr_yolo.parse_state(
        b'{"enabled": true, "model": "yolo11s.pt", "conf": 0.4, "imgsz": 640,'
        b' "classes": ["person", "dog"]}')
    assert nvr_yolo.detect_query(st) == {"model": "yolo11s.pt", "conf": 0.4, "imgsz": 640,
                                         "classes": "person,dog"}


# --------------------------------------------------------------------------- #
# Splunk: a few events, not a frame-rate stream
# --------------------------------------------------------------------------- #
def test_the_same_scene_frame_after_frame_is_one_event():
    s = nvr_yolo.Summarizer("go2", min_s=1.0)
    objs = [person([0.1, 0.1, 0.2, 0.2])]
    events = [s.feed(objs, "m", now=100.0 + i * 0.2, wall=0) for i in range(50)]
    assert sum(e is not None for e in events) == 1


def test_flicker_is_rate_limited_but_the_last_change_is_not_lost():
    """1 person / 2 people alternating every frame for 10 s at 5 fps: at most one event a
    second, and the scene at the end of the burst still gets reported."""
    s = nvr_yolo.Summarizer("go2", min_s=1.0)
    one, two = [person([0, 0, 0.1, 0.1])], [person([0, 0, 0.1, 0.1])] * 2
    sent = []
    for i in range(50):
        e = s.feed(one if i % 2 else two, "m", now=100.0 + i * 0.2, wall=0)
        if e:
            sent.append(e)
    assert len(sent) <= 11
    # Then the scene settles on two people: reported once the cooldown allows.
    e = s.feed(two, "m", now=200.0, wall=0)
    last = e or sent[-1]
    assert last["event"]["counts"] == {"person": 2}


def test_event_goes_to_the_robots_own_index_with_a_bounded_object_list():
    s = nvr_yolo.Summarizer("g1", min_s=0, max_objects=3)
    e = s.feed([person([0, 0, 0.1, 0.1])] * 7, "m", now=1.0, wall=1234.5)
    assert e["index"] == "g1-robot-data"
    assert e["sourcetype"] == "robot:detections"
    assert e["time"] == 1234.5
    assert e["event"]["n"] == 7 and len(e["event"]["objects"]) == 3
    assert e["event"]["truncated"] is True


def test_stopping_closes_the_last_report_once():
    """Without the closing event, '1 person' would stand in Splunk for ever after YOLO
    was switched off."""
    s = nvr_yolo.Summarizer("go2", min_s=0)
    assert s.stop(wall=0) is None                    # nothing reported, nothing to close
    s.feed([person([0, 0, 0.1, 0.1])], "m", now=1.0, wall=0)
    closing = s.stop(wall=2.0)
    assert closing["event"]["active"] is False and closing["event"]["n"] == 0
    assert s.stop(wall=3.0) is None


# --------------------------------------------------------------------------- #
# The newest-only slot
# --------------------------------------------------------------------------- #
def test_latest_keeps_only_the_newest_frame():
    """A slow detector must get the newest frame, never a backlog."""
    slot = nvr_yolo.Latest()
    for i in range(5):
        slot.put(i)
    seq, item = slot.wait_newer(0, timeout=0)
    assert (seq, item) == (5, 4)
    assert slot.wait_newer(seq, timeout=0) is None


# --------------------------------------------------------------------------- #
# The control socket
# --------------------------------------------------------------------------- #
TOKEN = "t" * 32


@pytest.fixture
def control():
    state = nvr_yolo.YoloState()
    server = ThreadingHTTPServer(("127.0.0.1", 0), nvr_yolo.make_handler(TOKEN, state, {}))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield server.server_address[1], state
    server.shutdown()
    server.server_close()


def call(port, method, path, body=None, token=TOKEN):
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    headers = {"Content-Type": "application/json"}
    if token is not None:
        headers["Authorization"] = f"Bearer {token}"
    c.request(method, path, body=body, headers=headers)
    r = c.getresponse()
    out = r.status, json.loads(r.read() or b"{}")
    c.close()
    return out


@pytest.mark.parametrize(("method", "path"), [("GET", "/health"), ("POST", "/state")])
@pytest.mark.parametrize("token", [None, "wrong", TOKEN + "x"])
def test_every_method_needs_the_token(control, method, path, token):
    port, state = control
    status, _ = call(port, method, path, b'{"enabled": true}', token=token)
    assert status == 401
    assert state.active() is None


def test_a_valid_state_switches_on_and_an_invalid_one_changes_nothing(control):
    port, state = control
    assert call(port, "POST", "/state", b'{"enabled": true, "conf": 0.3}')[0] == 200
    assert state.active()["conf"] == 0.3
    assert call(port, "POST", "/state", b'{"enabled": true, "conf": 7}')[0] == 400
    assert state.active()["conf"] == 0.3
    assert call(port, "POST", "/state", b'{"enabled": false}')[0] == 200
    assert state.active() is None


def test_robots_spec_is_parsed_and_bad_entries_refused():
    assert nvr_yolo.parse_robots("go2:robot, g1:g1") == [("go2", "robot"), ("g1", "g1")]
    for bad in ("", "go2", "go2:", "../x:robot"):
        with pytest.raises(ValueError):
            nvr_yolo.parse_robots(bad)


class _Worker:
    def __init__(self, publishing):
        self.publishing = publishing

    def status(self):
        return {"publishing": self.publishing}


def test_the_state_reply_says_which_yolo_cameras_carry_pictures():
    """Catches: Pilot showing a YOLO camera that nobody publishes, from Frigate's stale rate."""
    server = ThreadingHTTPServer(("127.0.0.1", 0), nvr_yolo.make_handler(
        TOKEN, nvr_yolo.YoloState(), {"go2": _Worker(False), "g1": _Worker(True)}))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        status, body = call(server.server_address[1], "POST", "/state", b'{"enabled": true}')
    finally:
        server.shutdown()
        server.server_close()
    assert status == 200 and body["publishing"] == ["g1"]

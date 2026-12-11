#!/usr/bin/env python3
"""
nvr_yolo — the NVR's YOLO cameras: each robot's recording stream with the detector's boxes
BURNT INTO THE VERY FRAME THEY WERE COMPUTED ON, published back to mediamtx as
`<robot>_yolo` for Frigate to record, plus a per-robot summary for Splunk (one HEC envelope
per line on stdout, piped into robot-telemetry-agent's hec_shipper.py by run.sh).

Runs on HQ, next to mediamtx and Frigate. Only while YOLO is ON in Pilot.

WHY ITS OWN DETECTION, and not the boxes Pilot already computes for the live view. Those boxes
are computed on the LIVE picture — the MJPEG, or a browser grab of the 480x270 drive branch —
never on the NVR's stream. Drawing them on the recording would put a box on a frame it does
not describe, and the first design, Frigate's external events, did exactly that: Frigate draws
an API event's boxes on ITS OWN latest frame. The operator refused it (2026-12-11): the boxes
must sit on what they describe, whatever it costs in latency. So here detection and drawing
share one frame, always, and the recording is behind live by the pipeline — which an NVR is
anyway.

    mediamtx/<src> --ffmpeg decode, scaled--> reader thread --Latest--> detector thread
        detector: newest frame -> JPEG -> iacore /detect -> boxes drawn on THAT frame --Latest-->
    writer thread, every 1/OUT_FPS: newest annotated frame -> ffmpeg x264 -> mediamtx/<robot>_yolo

WHEN IT RUNS. Pilot's backend POSTs the shared YOLO config to /state on every change and
every few seconds (AI-VL-backend app.py, `_push_nvr_yolo_state`). A state older than
STATE_TTL_S counts as OFF: if the backend dies, detection stops instead of running forever on
a config nobody can see any more (fail safe, standard §1).

WHAT THE RECORDING SHOWS. Every frame written carries the boxes of its own detection. When
detection stalls (iacore down, GPU busy) the writer repeats the last annotated frame for at
most HOLD_S and then STOPS the stream — a gap in the recording, never a picture without boxes
passed off as "nothing detected".
"""
from __future__ import annotations

import hmac
import http.client
import json
import logging
import os
import signal
import subprocess
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

log = logging.getLogger("nvr_yolo")

HERE = os.path.dirname(os.path.abspath(__file__))

# --------------------------------------------------------------------------- #
# Configuration (every key documented in nvr-yolo.env.example)
# --------------------------------------------------------------------------- #
BIND = os.environ.get("BIND", "127.0.0.1")
PORT = int(os.environ.get("PORT", "8097"))
TOKEN_FILE = os.path.expanduser(os.environ.get("TOKEN_FILE", "~/.nvr_yolo_token"))
IACORE_URL = os.environ.get("IACORE_URL", "http://127.0.0.1:8001").rstrip("/")
MEDIAMTX_RTSP = os.environ.get("MEDIAMTX_RTSP", "rtsp://127.0.0.1:8554").rstrip("/")
FFMPEG = os.environ.get("FFMPEG", os.path.join(HERE, "..", "bin", "ffmpeg"))
# robot:mediamtx-path pairs. The Go2's path is still called `robot` (mediamtx.yml says why).
ROBOTS = os.environ.get("ROBOTS", "go2:robot,g1:g1")
OUT_WIDTH = int(os.environ.get("OUT_WIDTH", "1280"))
OUT_HEIGHT = int(os.environ.get("OUT_HEIGHT", "720"))
OUT_FPS = int(os.environ.get("OUT_FPS", "5"))
BITRATE = os.environ.get("BITRATE", "1500k")
JPEG_QUALITY = int(os.environ.get("JPEG_QUALITY", "90"))
STATE_TTL_S = float(os.environ.get("STATE_TTL_S", "15"))
HOLD_S = float(os.environ.get("HOLD_S", "3"))
DETECT_TIMEOUT_S = float(os.environ.get("DETECT_TIMEOUT_S", "5"))
SPLUNK = os.environ.get("SPLUNK", "1") == "1"
SPLUNK_MIN_S = float(os.environ.get("SPLUNK_MIN_S", "1"))
SPLUNK_MAX_OBJECTS = int(os.environ.get("SPLUNK_MAX_OBJECTS", "20"))

MAX_STATE_BODY = 4096          # the state is a handful of fields; anything bigger is not it
MAX_CLASSES = 100              # COCO has 80; a custom model may have a few more
RETRY_MIN_S, RETRY_MAX_S = 2.0, 30.0


# --------------------------------------------------------------------------- #
# Newest-only hand-off between threads
# --------------------------------------------------------------------------- #
class Latest:
    """One slot, newest wins — deliberately not a queue, the same discipline as
    `mjpeg_server.Latest` and the backend's `_put_latest`: a slow consumer skips frames, it
    never makes the producer wait or lets latency pile up behind it."""

    def __init__(self):
        self._cond = threading.Condition()
        self._item = None
        self._seq = 0
        self._at = 0.0

    def put(self, item, now: float | None = None) -> None:
        with self._cond:
            self._item = item
            self._seq += 1
            self._at = time.monotonic() if now is None else now
            self._cond.notify_all()

    def wait_newer(self, after_seq: int, timeout: float):
        """(seq, item) newer than `after_seq`, or None after `timeout` seconds."""
        with self._cond:
            if not self._cond.wait_for(lambda: self._seq > after_seq, timeout):
                return None
            return self._seq, self._item

    def peek(self):
        """(item, monotonic time it was put) — the writer's view, which never waits."""
        with self._cond:
            return self._item, self._at

    def clear(self) -> None:
        with self._cond:
            self._item = None
            self._at = 0.0


# --------------------------------------------------------------------------- #
# YOLO state, as pushed by Pilot's backend
# --------------------------------------------------------------------------- #
def parse_state(body: bytes) -> dict:
    """Validate a /state body. Raises ValueError on anything that is not exactly the contract.

    The contract is mirrored in AI-VL-backend app.py `nvr_yolo_state()`; the network boundary
    forbids sharing the code (standard §5), so each side validates its own copy.
    `enabled` missing means OFF: an incomplete state must never switch the GPU on."""
    if len(body) > MAX_STATE_BODY:
        raise ValueError("state too large")
    try:
        raw = json.loads(body or b"{}")
    except (json.JSONDecodeError, UnicodeDecodeError) as e:
        raise ValueError(f"not JSON: {e}") from None
    if not isinstance(raw, dict):
        raise ValueError("state must be an object")
    enabled = raw.get("enabled", False)
    if not isinstance(enabled, bool):
        raise ValueError("enabled must be a boolean")
    out: dict = {"enabled": enabled, "model": None, "conf": None, "imgsz": None, "classes": []}
    model = raw.get("model")
    if model is not None:
        if not isinstance(model, str) or not 0 < len(model) <= 128:
            raise ValueError("model must be a short string")
        out["model"] = model
    conf = raw.get("conf")
    if conf is not None:
        if isinstance(conf, bool) or not isinstance(conf, (int, float)) or not 0 <= conf <= 1:
            raise ValueError("conf must be a number in [0, 1]")
        out["conf"] = float(conf)
    imgsz = raw.get("imgsz")
    if imgsz is not None:
        if isinstance(imgsz, bool) or not isinstance(imgsz, int) or not 32 <= imgsz <= 4096:
            raise ValueError("imgsz must be an integer in [32, 4096]")
        out["imgsz"] = imgsz
    classes = raw.get("classes") or []
    if (not isinstance(classes, list) or len(classes) > MAX_CLASSES
            or not all(isinstance(c, str) and 0 < len(c) <= 64 and "," not in c
                       for c in classes)):
        raise ValueError("classes must be a list of class names")
    out["classes"] = classes
    return out


def detect_query(state: dict) -> dict:
    """iacore /detect query params from a state. Same rules as the backend's `_detect_params`
    (AI-VL-backend app.py): an unset value is left out, so iacore's own default applies —
    which is what makes these boxes the ones the operator sees in Pilot."""
    q: dict = {}
    if state.get("model"):
        q["model"] = state["model"]
    if state.get("conf") is not None:
        q["conf"] = state["conf"]
    if state.get("imgsz") is not None:
        q["imgsz"] = state["imgsz"]
    if state.get("classes"):
        q["classes"] = ",".join(state["classes"])
    return q


class YoloState:
    """The last state the backend pushed, and when. `active()` is the one question the
    workers ask, and its answer is OFF unless a fresh state says ON."""

    def __init__(self, ttl_s: float = STATE_TTL_S):
        self._lock = threading.Lock()
        self._state: dict | None = None
        self._at = 0.0
        self.ttl_s = ttl_s

    def update(self, state: dict, now: float | None = None) -> None:
        with self._lock:
            self._state = state
            self._at = time.monotonic() if now is None else now

    def active(self, now: float | None = None) -> dict | None:
        now = time.monotonic() if now is None else now
        with self._lock:
            s, at = self._state, self._at
        if s is None or not s["enabled"] or now - at > self.ttl_s:
            return None
        return s


# --------------------------------------------------------------------------- #
# Drawing
# --------------------------------------------------------------------------- #
# Ultralytics' default palette by class id — the colours Pilot's live overlay uses
# (AI-VL-frontend src/lib/draw.ts YOLO_PALETTE), so a person is the same colour in both.
_PALETTE_HEX = (
    "FF3838", "FF9D97", "FF701F", "FFB21D", "CFD231", "48F90A", "92CC17",
    "3DDB86", "1A9334", "00D4BB", "2C99A8", "00C2FF", "344593", "6473FF",
    "0018EC", "8438FF", "520085", "CB38FF", "FF95C8", "FF37C7",
)
PALETTE_BGR = tuple((int(h[4:6], 16), int(h[2:4], 16), int(h[0:2], 16)) for h in _PALETTE_HEX)


def _name_hash(s: str) -> int:
    """The frontend's `hashString`, for an object without a class id."""
    h = 0
    for ch in s:
        h = (h * 31 + ord(ch)) & 0xFFFFFFFF
    if h >= 0x80000000:
        h -= 0x100000000
    return abs(h)


def color_for(obj: dict) -> tuple:
    idx = obj.get("class_id")
    if not isinstance(idx, int) or isinstance(idx, bool) or idx < 0:
        idx = _name_hash(str(obj.get("type", "")))
    return PALETTE_BGR[idx % len(PALETTE_BGR)]


def box_pixels(bbox, width: int, height: int):
    """Normalised [x1, y1, x2, y2] -> clamped integer pixels, or None if it is not a box.

    iacore returns `xyxyn`, already 0..1 of the image it was given — and the image it was
    given IS this frame, so no rescaling between two sizes happens anywhere."""
    if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
        return None
    try:
        x1, y1, x2, y2 = (min(1.0, max(0.0, float(v))) for v in bbox)
    except (TypeError, ValueError):
        return None
    px1, py1 = round(x1 * (width - 1)), round(y1 * (height - 1))
    px2, py2 = round(x2 * (width - 1)), round(y2 * (height - 1))
    if px2 <= px1 or py2 <= py1:
        return None
    return px1, py1, px2, py2


def _text_color(bgr) -> tuple:
    b, g, r = bgr
    return (0, 0, 0) if r * 0.299 + g * 0.587 + b * 0.114 > 140 else (255, 255, 255)


def draw_detections(frame: np.ndarray, objects) -> int:
    """Draw every box and its label onto `frame`, in place. Returns how many were drawn.
    Same look as Pilot's overlay: class colour, label `type NN%` on a filled tab above."""
    h, w = frame.shape[:2]
    thick = max(2, w // 480)
    # The label the size of Pilot's (draw.ts: a font of width/70 px). Hershey at scale 1 is
    # ~1.4x that; at 0.8 the Splunk board's labels came out a third bigger than Pilot's
    # (2026-12-11, "chair 87%" 107 px wide against 79 on the same 1280 px picture).
    scale = max(0.4, w / 2130)
    drawn = 0
    for o in objects or ():
        if not isinstance(o, dict):
            continue
        px = box_pixels(o.get("bbox"), w, h)
        if px is None:
            continue
        x1, y1, x2, y2 = px
        color = color_for(o)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, thick)
        label = str(o.get("type", "?"))[:40]
        conf = o.get("confidence")
        if isinstance(conf, (int, float)) and not isinstance(conf, bool):
            label += f" {round(conf * 100)}%"
        (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
        ty = max(0, y1 - th - base - 4)
        cv2.rectangle(frame, (x1, ty), (min(w - 1, x1 + tw + 8), ty + th + base + 4), color, -1)
        cv2.putText(frame, label, (x1 + 4, ty + th + 2), cv2.FONT_HERSHEY_SIMPLEX, scale,
                    _text_color(color), 1, cv2.LINE_AA)
        drawn += 1
    return drawn


# --------------------------------------------------------------------------- #
# Splunk summary
# --------------------------------------------------------------------------- #
def counts_of(objects) -> dict:
    c: dict = {}
    for o in objects or ():
        if isinstance(o, dict):
            t = str(o.get("type", "?"))
            c[t] = c.get(t, 0) + 1
    return dict(sorted(c.items()))


class Summarizer:
    """Turns a detection per frame into a few Splunk events.

    The licence is 500 MB/day shared with others. An event is ~0.5 KB (measured 2026-12-11,
    four objects), so a frame-rate stream would be 0.5 KB x 5 fps x 2 robots = 430 MB/day on
    its own. So: an event only when WHAT is seen changes (the per-class counts), at most one
    per `min_s`, and a closing `active: false` when detection stops — otherwise the last
    event ("1 person") would stand for ever. Measured on an office scene with one chair
    flickering at the threshold: 0.7 events/s, 20 KB a minute.
    A change inside the cooldown is not lost: the next frame after it carries it."""

    def __init__(self, robot: str, min_s: float = SPLUNK_MIN_S,
                 max_objects: int = SPLUNK_MAX_OBJECTS):
        self.robot = robot
        self.min_s = min_s
        self.max_objects = max_objects
        self._last_counts: dict | None = None
        self._last_at = float("-inf")

    def _envelope(self, wall: float, event: dict) -> dict:
        return {"time": round(wall, 3), "host": self.robot, "source": "nvr_yolo",
                "sourcetype": "robot:detections", "index": f"{self.robot}-robot-data",
                "event": {"robot": self.robot, **event}}

    def feed(self, objects, model, now: float, wall: float) -> dict | None:
        counts = counts_of(objects)
        if counts == self._last_counts or now - self._last_at < self.min_s:
            return None
        self._last_counts, self._last_at = counts, now
        objs = [o for o in (objects or ()) if isinstance(o, dict)]
        return self._envelope(wall, {
            "active": True, "model": model, "n": len(objs), "counts": counts,
            "objects": [{"type": o.get("type"), "confidence": o.get("confidence"),
                         "bbox": o.get("bbox")} for o in objs[:self.max_objects]],
            "truncated": len(objs) > self.max_objects,
        })

    def stop(self, wall: float) -> dict | None:
        """The closing event, once, and only if something was reported before."""
        if self._last_counts is None:
            return None
        self._last_counts, self._last_at = None, float("-inf")
        return self._envelope(wall, {"active": False, "n": 0, "counts": {}})


_out_lock = threading.Lock()


def emit(envelope: dict | None) -> None:
    """One HEC envelope per line on stdout, for hec_shipper. Several workers share stdout."""
    if envelope is None or not SPLUNK:
        return
    line = json.dumps(envelope, separators=(",", ":"))
    with _out_lock:
        try:
            sys.stdout.write(line + "\n")
            sys.stdout.flush()
        except (BrokenPipeError, ValueError):
            log.warning("splunk pipe closed; summary dropped")


# --------------------------------------------------------------------------- #
# iacore client
# --------------------------------------------------------------------------- #
class Iacore:
    """One persistent HTTP connection per worker thread (standard §3: one hot client per hot
    path). http.client, not a pooled library: one thread, one request in flight, no sharing."""

    def __init__(self, base_url: str = IACORE_URL, timeout: float = DETECT_TIMEOUT_S):
        u = urllib.parse.urlsplit(base_url)
        self.host, self.port = u.hostname or "127.0.0.1", u.port or 80
        self.prefix = u.path.rstrip("/")
        self.timeout = timeout
        self._conn: http.client.HTTPConnection | None = None

    def detect(self, jpeg: bytes, query: dict) -> list | None:
        """The boxes for one JPEG, or None on any failure (logged by the caller's counters)."""
        path = f"{self.prefix}/detect?{urllib.parse.urlencode(query)}"
        for attempt in (1, 2):           # one retry: a keep-alive the server closed is normal
            try:
                if self._conn is None:
                    self._conn = http.client.HTTPConnection(self.host, self.port,
                                                            timeout=self.timeout)
                self._conn.request("POST", path, body=jpeg,
                                   headers={"Content-Type": "image/jpeg"})
                r = self._conn.getresponse()
                body = r.read(4 * 1024 * 1024)
                if r.status != 200:
                    log.warning("iacore /detect answered %s", r.status)
                    return None
                d = json.loads(body)
                objs = d.get("objects") if isinstance(d, dict) else None
                return objs if isinstance(objs, list) else None
            except (OSError, http.client.HTTPException, json.JSONDecodeError) as e:
                self.close()
                if attempt == 2:
                    log.warning("iacore /detect failed: %s", e)
        return None

    def close(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except OSError:
                pass
            self._conn = None


# --------------------------------------------------------------------------- #
# ffmpeg processes
# --------------------------------------------------------------------------- #
def decoder_cmd(source: str, width: int, height: int) -> list:
    """Decode `source` to raw BGR frames of a FIXED size on stdout. Fixed because Frigate's
    playback breaks on a size change mid-recording, and the robot's size can change (camera
    switch on the Go2, a different WIDTH on the robot)."""
    if source.startswith("rtsp://"):
        src = ["-rtsp_transport", "tcp", "-i", source]
    else:   # a file: the end-to-end test feeds a clip in real time, looped
        src = ["-re", "-stream_loop", "-1", "-i", source]
    # `fatal`: every stop closes the pipe under ffmpeg, which it reports as an error each
    # time. Why the source ended is logged by the reader instead, once per attempt.
    return [FFMPEG, "-hide_banner", "-loglevel", "fatal", "-nostdin", *src, "-an",
            "-vf", f"scale={width}:{height}", "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1"]


def encoder_cmd(url: str, width: int, height: int, fps: int, bitrate: str) -> list:
    """Raw BGR at a fixed cadence in, H.264 over RTSP out. A GOP of 2 s and CBR-ish rate: this
    is a recording, so compression wins over the latency knobs the drive branch needs."""
    return [FFMPEG, "-hide_banner", "-loglevel", "error", "-nostdin",
            "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{width}x{height}",
            "-framerate", str(fps), "-i", "pipe:0",
            "-c:v", "libx264", "-preset", "veryfast", "-pix_fmt", "yuv420p",
            "-g", str(fps * 2), "-b:v", bitrate, "-maxrate", bitrate, "-bufsize", bitrate,
            "-f", "rtsp", "-rtsp_transport", "tcp", url]


def _kill(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    for stream in (proc.stdin, proc.stdout):
        if stream is not None:
            try:
                stream.close()
            except OSError:
                pass
    proc.terminate()
    try:
        proc.wait(timeout=3)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=3)


# --------------------------------------------------------------------------- #
# One robot
# --------------------------------------------------------------------------- #
class RobotWorker:
    """Three threads for one robot, each the only one allowed to block on its own pipe:
    the reader on the decoder's stdout, the detector on iacore, the writer on the encoder's
    stdin (standard §3: never block a producer on a consumer)."""

    def __init__(self, robot: str, source: str, out_url: str, state: YoloState):
        self.robot, self.source, self.out_url, self.state = robot, source, out_url, state
        self.frame_bytes = OUT_WIDTH * OUT_HEIGHT * 3
        self.decoded = Latest()
        self.annotated = Latest()
        self.summary = Summarizer(robot)
        self.iacore = Iacore()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._decoder: subprocess.Popen | None = None
        self._encoder: subprocess.Popen | None = None
        self._decoder_retry_at = 0.0
        self._decoder_backoff = RETRY_MIN_S
        self._encoder_retry_at = 0.0
        self.stats = {"detections": 0, "detect_failures": 0, "frames_written": 0,
                      "decoder_starts": 0, "encoder_starts": 0, "last_detect_ms": None}

    # -- lifecycle ----------------------------------------------------------- #
    def start(self) -> None:
        for name, fn in (("detect", self._detect_loop), ("write", self._write_loop)):
            threading.Thread(target=fn, name=f"{self.robot}-{name}", daemon=True).start()

    def stop(self) -> None:
        self._stop.set()
        self._stop_decoder()
        self._stop_encoder()

    def status(self) -> dict:
        with self._lock:
            dec = self._decoder is not None and self._decoder.poll() is None
            enc = self._encoder is not None and self._encoder.poll() is None
        return {"source": self.source, "output": self.out_url, "decoding": dec,
                "publishing": enc, **self.stats}

    # -- decoder ------------------------------------------------------------- #
    def _ensure_decoder(self) -> bool:
        with self._lock:
            if self._decoder is not None and self._decoder.poll() is None:
                return True
            now = time.monotonic()
            if now < self._decoder_retry_at:
                return False
            self._decoder_retry_at = now + self._decoder_backoff
            self._decoder_backoff = min(RETRY_MAX_S, self._decoder_backoff * 2)
            try:
                proc = subprocess.Popen(decoder_cmd(self.source, OUT_WIDTH, OUT_HEIGHT),
                                        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                        bufsize=0)
            except OSError as e:
                log.error("%s: cannot start the decoder: %s", self.robot, e)
                return False
            self._decoder = proc
            self.stats["decoder_starts"] += 1
        threading.Thread(target=self._read_loop, args=(proc,), name=f"{self.robot}-read",
                         daemon=True).start()
        return True

    def _read_loop(self, proc: subprocess.Popen) -> None:
        """Drain the decoder as fast as it produces: a pipe left full is how an RTSP reader
        falls behind and starts delivering seconds-old frames."""
        n = self.frame_bytes
        try:
            while not self._stop.is_set():
                buf = bytearray(n)
                view, got = memoryview(buf), 0
                while got < n:
                    k = proc.stdout.readinto(view[got:])
                    if not k:
                        if not self._stop.is_set() and self._decoder is proc:
                            log.info("%s: source %s ended or is not there (robot off?); "
                                     "retrying in %.0f s", self.robot, self.source,
                                     max(0.0, self._decoder_retry_at - time.monotonic()))
                        return
                    got += k
                # Reset the backoff only once real frames flow, not when ffmpeg merely starts.
                self._decoder_backoff = RETRY_MIN_S
                frame = np.frombuffer(buf, dtype=np.uint8).reshape(OUT_HEIGHT, OUT_WIDTH, 3)
                self.decoded.put(frame)
        except (OSError, ValueError):
            return
        finally:
            _kill(proc)

    def _stop_decoder(self) -> None:
        with self._lock:
            proc, self._decoder = self._decoder, None
            self._decoder_retry_at = 0.0
            self._decoder_backoff = RETRY_MIN_S
        _kill(proc)

    # -- detection ----------------------------------------------------------- #
    def _detect_loop(self) -> None:
        seen = 0
        was_active = False
        period = 1.0 / OUT_FPS
        next_detect = 0.0
        while not self._stop.is_set():
            st = self.state.active()
            if st is None:
                if was_active:
                    was_active = False
                    log.info("%s: YOLO off, stopping", self.robot)
                    self._stop_decoder()
                    self.annotated.clear()
                    emit(self.summary.stop(time.time()))
                self._stop.wait(0.5)
                continue
            if not was_active:
                was_active = True
                log.info("%s: YOLO on (%s)", self.robot, st.get("model") or "iacore default")
            if not self._ensure_decoder():
                self._stop.wait(0.5)
                continue
            # At most one detection per recorded frame. Measured 2026-12-11 on a 15 fps source:
            # unpaced, it ran 15 detections a second for a 5 fps recording — two of every three
            # thrown away, and the GPU paying for them. Wait FIRST, then take the newest frame,
            # so the one detected is as fresh as possible when the writer picks it up.
            wait = next_detect - time.monotonic()
            if wait > 0:
                self._stop.wait(wait)
            next_detect = max(next_detect + period, time.monotonic())
            got = self.decoded.wait_newer(seen, timeout=1.0)
            if got is None:
                continue
            seen, frame = got
            ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if not ok:
                continue
            t0 = time.monotonic()
            objects = self.iacore.detect(jpeg.tobytes(), detect_query(st))
            if objects is None:
                self.stats["detect_failures"] += 1
                self._stop.wait(0.5)      # iacore down: do not spin on it
                continue
            self.stats["detections"] += 1
            self.stats["last_detect_ms"] = round((time.monotonic() - t0) * 1000, 1)
            # Drawn in place: the reader allocates a new array per frame and nothing else
            # reads this one, so the boxes go onto the exact pixels iacore was given.
            draw_detections(frame, objects)
            self.annotated.put(frame)
            emit(self.summary.feed(objects, st.get("model"), time.monotonic(), time.time()))
        self.iacore.close()

    # -- encoder ------------------------------------------------------------- #
    def _ensure_encoder(self) -> subprocess.Popen | None:
        with self._lock:
            if self._encoder is not None and self._encoder.poll() is None:
                return self._encoder
            now = time.monotonic()
            if now < self._encoder_retry_at:
                return None
            self._encoder_retry_at = now + RETRY_MIN_S
            try:
                self._encoder = subprocess.Popen(
                    encoder_cmd(self.out_url, OUT_WIDTH, OUT_HEIGHT, OUT_FPS, BITRATE),
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, bufsize=0)
            except OSError as e:
                log.error("%s: cannot start the encoder: %s", self.robot, e)
                return None
            self.stats["encoder_starts"] += 1
            log.info("%s: publishing %s", self.robot, self.out_url)
            return self._encoder

    def _stop_encoder(self) -> None:
        with self._lock:
            proc, self._encoder = self._encoder, None
        if proc is not None:
            log.info("%s: stopped publishing", self.robot)
        _kill(proc)

    def _write_loop(self) -> None:
        """A FIXED cadence into the encoder (standard §3: an encoder needs cadence). Each tick
        writes the newest annotated frame, repeating it if detection has not produced a new
        one — a repeat is still a frame with its own boxes. Past HOLD_S without a new one
        the stream stops instead of freezing on an old picture."""
        period = 1.0 / OUT_FPS
        next_t = time.monotonic()
        while not self._stop.is_set():
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = time.monotonic()    # fell behind: skip ahead, never burst to catch up
            frame, at = self.annotated.peek()
            if frame is None or time.monotonic() - at > HOLD_S:
                if self._encoder is not None:
                    self._stop_encoder()
                continue
            enc = self._ensure_encoder()
            if enc is None:
                continue
            try:
                enc.stdin.write(frame.tobytes())
                self.stats["frames_written"] += 1
            except (BrokenPipeError, OSError, ValueError) as e:
                log.warning("%s: encoder pipe broke (%s); restarting", self.robot, e)
                self._stop_encoder()


# --------------------------------------------------------------------------- #
# Control HTTP
# --------------------------------------------------------------------------- #
def parse_robots(spec: str) -> list:
    """'go2:robot,g1:g1' -> [('go2', 'robot'), ('g1', 'g1')]."""
    out = []
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        robot, _, path = part.partition(":")
        if not robot.isidentifier() or not path:
            raise ValueError(f"bad ROBOTS entry {part!r}: expected robot:mediamtx-path")
        out.append((robot, path))
    if not out:
        raise ValueError("ROBOTS is empty")
    return out


def read_token(path: str) -> str:
    """The shared secret with the backend. Never printed — only its length on error."""
    try:
        with open(path, encoding="utf-8") as f:
            token = f.read().strip()
    except OSError as e:
        raise SystemExit(f"no token at {path} ({e.strerror}); run.sh creates one") from None
    if len(token) < 16:
        raise SystemExit(f"token at {path} is {len(token)} chars; expected at least 16")
    return token


def make_handler(token: str, state: YoloState, workers: dict):
    expected = f"Bearer {token}".encode()

    class Handler(BaseHTTPRequestHandler):
        server_version = "nvr_yolo"

        def log_message(self, *_a):
            pass

        def _send(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _authorized(self) -> bool:
            # Every method, not just POST (standard §2: /health leaks what it reports).
            got = (self.headers.get("Authorization") or "").encode()
            if hmac.compare_digest(got, expected):
                return True
            self._send(401, {"ok": False, "error": "unauthorized"})
            return False

        def do_GET(self):
            if not self._authorized():
                return
            if self.path.rstrip("/") == "/health":
                self._send(200, {"ok": True, "active": state.active() is not None,
                                 "robots": {r: w.status() for r, w in workers.items()}})
            else:
                self._send(404, {"ok": False, "error": "not found"})

        def do_POST(self):
            if not self._authorized():
                return
            if self.path.rstrip("/") != "/state":
                self._send(404, {"ok": False, "error": "not found"})
                return
            try:
                length = int(self.headers.get("Content-Length") or 0)
            except ValueError:
                length = -1
            if not 0 <= length <= MAX_STATE_BODY:
                self._send(413, {"ok": False, "error": "body too large"})
                return
            try:
                st = parse_state(self.rfile.read(length))
            except ValueError as e:
                self._send(400, {"ok": False, "error": str(e)})
                return
            state.update(st)
            # Which robots' YOLO cameras carry pictures right now: Pilot shows a YOLO camera
            # only from this, because Frigate keeps reporting a camera's last rate for a while
            # after its publisher stopped (measured: g1_yolo at 5.1 fps with nothing coming).
            self._send(200, {"ok": True, "active": state.active() is not None,
                             "publishing": sorted(r for r, w in workers.items() if w.status()["publishing"])})

    return Handler


def main() -> None:
    logging.basicConfig(stream=sys.stderr, level=logging.INFO,
                        format="[nvr_yolo] %(levelname)s %(message)s")
    token = read_token(TOKEN_FILE)
    state = YoloState()
    workers = {}
    for robot, path in parse_robots(ROBOTS):
        source = os.environ.get(f"SOURCE_{robot.upper()}") or f"{MEDIAMTX_RTSP}/{path}"
        w = RobotWorker(robot, source, f"{MEDIAMTX_RTSP}/{robot}_yolo", state)
        w.start()
        workers[robot] = w
    server = ThreadingHTTPServer((BIND, PORT), make_handler(token, state, workers))

    def shutdown(*_a):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    log.info("up: control on %s:%d, robots %s, out %dx%d@%d", BIND, PORT,
             ",".join(workers), OUT_WIDTH, OUT_HEIGHT, OUT_FPS)
    try:
        server.serve_forever()
    finally:
        for w in workers.values():
            w.stop()
        log.info("down")


if __name__ == "__main__":
    main()

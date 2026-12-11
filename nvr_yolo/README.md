# nvr_yolo — the NVR's YOLO cameras

While YOLO is on in Pilot, this service records each robot **with the detector's boxes burnt
into the picture**, as two extra Frigate cameras, and sends a summary of what it sees to
Splunk. It runs on HQ (this PC), next to mediamtx and Frigate.

```
mediamtx/robot ─┐                                          ┌─▶ mediamtx/go2_yolo ─▶ Frigate camera go2_yolo
mediamtx/g1   ──┼─▶ decode ─▶ iacore /detect ─▶ draw ─▶ x264 ┤
                │   (one frame: detected AND drawn on)        └─▶ mediamtx/g1_yolo  ─▶ Frigate camera g1_yolo
                └── summary (on change, ≤ 1/s per robot) ─▶ hec_shipper ─▶ Splunk robot:detections
Pilot backend ──POST /state (on change + every 5 s)──▶ :8097
```

## Why the boxes sit exactly on what they describe

Each recorded frame is the frame YOLO analysed: the frame is decoded, sent to iacore, and the
boxes iacore returns for it are drawn on the same pixels. Nothing is paired after the fact.

Two cheaper designs were rejected on 2026-12-11 because they put boxes on a different
frame from the one they describe:

- **Frigate external events** (`POST /api/events/<camera>/<label>/create` with `draw.boxes`):
  Frigate draws an API event's boxes on its *own* latest frame, a few hundred ms away from
  the detected one.
- **Reusing Pilot's live-view boxes**: they come from the MJPEG or from a 480x270 grab in
  the browser, never from the recording stream.

The cost of doing it this way is latency. The YOLO cameras run about a second behind the
plain ones, which is acceptable for a recording.

## When it runs

Only while **YOLO is on in Pilot**, meaning the shared "Live detection" switch on the Live
page. It uses the same model, threshold and classes the operator picked there. Pilot's backend
pushes that state; a state older than `STATE_TTL_S` (15 s) counts as off, so if Pilot goes
down, detection stops.

The switch is shared and stays on after the browser closes. While it is on, both robots
are detected and recorded, whoever is watching.

While YOLO is off, `go2_yolo` and `g1_yolo` have no stream and Frigate shows them offline.
That is expected.

## What it costs

| | Per robot, at the default `OUT_FPS=5` |
|---|---|
| GPU | 5 iacore detections/s, ~12 ms each at 1280x720 (measured 2026-12-11) |
| CPU | one ffmpeg decode + one x264 encode at 720p, 5 fps |
| Disk | a second recording, `BITRATE=1500k`, 3 days (Frigate `retain`) |
| Splunk | ~0.5 KB per event; 0.7 events/s on a busy scene; cap 50 MB/day for both |

## The Splunk boards' camera

The dashboards show a robot's camera through Pilot's `/api/robot-mjpeg`. While YOLO is on,
that endpoint streams the YOLO camera instead of the plain one, and switches back when YOLO
goes off, without the page reloading. It shows the YOLO camera only when all three hold:
YOLO is on in Pilot, this service says it is publishing that robot (the `publishing` list in
its `/state` reply), and Frigate is receiving it. Frigate's rate alone is not enough: it kept
reporting `g1_yolo` at 5.1 fps with nothing coming in (2026-12-11), and its live view would
then be a frozen picture. The YOLO camera runs about a second behind the plain one.

## Splunk events

`sourcetype=robot:detections`, in the robot's own index (`go2-robot-data`, `g1-robot-data`):

```json
{"robot": "go2", "active": true, "model": "yolov8n.pt", "n": 3,
 "counts": {"chair": 2, "person": 1},
 "objects": [{"type": "person", "confidence": 0.91, "bbox": [0.1, 0.2, 0.4, 0.9]}],
 "truncated": false}
```

An event is sent only when the per-class counts change, at most once per `SPLUNK_MIN_S`.
When detection stops, one more event with `"active": false` closes the last report. `bbox` is
`[x1, y1, x2, y2]`, normalised to 0..1.

The HEC token in `~/.splunk_hec_token` must be allowed to write **both** indexes. On
2026-12-11 it was not allowed `g1-robot-data`: Splunk answered `Incorrect index` (HTTP 400)
and the G1's events were dropped, not spooled. The shipper does not retry a 400.

## Install

```bash
./setup.sh                # creates nvr_yolo/.venv (numpy + OpenCV)
./install-service.sh      # installs and starts nvr-yolo.service (user unit)
```

Pilot's backend must know where the service is. `AI-VL-ecosystem/linux/run.sh` sets
`NVR_YOLO_URL=http://127.0.0.1:8097`. The token in `~/.nvr_yolo_token` is created by
`run.sh` on first start and read by both sides.

mediamtx (paths `go2_yolo` and `g1_yolo`) and Frigate (cameras `go2_yolo` and `g1_yolo`) are
configured in this repo. mediamtx reloads its file by itself. Frigate needs
`docker restart frigate` after a config change.

## Operate

```bash
systemctl --user status nvr-yolo
journalctl --user -u nvr-yolo -f
curl -s -H "Authorization: Bearer $(cat ~/.nvr_yolo_token)" http://127.0.0.1:8097/health
```

Configuration is in `nvr-yolo.env.example`, which documents every key. Copy it to
`nvr-yolo.env` to change one.

To test without a robot, use `SOURCE_GO2=/path/clip.mp4`: the clip is played in a loop as if
it were the Go2.

## Tests

```bash
nvr_yolo/.venv/bin/python -m pytest tests/test_nvr_yolo.py     # from the repo root
```

"""D455 colour image -> H.264 frames for the Station's /video channel.

The old vehicle's camera compressed H.264 itself. The D455 sends raw RGB,
and the Orin Nano has no hardware video encoder, so GStreamer's x264enc
compresses here in software: 640x480, 15 frames/s, ~1.5 Mbit/s, ultrafast
preset with zero-latency tuning and a keyframe every second.

Each pulled access unit is one whole frame. The Station page expects one
WebSocket binary message per frame: a first byte 1 for a keyframe, 0
otherwise, then the frame (station/web/video.js).

Viewers each get a bounded queue. A viewer that falls behind loses its
queue and waits for the next keyframe rather than seeing the picture late,
and a slow viewer never blocks the encoder or the other viewers.
"""
import collections
import os
import threading
import time

try:
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
except (ImportError, ValueError):
    Gst = None

PIPELINE = (
    "appsrc name=src is-live=true format=time do-timestamp=true "
    "caps=video/x-raw,format=RGB,width={w},height={h},framerate={fps}/1 ! "
    "videoconvert ! video/x-raw,format=I420 ! {flip}"
    "x264enc tune=zerolatency speed-preset=ultrafast bitrate={kbps} "
    "key-int-max={fps} bframes=0 threads=4 ! "
    "video/x-h264,profile=constrained-baseline ! "
    # config-interval=-1: SPS/PPS before every keyframe, so a late viewer can start there.
    "h264parse config-interval=-1 ! "
    "video/x-h264,stream-format=byte-stream,alignment=au ! "
    "appsink name=sink sync=false max-buffers=30 drop=true emit-signals=false"
)

# NAL type 5 (IDR) after a start code; H.264 escapes 00 00 01 inside frames.
_KEY_MARKS = (b"\x00\x00\x01\x65", b"\x00\x00\x01\x45", b"\x00\x00\x01\x25")
VIEWER_QUEUE = 15


def available():
    return Gst is not None


if Gst is not None:
    Gst.init(None)


def is_keyframe(frame):
    return any(m in frame for m in _KEY_MARKS)


class Viewer:
    def __init__(self, ws):
        self.ws = ws
        self.queue = collections.deque()
        self.cond = threading.Condition()
        self.need_key = True
        self.closed = False

    def offer(self, frame, key):
        with self.cond:
            if key:
                self.need_key = False
            elif self.need_key:
                return
            if len(self.queue) >= VIEWER_QUEUE:
                self.queue.clear()          # fell behind: skip to the next keyframe
                self.need_key = True
                if not key:
                    return
                self.need_key = False
            self.queue.append(bytes([1 if key else 0]) + frame)
            self.cond.notify()

    def run(self):
        """Blocks sending frames until the socket fails or close() is called."""
        while True:
            with self.cond:
                while not self.queue and not self.closed:
                    self.cond.wait(1.0)
                if self.closed:
                    return
                msg = self.queue.popleft()
            self.ws.send(msg)

    def close(self):
        with self.cond:
            self.closed = True
            self.cond.notify()


class VideoFile:
    """Encoded frames -> fragmented MP4 on disk, with the encoder's timestamps.

    Fragments of 1 s are written as they complete, so a power cut loses at
    most the last second and the file still plays. Recording starts at the
    next keyframe.
    """
    PIPE = ("appsrc name=src is-live=true format=time "
            "caps=video/x-h264,stream-format=byte-stream,alignment=au ! "
            "h264parse ! mp4mux fragment-duration=1000 ! filesink name=sink")

    def __init__(self, path):
        self.path = path
        self.pipe = Gst.parse_launch(self.PIPE)
        self.pipe.get_by_name("sink").set_property("location", path)
        self.src = self.pipe.get_by_name("src")
        self.pipe.set_state(Gst.State.PLAYING)
        self.started = time.monotonic()
        self.first_pts = None
        self.frames = 0
        self.skipped = 0
        self.closed = False
        self.close_complete = False
        self.error = ""
        self._lock = threading.Lock()

    def write(self, frame, key, pts):
        with self._lock:
            if self.closed:
                return
            if self.first_pts is None:
                if not key:
                    self.skipped += 1
                    return
                self.first_pts = pts
            buf = Gst.Buffer.new_wrapped(frame)
            buf.pts = buf.dts = max(0, pts - self.first_pts)
            self.src.emit("push-buffer", buf)
            self.frames += 1

    def close(self):
        """Finish the file (blocks up to 5 s)."""
        with self._lock:
            if self.closed:
                return
            self.closed = True
            self.src.emit("end-of-stream")
        msg = self.pipe.get_bus().timed_pop_filtered(
            5 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
        if msg is None:
            self.error = "file did not finish in 5 s"
        elif msg.type == Gst.MessageType.ERROR:
            self.error = str(msg.parse_error()[0])
        self.pipe.set_state(Gst.State.NULL)
        self.close_complete = not self.error

    def size(self):
        try:
            return os.path.getsize(self.path)
        except OSError:
            return 0


class H264Stream:
    def __init__(self, width=640, height=480, fps=15, kbps=1500, on_event=print, rotate_180=False):
        self.w, self.h, self.fps, self.kbps = width, height, fps, kbps
        self.rotate_180 = rotate_180
        self.on_event = on_event
        self._viewers = set()
        self._lock = threading.Lock()
        self._pipe = None
        self._src = None
        self._last_push = 0.0
        self._next_due = 0.0
        self._frames = 0
        self._bytes = 0
        self._mark = time.monotonic()
        self.out_fps = 0.0
        self.mbps = 0.0
        self.error = "" if available() else "GStreamer Python bindings missing"
        self.recording = None          # VideoFile while RECORD is on

    # ── viewers ──────────────────────────────────────────────────────
    def watching(self):
        """Encode only while someone watches or a recording runs."""
        with self._lock:
            return bool(self._viewers) or self.recording is not None

    def add(self, viewer):
        with self._lock:
            self._viewers.add(viewer)

    def remove(self, viewer):
        with self._lock:
            self._viewers.discard(viewer)

    # ── encoder ──────────────────────────────────────────────────────
    def _start(self):
        self._pipe = Gst.parse_launch(PIPELINE.format(w=self.w, h=self.h, fps=self.fps, kbps=self.kbps,
                                                     flip="videoflip method=rotate-180 ! " if self.rotate_180 else ""))
        self._src = self._pipe.get_by_name("src")
        sink = self._pipe.get_by_name("sink")
        self._pipe.set_state(Gst.State.PLAYING)
        threading.Thread(target=self._pump, args=(sink,), daemon=True).start()
        self.on_event(f"camera: H.264 {self.w}x{self.h} {self.fps} fps {self.kbps} kbit/s")

    def push(self, width, height, encoding, data):
        """One ROS colour image (rgb8). Drops frames above the target rate."""
        if not available():
            return
        if (width, height) != (self.w, self.h) or encoding != "rgb8":
            msg = f"camera: expected rgb8 {self.w}x{self.h}, got {encoding} {width}x{height}"
            if msg != self.error:
                self.error = msg
                self.on_event(msg)
            return
        # Keep a steady schedule: a camera frame within 10 ms of the due time
        # counts, so 30 fps camera jitter does not turn 15 fps into 10.
        now = time.monotonic()
        if now < self._next_due - 0.010:
            return
        self._next_due = max(self._next_due + 1.0 / self.fps, now)
        self._last_push = now
        if self._pipe is None:
            self._start()
        buf = Gst.Buffer.new_wrapped(bytes(data))
        self._src.emit("push-buffer", buf)

    def _pump(self, sink):
        while True:
            sample = sink.emit("try-pull-sample", Gst.SECOND)
            if sample is None:
                continue
            buf = sample.get_buffer()
            ok, info = buf.map(Gst.MapFlags.READ)
            if not ok:
                continue
            frame = bytes(info.data)
            pts = buf.pts
            buf.unmap(info)
            key = is_keyframe(frame)
            with self._lock:
                viewers = list(self._viewers)
                recording = self.recording
            for v in viewers:
                v.offer(frame, key)
            if recording is not None:
                recording.write(frame, key, pts)
            self._frames += 1
            self._bytes += len(frame)
            now = time.monotonic()
            if now - self._mark >= 1.0:
                self.out_fps = self._frames / (now - self._mark)
                self.mbps = self._bytes * 8 / 1e6 / (now - self._mark)
                self._frames = self._bytes = 0
                self._mark = now

    def stats(self):
        if time.monotonic() - self._last_push > 2.0:
            return None
        return {"fps": round(self.out_fps, 1), "mbps": round(self.mbps, 2)}

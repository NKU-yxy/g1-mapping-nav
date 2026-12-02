"""Publish depth JPEGs from Hiking's buffer, or from the idle D435i during handoff standby."""
import os
import signal
import struct
import time
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs

SERIAL = os.environ['G1_DEPTH_SERIAL']   # D435i serial number, see config/robot.env.example
SHARED = Path('/dev/shm/camera_depth_' + SERIAL)
SHAPE = (270, 480)
running = True


def standby_process():
    for proc in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = proc.read_bytes().split(b'\0')
        except OSError:
            continue
        if b'--direct-handoff' in args and any(arg.endswith(b'/runtime/service_v1.py') for arg in args):
            return proc
    return None


def publish(z, stamp):
    valid = np.isfinite(z) & (z > 0)
    level = np.uint8(255 * (1 - np.clip(np.where(valid, z, 0) / 4, 0, 1)))
    image = cv2.applyColorMap(level, cv2.COLORMAP_TURBO)
    image[~valid] = 0
    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 82])
    if ok:
        tmp = Path('depth-preview.tmp')
        tmp.write_bytes(jpeg.tobytes())
        os.utime(str(tmp), (stamp, stamp))
        tmp.replace('depth.jpg')


def read_shared(previous):
    with SHARED.open('rb', buffering=0) as stream:
        header = stream.read(32)
        ts, busy, term, count = struct.unpack_from('<dIII', header)
        key = (ts, count)
        if busy or term or not count or key == previous:
            return previous
        now = time.time()
        # The stock producer timestamps with wall time and V1 uses monotonic time.
        age = min((now-ts, time.monotonic()-ts), key=abs)
        if not 0 <= age < 2:
            return previous
        data = stream.read(480 * 270 * 4)
        stream.seek(0)
        if len(data) != 480 * 270 * 4 or stream.read(32) != header:
            return previous
    publish(np.frombuffer(data, '<f4').reshape(SHAPE), now-age)
    return key


def capture_standby(owner):
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(SERIAL)
    cfg.enable_stream(rs.stream.depth, 480, 270, rs.format.z16, 15)
    if not owner.exists() or SHARED.exists():
        return
    profile = pipe.start(cfg)
    try:
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        last = 0.
        deadline = time.monotonic() + 2
        while running and owner.exists() and not SHARED.exists():
            frames = pipe.poll_for_frames()
            now = time.monotonic()
            if frames:
                depth = frames.get_depth_frame()
                if depth:
                    deadline = now + 2
                    if now-last >= .16:
                        publish(np.asarray(depth.get_data()) * scale, time.time())
                        last = now
            if now > deadline:
                raise RuntimeError('no new depth frames')
            time.sleep(.02)
    finally:
        pipe.stop()


def stop(*_):
    global running
    running = False


def main():
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    prev = None
    while running:
        try:
            if SHARED.exists():
                prev = read_shared(prev)
                time.sleep(.18)
            else:
                prev = None
                owner = standby_process()
                if owner is not None:
                    capture_standby(owner)
                else:
                    time.sleep(.25)
        except (RuntimeError, OSError, ValueError, struct.error) as exc:
            print('depth preview:', exc, flush=True)
            time.sleep(.6)


if __name__ == '__main__':
    main()

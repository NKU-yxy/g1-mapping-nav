"""Read the D435i colour stream already published by the Unitree video service."""
import fcntl
from pathlib import Path
import time

import cv2
import numpy as np
import gi
gi.require_version('Gst', '1.0')
gi.require_version('GstApp', '1.0')
from gi.repository import Gst, GstApp

Gst.init(None)
root = Path(__file__).resolve().parent
lock = (root / 'rgb_capture.lock').open('a')
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
pipeline_spec = (
    'udpsrc multicast-group=230.1.1.1 multicast-iface=eth0 port=1720 auto-multicast=true '
    'buffer-size=524288 caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96" '
    '! rtpjitterbuffer latency=100 ! rtph264depay ! h264parse ! avdec_h264 '
    '! videoconvert ! videoscale '
    '! video/x-raw,format=BGR,width=424,height=240 '
    '! appsink name=frames drop=true max-buffers=1 sync=false'
)

def capture():
    pipe = Gst.parse_launch(pipeline_spec)
    sink = pipe.get_by_name('frames')
    try:
        pipe.set_state(Gst.State.PLAYING)
        last = 0.
        while True:
            sample = sink.try_pull_sample(4 * Gst.SECOND)
            if sample is None:
                error = pipe.get_bus().pop_filtered(Gst.MessageType.ERROR)
                raise RuntimeError(str(error.parse_error()[0]) if error else '未收到原厂彩色视频帧')
            if time.monotonic()-last < .19:
                continue
            buf = sample.get_buffer()
            pixels = np.frombuffer(buf.extract_dup(0,buf.get_size()),dtype=np.uint8).reshape(240,424,3)
            ok, jpg = cv2.imencode('.jpg',pixels,[cv2.IMWRITE_JPEG_QUALITY,78])
            if not ok:
                continue
            data = jpg.tobytes()
            last = time.monotonic()
            tmp = root / 'rgb-stream.tmp'
            tmp.write_bytes(data)
            tmp.replace(root / 'rgb.jpg')
    finally:
        pipe.set_state(Gst.State.NULL)

while True:
    try:
        capture()
    except Exception as error:
        print(error, flush=True)
        time.sleep(1)

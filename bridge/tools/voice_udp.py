#!/usr/bin/env python3
"""Voice relay: UDP text on 127.0.0.1:47910 -> G1 TtsMaker (official audio RPC, voice only).

Runs in the stock Unitree venv (unitree_sdk2py), not in ROS Noetic, so the patrol node never
imports the SDK. It never touches motion: only g1.audio AudioClient.TtsMaker.
    run_voice.sh                        # = stock venv python tools/voice_udp.py --iface eth0
    python3 tools/voice_udp.py --dry    # print only (laptop / no SDK)
Bounded: newest 4 messages kept, the same text is not repeated within 5 s, one RPC at a time.
"""
import argparse
import collections
import socket
import sys
import threading
import time


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--port", type=int, default=47910)
    ap.add_argument("--speaker", type=int, default=0)
    ap.add_argument("--dry", action="store_true", help="print instead of speaking")
    args = ap.parse_args(argv)

    speak = None
    if not args.dry:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
        ChannelFactoryInitialize(0, args.iface)
        client = AudioClient()
        client.SetTimeout(3.0)
        client.Init()
        speak = lambda text: client.TtsMaker(text, args.speaker)  # noqa: E731

    queue, cv = collections.deque(maxlen=4), threading.Condition()
    recent = {}

    def worker():
        while True:
            with cv:
                while not queue:
                    cv.wait()
                text = queue.popleft()
            stamp = time.strftime("%H:%M:%S")
            if speak is None:
                print("%s VOICE %s" % (stamp, text), flush=True)
                continue
            try:
                code = speak(text)
                print("%s VOICE %s -> %r" % (stamp, text, code), flush=True)
                time.sleep(min(6.0, 0.25 * len(text) + 0.5))   # let one sentence finish
            except Exception as exc:   # keep relaying; the patrol log has the text anyway
                print("%s VOICE_ERROR %s: %r" % (stamp, text, exc), flush=True)

    threading.Thread(target=worker, daemon=True).start()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", args.port))
    print("voice relay on 127.0.0.1:%d dry=%s" % (args.port, args.dry), flush=True)
    while True:
        data, _ = sock.recvfrom(512)
        text = data.decode("utf-8", "replace").strip()[:120]
        now = time.monotonic()
        if not text or now - recent.get(text, -1e9) < 5.0:
            continue
        recent[text] = now
        if len(recent) > 64:
            recent.clear()
        with cv:
            queue.append(text)
            cv.notify()


if __name__ == "__main__":
    sys.exit(main())

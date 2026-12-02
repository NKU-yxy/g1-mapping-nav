#!/usr/bin/env python3
"""Minimal rosbridge-v2 WebSocket server for the goal page (no rosbridge install).

The PC2 image has no ros-noetic-rosbridge-server, so this node speaks just the
subset of the rosbridge v2 JSON protocol that `web/index.html` uses:

  client -> server : set_level, advertise, publish, subscribe, unsubscribe
  server -> client : publish, status

Only topics under the whitelist prefix are accepted, so /tf (and everything else)
is refused exactly like the rosbridge whitelist in launch/hiking_web.launch.
This node only carries /hiking_nav/* traffic; it never touches cmd_vel.

  ./ws_ros.py --port 9090 --allow /hiking_nav
"""
import argparse
import importlib
import json
import threading

import rospy
import tornado.ioloop
import tornado.web
import tornado.websocket
from genpy import message as genpy_message


def to_dict(value):
    if isinstance(value, (bool, int, float, str)) or value is None:
        return value
    if isinstance(value, bytes):
        return list(value)
    if isinstance(value, rospy.Time):
        return {'secs': value.secs, 'nsecs': value.nsecs}
    if isinstance(value, (list, tuple)):
        return [to_dict(v) for v in value]
    out = {}
    for slot in getattr(value, '__slots__', ()):
        out[slot] = to_dict(getattr(value, slot))
    return out


class MessageTypes:
    """Resolve 'pkg/Msg' -> class, filling the header stamp for sensor-less goals."""

    def __init__(self):
        self._cache = {}

    def get(self, name):
        if name in self._cache:
            return self._cache[name]
        if '/' not in name:
            raise ValueError('bad type %r' % name)
        pkg, cls = name.split('/', 1)
        mod = importlib.import_module(pkg + '.msg')
        msg_class = getattr(mod, cls)
        self._cache[name] = msg_class
        return msg_class

    def build(self, name, data):
        msg_class = self.get(name)
        msg = msg_class()
        genpy_message.fill_message_args(msg, [data or {}])
        stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
        if stamp is not None and stamp.secs == 0 and stamp.nsecs == 0:
            msg.header.stamp = rospy.Time.now()
            if not getattr(msg.header, 'frame_id', '') and 'PoseStamped' in name:
                msg.header.frame_id = 'map'
        return msg


TYPES = MessageTypes()


class Handler(tornado.websocket.WebSocketHandler):
    def initialize(self, allow_prefixes):
        self.allow_prefixes = tuple(allow_prefixes)
        self.publishers = {}
        self.pub_types = {}
        self.subscribers = {}
        self.last_push = {}
        self.closed = False

    def check_origin(self, origin):
        return True

    def allowed(self, topic):
        return any(topic == p or topic.startswith(p.rstrip('/') + '/') for p in self.allow_prefixes)

    def send_json(self, obj):
        if self.closed:
            return
        try:
            self.write_message(json.dumps(obj))
        except tornado.websocket.WebSocketClosedError:
            self.closed = True

    def status(self, level, text):
        self.send_json({'op': 'status', 'level': level, 'msg': text})

    def open(self):
        rospy.loginfo('web client %s connected', self.request.remote_ip)

    def on_close(self):
        self.closed = True
        for sub in self.subscribers.values():
            sub[1].unregister()
        for pub in self.publishers.values():
            pub.unregister()
        self.subscribers.clear()
        self.publishers.clear()

    def on_message(self, raw):
        try:
            msg = json.loads(raw)
        except ValueError:
            self.status('error', 'invalid JSON')
            return
        op = msg.get('op')
        if op == 'set_level':
            return
        if op == 'advertise':
            self.on_advertise(msg)
        elif op == 'publish':
            self.on_publish(msg)
        elif op == 'subscribe':
            self.on_subscribe(msg)
        elif op == 'unsubscribe':
            self.on_unsubscribe(msg)
        else:
            self.status('warning', 'unsupported op %r' % op)

    def on_advertise(self, msg):
        topic = str(msg.get('topic', ''))
        if not self.allowed(topic):
            self.status('warning', '%s is not permitted: topic is not on the whitelist' % topic)
            return
        if topic in self.publishers:
            return
        try:
            pub = rospy.Publisher(topic, TYPES.get(str(msg.get('type', ''))),
                                  queue_size=int(msg.get('queue_size') or 1),
                                  latch=bool(msg.get('latch')))
        except Exception as exc:  # bad type name
            self.status('error', 'advertise %s failed: %s' % (topic, exc))
            return
        self.publishers[topic] = pub
        self.pub_types[topic] = str(msg.get('type', ''))
        self.status('none', 'advertised %s' % topic)

    def on_publish(self, msg):
        topic = str(msg.get('topic', ''))
        if not self.allowed(topic):
            self.status('warning', '%s is not permitted: topic is not on the whitelist' % topic)
            return
        pub = self.publishers.get(topic)
        if pub is None:
            self.status('error', 'publish to %s before advertise' % topic)
            return
        try:
            msg_type = str(msg.get('type') or self.pub_types.get(topic) or '')
            pub.publish(TYPES.build(msg_type, msg.get('msg')))
        except Exception as exc:
            self.status('error', 'publish %s failed: %s' % (topic, exc))

    def on_subscribe(self, msg):
        topic = str(msg.get('topic', ''))
        if not self.allowed(topic):
            self.status('warning', '%s is not permitted: topic is not on the whitelist' % topic)
            return
        if topic in self.subscribers:
            return
        try:
            msg_class = TYPES.get(str(msg.get('type', '')))
        except Exception as exc:
            self.status('error', 'subscribe %s failed: %s' % (topic, exc))
            return
        throttle = float(msg.get('throttle_rate') or 0) / 1000.0
        loop = tornado.ioloop.IOLoop.current()

        def callback(data, topic=topic, throttle=throttle):
            stamp = rospy.get_time()
            rospy.logdebug('cb %s', topic)
            if throttle > 0 and stamp - self.last_push.get(topic, 0.0) < throttle:
                return
            self.last_push[topic] = stamp
            payload = {'op': 'publish', 'topic': topic, 'msg': to_dict(data)}
            loop.add_callback(self.send_json, payload)

        rospy.loginfo('subscribe %s as %s throttle=%.3f', topic, msg_class.__name__, throttle)
        self.subscribers[topic] = (msg_class, rospy.Subscriber(topic, msg_class, callback, queue_size=1))
        self.status('none', 'subscribed %s' % topic)

    def on_unsubscribe(self, msg):
        topic = str(msg.get('topic') or msg.get('id') or '')
        entry = self.subscribers.pop(topic, None)
        if entry:
            entry[1].unregister()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=9090)
    parser.add_argument('--allow', action='append', default=None,
                        help='allowed topic prefix (repeatable, default /hiking_nav)')
    args = parser.parse_args()
    allow = args.allow or ['/hiking_nav']

    rospy.init_node('wk_hiking_web_ws', anonymous=False, disable_signals=True)
    app = tornado.web.Application([(r'/.*', Handler, {'allow_prefixes': allow})])
    app.listen(args.port, address='0.0.0.0')
    rospy.loginfo('rosbridge-compatible websocket on ws://0.0.0.0:%d allow=%s', args.port, allow)
    threading.Thread(target=rospy.spin, daemon=True).start()
    tornado.ioloop.IOLoop.current().start()


if __name__ == '__main__':
    main()

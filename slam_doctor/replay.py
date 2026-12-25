"""Replay a recorded rosbag2 through the same checks as the live node, with bag time as the clock.

`feed` is pure (message-like objects in, SlamDoctor updated) so it is tested without ROS; `read_bag` needs rosbag2_py
and the message packages installed, but no running ROS graph."""
import math

import numpy as np

from .features import image_stats, to_gray

TYPES = {'tf2_msgs/msg/TFMessage': 'tf', 'nav_msgs/msg/Odometry': 'odom', 'sensor_msgs/msg/LaserScan': 'scan',
         'nav_msgs/msg/OccupancyGrid': 'map', 'sensor_msgs/msg/Image': 'image'}


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def feed(d, topic, kind, msg, t, ns='', map_frame='map', odom_frame='odom', image_topic='', last_img=None):
    """Give one message (received at bag time t, seconds) to the doctor. Returns True if it was used."""
    ns = ('/' + ns.strip('/')) if ns else ''
    if d.started is None:
        d.started = t
    if kind == 'tf' and topic == f'{ns}/tf':
        for x in msg.transforms:
            if x.header.frame_id.lstrip('/') == map_frame.lstrip('/') and x.child_frame_id.lstrip('/') == odom_frame.lstrip('/'):
                tr = x.transform.translation
                d.map_odom(tr.x, tr.y, _yaw(x.transform.rotation), t)
                return True
    elif kind == 'odom' and topic == f'{ns}/odom':
        d.odom(msg.pose.pose.position.x, msg.pose.pose.position.y, t)
        return True
    elif kind == 'scan' and topic == f'{ns}/scan':
        d.scan(t)
        return True
    elif kind == 'map' and topic == f'{ns}/map':
        a = np.asarray(msg.data, dtype=np.int8)
        d.map_stats(int((a == 0).sum()), int((a > 50).sum()), int((a < 0).sum()), t)
        return True
    elif kind == 'image' and image_topic and topic == image_topic:
        d.image(t)
        if last_img is not None and t - last_img[0] < 1.0:      # same 1 Hz limit as the live node
            return True
        if last_img is not None:
            last_img[0] = t
        g = to_gray(bytes(msg.data), msg.width, msg.height, msg.step, msg.encoding)
        if g is not None:
            d.frame(image_stats(g), t)
        return True
    return False


def read_bag(path):
    """Yield (topic, kind, message, seconds) for every message of a known type in a rosbag2."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    while r.has_next():
        topic, data, ns = r.read_next()
        kind = TYPES.get(types.get(topic))
        if kind:
            yield topic, kind, deserialize_message(data, get_message(types[topic])), ns / 1e9


def replay(d, records, **kw):
    """Feed all records; returns the bag time of the last message (or None if the bag had nothing usable)."""
    last, last_img = None, [-1e18]
    for topic, kind, msg, t in records:
        if feed(d, topic, kind, msg, t, last_img=last_img, **kw):
            last = t
    return last


_SUFFIXES = {'/odom': 'odom', '/scan': 'scan', '/map': 'map', '/tf': 'tf'}


def discover_namespaces(topics):
    """Robot namespaces found in a list of topic names (a bag's, or the live graph's): the prefix in front of a
    `/tf` or `/odom` topic. `/tf`, `/odom` alone give '' (a single un-namespaced robot). Needs `/tf` or `/odom`, since
    a namespace with only a map or scan has nothing to compare against. Returns a sorted list of prefixes
    such as ['/robot1', '/robot2']."""
    found = {}
    for t in topics:
        for suf, kind in _SUFFIXES.items():
            if t.endswith(suf):
                found.setdefault(t[:-len(suf)], set()).add(kind)
    return sorted(ns for ns, kinds in found.items() if kinds & {'tf', 'odom'})


def replay_all(make_doctor, records, namespaces=None, **kw):
    """One doctor per robot namespace from the same recording. `records` is consumed once. Namespaces default to
    those discovered in the records. Returns {namespace: (doctor, last bag time or None)}."""
    records = list(records)
    namespaces = discover_namespaces({r[0] for r in records}) if namespaces is None else namespaces
    out = {}
    for ns in namespaces:
        d = make_doctor()
        out[ns] = (d, replay(d, records, ns=ns, **kw))
    return out

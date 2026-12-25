#!/usr/bin/env python3
"""slam_doctor - attach to a running SLAM (any backend) and report its health: loop closures, tracking, map growth."""
import argparse
import json
import math
import time

from . import __version__
from .core import HINTS, SlamDoctor


def fmt(findings, hints=False):
    icon = {'ERROR': '\033[31mERROR\033[0m', 'WARN': '\033[33mWARN \033[0m', 'INFO': 'INFO ', 'OK': '\033[32mOK   \033[0m'}
    out = []
    for x in findings:
        out.append(f'{icon[x.level]} [{x.code}] {x.msg}')
        if hints and x.code in HINTS and x.level != 'OK':
            out.append(f'      -> {HINTS[x.code]}')
    return '\n'.join(out)


def to_json(findings, summary, ns, now_wall):
    from . import _doctor_json as dj
    out = {'time': now_wall, 'ns': ns, 'ok': not any(x.level == 'ERROR' for x in findings),
           'summary': summary,
           'findings': [dict(x.__dict__, hint=HINTS.get(x.code)) for x in findings]}
    shared = dj.envelope('slam_doctor', dj.pkg_version('slam_doctor'), [(x.level, x.code, x.msg) for x in findings])
    for old, new in zip(out['findings'], shared['findings']):      # old keys stay; the shared ones go beside them
        old.update(severity=new['severity'], message=new['message'], evidence=new['evidence'])
    return json.dumps(dict(out, **{k: v for k, v in shared.items() if k != 'findings'}))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def calibrate_main(directory):
    import glob
    import os
    from .features import KEYPOINTS_MIN, KEYPOINTS_MIN_PROXY, SHARPNESS_MIN, calibrate
    paths = sorted(p for e in ('png', 'jpg', 'jpeg') for p in glob.glob(os.path.join(directory, f'*.{e}')))
    if not paths:
        print(f'error: no .png/.jpg frames in {directory}')
        return 2
    paths = paths[::max(1, len(paths) // 60)]          # ~60 frames is plenty
    try:
        r = calibrate(paths)
    except ImportError:
        print('error: --calibrate needs OpenCV to read the frames (pip install opencv-python-headless)')
        return 2
    except ValueError:
        print(f'error: none of the frames in {directory} could be read as images')
        return 2
    cur = KEYPOINTS_MIN if r['orb'] else KEYPOINTS_MIN_PROXY
    print(f'{r["frames"]} frames from {directory} ({"OpenCV ORB fast7" if r["orb"] else "NumPy proxy"})')
    for k in ('keypoints', 'sharpness'):
        print(f'  {k:10s} min {r[k]["min"]:7.0f}  p5 {r[k]["p5"]:7.0f}  median {r[k]["median"]:7.0f}')
    print(f'  brightness min {r["mean_brightness"]["min"]:.0f}  median {r["mean_brightness"]["median"]:.0f}  max {r["mean_brightness"]["max"]:.0f}')
    print(f'suggested KEYPOINTS_MIN={r["suggest"]["KEYPOINTS_MIN"]} (now {cur}), SHARPNESS_MIN={r["suggest"]["SHARPNESS_MIN"]} (now {SHARPNESS_MIN})')
    return 0


def main(argv=None):
    import sys
    args_list = list(sys.argv[1:] if argv is None else argv)
    args_list = [x for a in args_list for x in (a.split('=', 1) if a.startswith('--calibrate=') else [a])]
    if '--calibrate' in args_list:                       # no ROS needed
        i = args_list.index('--calibrate')
        if i + 1 >= len(args_list):
            print('error: --calibrate needs a directory of frames')
            return 2
        return calibrate_main(args_list[i + 1])
    import numpy as np
    try:
        import rclpy
    except ImportError:
        # pip install brings the doctor but not rclpy: that only comes from a ROS 2 install
        print('slam_doctor needs a ROS 2 environment (rclpy was not found). Source ROS 2 first '
              '(`source /opt/ros/<distro>/setup.bash`).')
        return 2
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from tf2_msgs.msg import TFMessage
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from .features import image_stats, to_gray

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--version', action='version', version=f'slam_doctor {__version__}')
    ap.add_argument('--ns', default='', help='robot namespace, e.g. robot1')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--image', default='', help='camera topic for feature-quality checks, e.g. /camera/image_raw')
    ap.add_argument('--period', type=float, default=2.0, help='report period (s)')
    ap.add_argument('--once', type=float, default=0.0, help='watch N seconds, print one report, exit 1 on ERROR')
    ap.add_argument('--json', action='store_true', help='print one JSON object per report')
    ap.add_argument('--hints', action='store_true', help='suggest a next step under each finding')
    ap.add_argument('--learn', type=float, default=0.0, metavar='SECS',
                    help='watch a healthy robot for SECS, write the normal map->odom and odom rates to --baseline-file, exit')
    ap.add_argument('--baseline-file', default='slam_baseline.json', help='where --learn writes, and --baseline reads')
    ap.add_argument('--baseline', action='store_true', help='also flag streams far slower or faster than the learned baseline')
    ap.add_argument('--calibrate', metavar='DIR', help='measure your own camera frames and suggest thresholds, then exit')
    ap.add_argument('--events', help='append the correction/loop-closure timeline to this JSONL file')
    ap.add_argument('--bag', metavar='DIR', help='check a recorded rosbag2 offline (bag time as the clock), print one report, exit 1 on ERROR; no live ROS needed')
    ap.add_argument('--all-ns', action='store_true', help='with --bag: find every robot namespace in the bag (prefixes of /tf or /odom) and report each one')
    ap.add_argument('--diagnostics', action='store_true', help='also publish /diagnostics')
    args, ros_args = ap.parse_known_args(argv)

    if args.bag and args.all_ns:
        from .replay import read_bag, replay_all
        runs = replay_all(lambda: SlamDoctor(need_images=bool(args.image)), read_bag(args.bag),
                          map_frame=args.map_frame, odom_frame=args.odom_frame, image_topic=args.image)
        runs = {ns: (d, end) for ns, (d, end) in runs.items() if end is not None}
        if not runs:
            print(f'error: no robot namespaces with usable messages in {args.bag}')
            return 2
        bad = False
        for ns, (d, end) in sorted(runs.items()):
            found = d.diagnose(end)
            bad = bad or any(x.level == 'ERROR' for x in found)
            if args.json:
                print(to_json(found, d.summary(end), ns, time.time()))
            else:
                print(f'--- slam_doctor offline {args.bag} ns="{ns}": {end - d.started:.0f} s of bag time ---')
                print(fmt(found, args.hints))
        return 1 if bad else 0

    if args.bag:
        from .replay import read_bag, replay
        d = SlamDoctor(need_images=bool(args.image))
        end = replay(d, read_bag(args.bag), ns=args.ns, map_frame=args.map_frame, odom_frame=args.odom_frame, image_topic=args.image)
        if end is None:
            print(f'error: no usable messages (tf, odom, scan, map, image) in {args.bag}')
            return 2
        found = d.diagnose(end)
        if args.json:
            print(to_json(found, d.summary(end), args.ns, time.time()))
        else:
            print(f'--- slam_doctor offline {args.bag}: {end - d.started:.0f} s of bag time ---')
            print(fmt(found, args.hints))
        return 1 if any(x.level == 'ERROR' for x in found) else 0

    rclpy.init(args=ros_args)
    node = Node('slam_doctor')
    d = SlamDoctor(need_images=bool(args.image))
    if args.baseline:
        from .baseline import load
        try:
            d.baseline = load(args.baseline_file)
        except ValueError as e:
            ap.error(str(e))
    if args.learn:
        args.once = args.learn
    ns = ('/' + args.ns.strip('/')) if args.ns else ''
    clock = time.monotonic
    rel = QoSProfile(depth=100)
    mp = ('' if not args.map_frame else args.map_frame).lstrip('/')
    od = args.odom_frame.lstrip('/')

    def on_tf(m):
        for t in m.transforms:
            if t.header.frame_id.lstrip('/') == mp and t.child_frame_id.lstrip('/') == od:
                tr, q = t.transform.translation, t.transform.rotation
                d.map_odom(tr.x, tr.y, yaw_of(q), clock())
    node.create_subscription(TFMessage, f'{ns}/tf', on_tf, rel)
    node.create_subscription(Odometry, f'{ns}/odom',
                             lambda m: d.odom(m.pose.pose.position.x, m.pose.pose.position.y, clock()), qos_profile_sensor_data)

    node.create_subscription(LaserScan, f'{ns}/scan', lambda m: d.scan(clock()), qos_profile_sensor_data)

    def on_map(m):
        a = np.asarray(m.data, dtype=np.int8)
        d.map_stats(int((a == 0).sum()), int((a > 50).sum()), int((a < 0).sum()), clock())
    node.create_subscription(OccupancyGrid, f'{ns}/map', on_map, QoSProfile(depth=1, durability=1, reliability=1))

    last_img = [0.0]
    if args.image:
        def on_img(m):
            d.image(clock())
            if clock() - last_img[0] < 1.0:        # 1 Hz is plenty and keeps the doctor light
                return
            last_img[0] = clock()
            g = to_gray(bytes(m.data), m.width, m.height, m.step, m.encoding)
            if g is not None:
                d.frame(image_stats(g), clock())
        node.create_subscription(Image, args.image, on_img, qos_profile_sensor_data)

    diag_pub = node.create_publisher(DiagnosticArray, '/diagnostics', 10) if args.diagnostics else None
    lvl = {'OK': DiagnosticStatus.OK, 'INFO': DiagnosticStatus.OK, 'WARN': DiagnosticStatus.WARN,
           'ERROR': DiagnosticStatus.ERROR}
    written = [0]

    def flush_events():
        if args.events and len(d.events) > written[0]:
            with open(args.events, 'a') as fh:
                for e in d.events[written[0]:]:
                    fh.write(json.dumps(e) + '\n')
            written[0] = len(d.events)

    def report():
        now = clock()
        found = d.diagnose(now)
        if args.json:
            print(to_json(found, d.summary(now), args.ns, time.time()), flush=True)
        else:
            s = d.summary(now)
            print(f'\n--- slam_doctor {time.strftime("%H:%M:%S")} ns="{args.ns}" score={s["score"]} '
                  f'corrections={s["corrections"]} travel={s["travel_m"]}m ---')
            print(fmt(found, args.hints), flush=True)
        if diag_pub:
            msg = DiagnosticArray()
            msg.header.stamp = node.get_clock().now().to_msg()
            for x in found:
                msg.status.append(DiagnosticStatus(level=lvl[x.level], name=f'slam_doctor/{x.code}',
                                                   message=x.msg, hardware_id=args.ns or 'slam'))
            diag_pub.publish(msg)
        flush_events()
        return found

    exit_code, start = [0], clock()
    d.started = start

    def tick():
        if args.once and clock() - start >= args.once:
            if args.learn:
                from .baseline import learn, save
                learned = learn(d.arrivals)
                save(learned, args.baseline_file)
                print(f'learned {len(learned)} streams -> {args.baseline_file}: ' +
                      ', '.join(f'{k} {v["hz"]:g} Hz' for k, v in sorted(learned.items())), flush=True)
                raise SystemExit
            exit_code[0] = 1 if any(x.level == 'ERROR' for x in report()) else 0
            raise SystemExit
        if not args.once:
            report()
    node.create_timer(args.once or args.period, tick)
    node.get_logger().info(f'watching {ns or "/"} {mp}->{od} - Ctrl+C to stop')
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return exit_code[0]


if __name__ == '__main__':
    raise SystemExit(main())

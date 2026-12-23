from types import SimpleNamespace as NS

from slam_doctor.core import SlamDoctor
from slam_doctor.replay import feed, replay


def tf(x, t, parent='map', child='odom'):
    tr = NS(translation=NS(x=x, y=0.0, z=0.0), rotation=NS(x=0.0, y=0.0, z=0.0, w=1.0))
    return ('/tf', 'tf', NS(transforms=[NS(header=NS(frame_id=parent), child_frame_id=child, transform=tr)]), t)


def odom(t):
    return ('/odom', 'odom', NS(pose=NS(pose=NS(position=NS(x=t * 0.1, y=0.0)))), t)


def test_replay_uses_bag_time_and_sees_a_silent_tracker():
    d = SlamDoctor()
    recs = [tf(0.0, float(t)) for t in range(0, 5)] + [odom(float(t)) for t in range(0, 40)]
    end = replay(d, sorted(recs, key=lambda r: r[3]))
    assert end == 39.0 and d.started == 0.0
    codes = [f.code for f in d.diagnose(end)]
    assert 'TRACKING_LOST' in codes            # map->odom went silent at bag time 4 while odometry ran to 39


def test_feed_ignores_other_namespace_and_frames():
    d = SlamDoctor()
    assert feed(d, '/robot2/odom', 'odom', odom(1.0)[2], 1.0, ns='robot1') is False
    assert feed(d, '/tf', 'tf', tf(0, 1.0, child='base')[2], 1.0) is False
    assert feed(d, '/tf', 'tf', tf(0, 1.0)[2], 1.0) is True

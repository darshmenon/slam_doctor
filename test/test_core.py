import math

from slam_doctor.core import SlamDoctor


def codes(d, now):
    return {f.code for f in d.diagnose(now)}


def feed(d, t0, t1, step=0.1, x=0.0, y=0.0, yaw=0.0):
    t = t0
    while t < t1:
        d.map_odom(x, y, yaw, t)
        t += step


def test_healthy():
    d = SlamDoctor()
    feed(d, 0, 10); d.map_stats(1000, 50, 5000, 9)
    assert codes(d, 10) == {'HEALTHY'}


def test_no_map_odom_and_no_map():
    assert codes(SlamDoctor(), 1) == {'NO_MAP_ODOM', 'MAP_NONE'}


def test_tracking_lost_after_silence():
    d = SlamDoctor(); feed(d, 0, 5); d.map_stats(10, 0, 0, 4)
    assert 'TRACKING_LOST' not in codes(d, 6)
    assert 'TRACKING_LOST' in codes(d, 11)


def test_loop_closure_logged_with_size():
    d = SlamDoctor(); feed(d, 0, 2); feed(d, 2, 3, x=0.3, yaw=math.radians(5))
    ev = [e for e in d.events if e['kind'] == 'correction']
    assert len(ev) == 1 and abs(ev[0]['dist'] - 0.3) < 1e-6 and abs(ev[0]['deg'] - 5) < 0.01


def test_small_motion_is_not_a_correction():
    d = SlamDoctor()
    for i in range(50):
        d.map_odom(i * 0.001, 0, 0, i * 0.1)
    assert d.events == []


def test_big_jump_and_storm():
    d = SlamDoctor(); d.map_stats(1, 0, 0, 0)
    for i in range(5):
        feed(d, i * 5, i * 5 + 2, x=i * 0.6)
    c = codes(d, 24)
    assert 'JUMP_STORM' in c and 'BIG_JUMP' in c


def test_flap_counts_resumes():
    d = SlamDoctor(); d.map_stats(1, 0, 0, 0)
    t = 0.0
    for _ in range(4):
        feed(d, t, t + 1); t += 3.0          # 2 s silence each cycle
    d.map_odom(0, 0, 0, t)
    assert 'TRACKING_FLAP' in codes(d, t + 0.1)


def test_map_stall_needs_motion():
    d = SlamDoctor(); feed(d, 0, 40); d.map_stats(500, 0, 0, 0)
    d.map_stats(500, 0, 0, 1)
    assert 'MAP_STALL' not in codes(d, 40)   # not moving: standing still is fine
    for i in range(30):
        d.odom(i * 0.1, 0, 1 + i)            # now drive 2.9 m with a frozen map
    d.map_stats(500, 0, 0, 31)
    d.map_odom(0, 0, 0, 40)
    assert 'MAP_STALL' in codes(d, 41)


def test_map_growth_clears_stall():
    d = SlamDoctor(); feed(d, 0, 60); d.map_stats(500, 0, 0, 0)
    for i in range(30):
        d.odom(i * 0.1, 0, 1 + i)
        d.map_stats(500 + i, 0, 0, 1 + i)
    d.map_odom(0, 0, 0, 59.9)
    assert 'MAP_STALL' not in codes(d, 60)


def test_drift_ratio():
    d = SlamDoctor(); d.map_stats(1, 0, 0, 0)
    for i in range(70):
        d.odom(i * 0.1, 0, i)                # 6.9 m travelled
    for i in range(4):
        feed(d, i * 5, i * 5 + 1, x=i * 0.5)  # 1.5 m of corrections
    assert 'DRIFT_HIGH' in codes(d, 21)


def test_score_and_summary():
    d = SlamDoctor(); feed(d, 0, 3); d.map_stats(1, 0, 0, 0)
    assert d.score(3) == 100
    assert d.score(20) == 60                 # TRACKING_LOST error costs 40
    assert d.summary(3)['corrections'] == 0


def test_baseline_flags_a_slowed_tracker_and_leaves_a_lost_one_to_tracking_lost():
    from slam_doctor import baseline as bl
    d = SlamDoctor(); feed(d, 0, 20, step=0.05); d.map_stats(1000, 50, 5000, 19)
    d.baseline = bl.learn(d.arrivals)
    assert abs(d.baseline['map_odom']['hz'] - 20) < 1.5 and 'odom' not in d.baseline      # odom never fed: no baseline for it
    assert codes(d, 20.0) == {'HEALTHY'}
    feed(d, 20, 30, step=0.125)                                                          # slows to 8 Hz
    got = codes(d, 29.9)
    assert 'RATE_DROP' in got and 'HEALTHY' not in got
    d2 = SlamDoctor(); feed(d2, 0, 20, step=0.05); d2.map_stats(1000, 50, 5000, 19)
    d2.baseline = bl.learn(d2.arrivals)
    got = codes(d2, 40.0)
    assert 'TRACKING_LOST' in got and 'RATE_DROP' not in got
    from slam_doctor.core import HINTS
    assert HINTS['RATE_DROP'] and HINTS['RATE_SPIKE']


def _codes(d, now):
    return {f.code for f in d.diagnose(now)}


def test_map_reset_is_reported_then_expires():
    d = SlamDoctor()
    d.map_stats(34000, 100, 0, 0.0)
    d.map_stats(33000, 100, 0, 1.0)               # small changes are normal
    assert 'MAP_RESET' not in _codes(d, 1.0)
    d.map_stats(4000, 10, 0, 2.0)
    assert 'MAP_RESET' in _codes(d, 3.0)
    assert 'MAP_RESET' not in _codes(d, 100.0)


def test_small_young_map_shrinking_is_not_a_reset():
    d = SlamDoctor()
    d.map_stats(400, 0, 0, 0.0)
    d.map_stats(100, 0, 0, 1.0)
    assert 'MAP_RESET' not in _codes(d, 1.0)


def test_silent_odom_and_scan_are_stale_only_after_being_seen():
    d = SlamDoctor()
    assert not _codes(d, 100.0) & {'ODOM_STALE', 'SCAN_STALE'}
    d.odom(0, 0, 100.0)
    d.scan(100.0)
    assert not _codes(d, 102.0) & {'ODOM_STALE', 'SCAN_STALE'}
    assert {'ODOM_STALE', 'SCAN_STALE'} <= _codes(d, 110.0)


def test_requested_camera_that_never_publishes_or_stops():
    d = SlamDoctor(need_images=True)
    d.started = 0.0
    assert 'IMAGE_NONE' not in _codes(d, 1.0)
    assert 'IMAGE_NONE' in _codes(d, 10.0)
    d.image(10.0)
    assert not _codes(d, 11.0) & {'IMAGE_NONE', 'IMAGE_STALE'}
    assert 'IMAGE_STALE' in _codes(d, 20.0)
    off = SlamDoctor()
    off.started = 0.0
    assert 'IMAGE_NONE' not in _codes(off, 10.0)


def test_baseline_load_rejects_malformed_files(tmp_path):
    import json
    import pytest
    from slam_doctor.baseline import load, save
    good = tmp_path / "g.json"
    save({'odom': {'hz': 20.0, 'jitter': 0.0, 'n': 1}}, str(good))
    assert load(str(good))['odom']['hz'] == 20.0
    for i, text in enumerate(('not json', '[]', '{"streams": []}', '{"streams": {"odom": 5}}',
                              '{"streams": {"odom": {"hz": 0}}}', '{"streams": {"odom": {}}}')):
        p = tmp_path / f"b{i}.json"
        p.write_text(text)
        with pytest.raises(ValueError):
            load(str(p))
    with pytest.raises(ValueError):
        load(str(tmp_path / "missing.json"))


def test_to_json_has_shared_doctor_schema_beside_old_keys():
    import json
    from slam_doctor.core import Finding
    from slam_doctor.doctor import to_json
    j = json.loads(to_json([Finding('ERROR', 'TF_STALE', 'x'), Finding('WARN', 'W', 'y')], {'score': 1}, '', 1.0))
    assert j['schema_version'] == 1 and j['tool'] == 'slam_doctor' and j['status'] == 'error' and j['exit_code'] == 1
    assert j['ok'] is False and j['summary'] == {'score': 1}
    assert [(x['code'], x['severity'], x['message'], x['evidence']) for x in j['findings']] == [
        ('TF_STALE', 'error', 'x', {}), ('W', 'warn', 'y', {})]
    assert j['findings'][0]['level'] == 'ERROR' and j['findings'][0]['msg'] == 'x'


def test_smooth_correction_is_reported_when_steps_are_small():
    from slam_doctor.core import SlamDoctor
    d = SlamDoctor()
    x = 0.0
    for i in range(200):                       # 0.05 m per step: never a counted correction
        d.odom(i * 0.1, 0.0, float(i))
        d.map_odom(x, 0.0, 0.0, float(i))
        x += 0.05
    codes = [f.code for f in d.diagnose(200.0)]
    assert 'SMOOTH_CORRECTION' in codes and 'DRIFT_HIGH' not in codes

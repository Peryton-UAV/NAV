from peryton_nav.core.health import HealthMonitor, HealthConfig, GOOD, DEGRADED, LOST


def feed(m, t0, n, std=0.03, rate=30.0, step=0.01):
    t = t0
    for i in range(n):
        m.update(t, (step * i, 0.0, 1.0), std)
        t += 1.0 / rate
    return t


def test_starts_lost_then_upgrades_with_hysteresis():
    m = HealthMonitor(cfg=HealthConfig(upgrade_samples=10))
    assert m.status.state == LOST
    t = feed(m, 0.0, 9)
    assert m.status.state == LOST          # not enough good samples yet
    t = feed(m, t, 1)
    assert m.status.state == DEGRADED      # one level per run
    feed(m, t, 10)
    assert m.status.state == GOOD


def test_immediate_downgrade_on_high_std():
    m = HealthMonitor(cfg=HealthConfig(upgrade_samples=1))
    t = feed(m, 0.0, 5)
    assert m.status.state == GOOD
    m.update(t, (0.05, 0, 1), 0.3)
    assert m.status.state == DEGRADED
    m.update(t + 0.03, (0.05, 0, 1), 1.0)
    assert m.status.state == LOST


def test_timeout_goes_lost():
    m = HealthMonitor(cfg=HealthConfig(upgrade_samples=1, timeout_s=0.5))
    t = feed(m, 0.0, 5)
    assert m.status.state == GOOD
    m.tick(t + 0.2)
    assert m.status.state == GOOD
    m.tick(t + 0.6)
    assert m.status.state == LOST
    assert "no odometry" in m.status.reason


def test_low_features_degrade_and_lose():
    m = HealthMonitor(cfg=HealthConfig(upgrade_samples=1))
    t = feed(m, 0.0, 5)
    m.set_features(40)
    m.update(t, (0.05, 0, 1), 0.03)
    assert m.status.state == DEGRADED
    m.set_features(5)
    m.update(t + 0.03, (0.05, 0, 1), 0.03)
    assert m.status.state == LOST


def test_pose_jump_is_divergence():
    m = HealthMonitor(cfg=HealthConfig(upgrade_samples=1))
    t = feed(m, 0.0, 5)
    m.update(t, (5.0, 0, 1), 0.03)          # ~5 m in 33 ms
    assert m.status.state == LOST
    assert "jump" in m.status.reason


def test_no_flapping_when_marginal():
    m = HealthMonitor(cfg=HealthConfig(upgrade_samples=20))
    t = feed(m, 0.0, 25)
    t = feed(m, t, 20)
    assert m.status.state == GOOD
    states = []
    for i in range(60):                      # alternate good / bad samples
        m.update(t, (0.0, 0, 1), 0.03 if i % 2 else 0.3)
        t += 1 / 30
        states.append(m.status.state)
    assert set(states[1:]) == {DEGRADED}    # drops once, never bounces back up

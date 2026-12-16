"""Localization health state machine (ROS-free).

GOOD -> DEGRADED -> LOST, with immediate downgrade and slow (hysteresis) upgrade,
so the vehicle doesn't flap between states when VIO is marginal.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from collections import deque

GOOD, DEGRADED, LOST = 0, 1, 2
NAMES = {GOOD: "GOOD", DEGRADED: "DEGRADED", LOST: "LOST"}


@dataclass
class HealthConfig:
    timeout_s: float = 0.5            # no odometry for this long -> LOST
    min_rate_hz: float = 15.0         # slower than this -> DEGRADED
    std_degraded_m: float = 0.15      # position std above -> DEGRADED
    std_lost_m: float = 0.60          # position std above -> LOST
    features_degraded: int = 60       # tracked features below -> DEGRADED (-1 = unknown, ignored)
    features_lost: int = 15           # below -> LOST
    max_speed_mps: float = 8.0        # implied jump faster than this -> LOST (divergence)
    upgrade_samples: int = 30         # consecutive better samples needed to upgrade one level


@dataclass
class HealthStatus:
    state: int = LOST
    reason: str = "no odometry yet"
    position_std_m: float = float("nan")
    tracked_features: int = -1
    rate_hz: float = 0.0
    age_s: float = float("inf")

    @property
    def name(self) -> str:
        return NAMES[self.state]


@dataclass
class HealthMonitor:
    cfg: HealthConfig = field(default_factory=HealthConfig)
    status: HealthStatus = field(default_factory=HealthStatus)
    _last_t: float | None = None
    _last_p: tuple | None = None
    _stamps: deque = field(default_factory=lambda: deque(maxlen=50))
    _better_count: int = 0
    _features: int = -1

    def set_features(self, n: int) -> None:
        self._features = int(n)

    def _classify(self, std: float, rate: float, speed: float) -> tuple[int, str]:
        c, f = self.cfg, self._features
        if speed > c.max_speed_mps:
            return LOST, f"pose jump {speed:.1f} m/s"
        if std > c.std_lost_m:
            return LOST, f"position std {std:.2f} m"
        if 0 <= f < c.features_lost:
            return LOST, f"only {f} features"
        if std > c.std_degraded_m:
            return DEGRADED, f"position std {std:.2f} m"
        if 0 <= f < c.features_degraded:
            return DEGRADED, f"low texture ({f} features)"
        if len(self._stamps) >= 10 and rate < c.min_rate_hz:
            return DEGRADED, f"odometry rate {rate:.0f} Hz"
        return GOOD, "tracking"

    def _apply(self, target: int, reason: str) -> None:
        s = self.status
        if target > s.state:                      # worse: switch immediately
            s.state, s.reason, self._better_count = target, reason, 0
        elif target < s.state:                    # better: require a run of good samples
            self._better_count += 1
            if self._better_count >= self.cfg.upgrade_samples:
                s.state, s.reason, self._better_count = s.state - 1, reason, 0
        else:
            s.reason, self._better_count = reason, 0

    def update(self, t: float, position, position_std_m: float) -> HealthStatus:
        """Feed one odometry sample. t in seconds (monotonic)."""
        speed = 0.0
        if self._last_t is not None and self._last_p is not None and t > self._last_t:
            dt = t - self._last_t
            d = sum((a - b) ** 2 for a, b in zip(position, self._last_p)) ** 0.5
            speed = d / dt
        self._stamps.append(t)
        rate = 0.0
        if len(self._stamps) >= 2 and self._stamps[-1] > self._stamps[0]:
            rate = (len(self._stamps) - 1) / (self._stamps[-1] - self._stamps[0])
        self._last_t, self._last_p = t, tuple(position)

        target, reason = self._classify(position_std_m, rate, speed)
        self._apply(target, reason)
        s = self.status
        s.position_std_m, s.tracked_features, s.rate_hz, s.age_s = position_std_m, self._features, rate, 0.0
        return s

    def tick(self, t: float) -> HealthStatus:
        """Call periodically (e.g. 10 Hz) to detect timeouts."""
        s = self.status
        if self._last_t is None:
            return s
        s.age_s = t - self._last_t
        if s.age_s > self.cfg.timeout_s:
            s.state, s.reason, self._better_count = LOST, f"no odometry for {s.age_s:.1f} s", 0
            self._stamps.clear()
        return s

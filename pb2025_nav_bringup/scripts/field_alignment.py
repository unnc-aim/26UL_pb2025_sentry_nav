"""Rigid planar transforms for matching scans to odometry at their own stamps."""
from math import sin, cos, atan2, hypot, isfinite


def wrap(a):
    return atan2(sin(a), cos(a))


def compose(a, b):
    x, y, t = a
    u, v, r = b
    return x + cos(t) * u - sin(t) * v, y + sin(t) * u + cos(t) * v, wrap(t + r)


def inv(a):
    x, y, t = a
    return -cos(t) * x - sin(t) * y, sin(t) * x - cos(t) * y, -t


def delta(a, b):
    return hypot(a[0] - b[0], a[1] - b[1]), abs(wrap(a[2] - b[2]))


def planar(tf):
    p, q = tf.transform.translation, tf.transform.rotation
    result = (
        p.x,
        p.y,
        atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
    )
    if (
        not all(isfinite(v) for v in result)
        or abs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1.0) > 0.01
    ):
        raise ValueError("invalid planar transform")
    return result


def stationary(samples):
    if len(samples) < 7 or samples[-1][0] - samples[0][0] < 0.60:
        return False
    if any(not 0.0 < b[0] - a[0] < 0.19 for a, b in zip(samples, list(samples)[1:])):
        return False
    return all(
        xy < 0.055 and a < 0.055
        for xy, a in (delta(s[1], samples[-1][1]) for s in samples)
    )


class FrameAlignedMatcher:
    """Pass each match to consensus in the frame of the first scan."""

    def __init__(self, matcher):
        self.matcher = matcher
        self.origin = None
        self.sample = None

    def observe_at(self, odom):
        if self.origin is None:
            self.origin = odom
        self.sample = odom

    def estimate_scan(self, *args):
        from dataclasses import replace

        e = self.matcher.estimate_scan(*args)
        if not e.accepted:
            return e
        a = compose(compose((e.x, e.y, e.yaw), inv(self.sample)), self.origin)
        return replace(e, x=a[0], y=a[1], yaw=a[2])

    def map_to_odom(self, solution):
        return compose((solution.x, solution.y, solution.yaw), inv(self.origin))

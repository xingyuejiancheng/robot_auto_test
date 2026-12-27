"""Towbarless geometry in metres, angles in radians. Reference at the rear axle."""

BASE, TRACK, R = 2.36, 2.12, 0.445
OFFSET, MAIN, LIFT = 1.64, 13.6, 0.18
SCANNER_X, HEIGHT, HFOV = 3.9, 1.15, 2.45


def wheel_targets(speed, steering, *, base=BASE, track=TRACK, radius=R):
    """Return left/right (rear rad/s, front rad) at the requested rear-axle speed."""
    from math import atan, isfinite, pi, tan

    if (
        not all(map(isfinite, (speed, steering, base, track, radius)))
        or min(base, track, radius) <= 0
        or abs(steering) >= pi / 2
    ):
        raise ValueError("invalid Ackermann input")
    curvature = tan(steering) / base
    ratio = curvature * track / 2
    if abs(ratio) >= 1:
        raise ValueError("turn centre inside rear axle")
    return tuple(
        (speed * scale / radius, atan(curvature * base / scale))
        for scale in (1 - ratio, 1 + ratio)
    )

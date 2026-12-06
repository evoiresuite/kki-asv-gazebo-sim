"""Perencana jalur (spline) + pure pursuit. Tanpa dependensi ROS."""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def catmull_rom(pts, step=0.1):
    """Spline Catmull-Rom (centripetal) melewati semua titik. Return list (x,y)."""
    if len(pts) < 3:
        return list(pts)
    p = [pts[0]] + list(pts) + [pts[-1]]
    out = []
    for i in range(1, len(p) - 2):
        p0, p1, p2, p3 = p[i - 1], p[i], p[i + 1], p[i + 2]
        t0 = 0.0
        t1 = t0 + math.dist(p0, p1) ** 0.5 + 1e-6
        t2 = t1 + math.dist(p1, p2) ** 0.5 + 1e-6
        t3 = t2 + math.dist(p2, p3) ** 0.5 + 1e-6
        n = max(2, int(math.dist(p1, p2) / step))
        for k in range(n):
            t = t1 + (t2 - t1) * k / n

            def lerp(a, b, ta, tb):
                w = (t - ta) / (tb - ta)
                return (a[0] * (1 - w) + b[0] * w, a[1] * (1 - w) + b[1] * w)

            a1 = lerp(p0, p1, t0, t1)
            a2 = lerp(p1, p2, t1, t2)
            a3 = lerp(p2, p3, t2, t3)
            b1 = lerp(a1, a2, t0, t2)
            b2 = lerp(a2, a3, t1, t3)
            out.append(lerp(b1, b2, t1, t2))
    out.append(pts[-1])
    return out


def pure_pursuit(pose, path, idx, look=1.0, vmax=0.8, wmax=1.5, tol=0.25):
    """pose=(x,y,yaw). Return (v, w, idx, done)."""
    x, y, yaw = pose
    # maju terus idx ke titik terdekat
    while idx < len(path) - 1 and math.dist((x, y), path[idx]) > math.dist((x, y), path[idx + 1]):
        idx += 1
    if idx >= len(path) - 1 and math.dist((x, y), path[-1]) < tol:
        return 0.0, 0.0, idx, True
    j = idx
    while j < len(path) - 1 and math.dist((x, y), path[j]) < look:
        j += 1
    tx, ty = path[j]
    err = wrap(math.atan2(ty - y, tx - x) - yaw)
    if abs(err) > 0.8:                      # belok di tempat dulu
        return 0.0, max(-wmax, min(wmax, 1.5 * err)), idx, False
    v = vmax * max(0.3, math.cos(err))
    w = 2 * v * math.sin(err) / look
    return v, max(-wmax, min(wmax, w)), idx, False


class PoseTracker:
    """Ubah pose dari Gazebo ke koordinat lapangan (course.py).
    Mode 'abs'  : pose dunia Gazebo (lapangan di tengah) -> +offset.
    Mode 'rel'  : pose relatif titik spawn (odom roda) -> dipasang ke START_POSE."""

    def __init__(self, start, offset):
        self.start, self.offset, self.mode, self.first = start, offset, None, None

    def update(self, x, y, yaw):
        x0, y0, a0 = self.start
        if self.mode is None:
            ax, ay = x + self.offset[0], y + self.offset[1]
            self.mode = "abs" if math.dist((ax, ay), (x0, y0)) < 1.0 else "rel"
            self.first = (x, y, yaw)
        if self.mode == "abs":
            return (x + self.offset[0], y + self.offset[1], wrap(yaw))
        fx, fy, fa = self.first
        dx, dy = x - fx, y - fy
        rx = math.cos(-fa) * dx - math.sin(-fa) * dy
        ry = math.sin(-fa) * dx + math.cos(-fa) * dy
        return (x0 + math.cos(a0) * rx - math.sin(a0) * ry,
                y0 + math.sin(a0) * rx + math.cos(a0) * ry, wrap(a0 + yaw - fa))

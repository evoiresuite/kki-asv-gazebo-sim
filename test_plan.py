import math
from course import *
from planner import *

mk = all_markers() + [BOX_BLUE, BOX_GREEN] + DOCK_BALLS[:0]
pose = list(START_POSE); dt = 0.05; T = 0; mind = 9
for pts, stop, act in SEGMENTS:
    path = catmull_rom(pts); idx = 0
    for _ in range(40000):
        v, w, idx, done = pure_pursuit(tuple(pose), path, idx, vmax=0.3 if act == "dock" else 0.8)
        pose[2] = wrap(pose[2] + w * dt)
        pose[0] += v * math.cos(pose[2]) * dt; pose[1] += v * math.sin(pose[2]) * dt
        T += dt
        mind = min(mind, min(math.dist(pose[:2], m) for m in mk))
        if done: break
    print(act, "ok" if done else "GAGAL", [round(a, 2) for a in pose])
    # putar di tempat ke yaw berhenti
    pose[2] = stop[2]
print("total %.0f s, jarak min ke marker/kotak %.2f m" % (T, mind))

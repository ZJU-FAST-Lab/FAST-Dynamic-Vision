"""Summarise one replayed bag: detections, trajectory estimates and, when the
bag carries Vicon ground truth of the ball (/vicon/ball/ball), the APE of the
estimated ballistic trajectory (traj_utils/PolyTraj on /planning/trajectory).

PASS gate: the best estimate must have RMSE < 0.5 m (a sanity check of the
pipeline, not a reproduction of the paper's Table II).

Ground truth used: the Vicon samples of the first flight, i.e. before the ball
reaches its lowest point (it bounces on the floor afterwards, which the
ballistic model of the paper does not cover). Reported estimates:
  * "7 det": the estimate after the 7th event detection of the throw (the
    paper's Table II uses 7 event + 3 depth observations, 0.18 s),
  * "final": the last estimate published in the bag,
  * "best": the estimate with the lowest RMSE (for reference only).
"""
import math
import sys

import rosbag


def poly_pos(msg, t):
    """Position of a traj_utils/PolyTraj (single segment, highest order first)."""
    out = []
    for coef in (msg.coef_x, msg.coef_y, msg.coef_z):
        v = 0.0
        for c in coef:
            v = v * t + c
        out.append(v)
    return out


def ape(msg, gt):
    t0 = msg.start_time.to_sec()
    errs = []
    for g in gt:
        q = g.pose.pose.position
        p = poly_pos(msg, g.header.stamp.to_sec() - t0)
        errs.append(math.sqrt((p[0] - q.x) ** 2 + (p[1] - q.y) ** 2 + (p[2] - q.z) ** 2))
    return errs


def fmt(errs):
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
    return "mean %.3f min %.3f max %.3f RMSE %.3f m" % (
        sum(errs) / len(errs), min(errs), max(errs), rmse), rmse


def main(out_bag):
    det, depth, trajs, gt = [], [], [], []
    with rosbag.Bag(out_bag) as bag:
        for topic, msg, t in bag.read_messages():
            if topic == "/cam_bullet_point":
                det.append(msg)
            elif topic == "/cam_depth_bullet_point":
                depth.append(msg)
            elif topic == "/planning/trajectory":
                trajs.append((t.to_sec(), msg))
            elif topic == "/vicon/ball/ball":
                gt.append(msg)
    print("[eval] %s: %d event detections, %d depth points, %d trajectory estimates, %d vicon ball poses"
          % (out_bag, len(det), len(depth), len(trajs), len(gt)))
    if not gt:
        ok = len(det) > 0
        print("[eval] detection-only bag (no ground truth): %s" % ("OK" if ok else "NO DETECTIONS"))
        return 0 if ok else 1
    if not trajs:
        print("[eval] no trajectory estimate published")
        return 1

    zs = [g.pose.pose.position.z for g in gt]
    flight = gt[:zs.index(min(zs)) + 1]
    final = trajs[-1][1]
    start = final.start_time.to_sec()
    flight = [g for g in flight if g.header.stamp.to_sec() >= start]
    print("[eval] throw starts at %.3f s; %d Vicon samples in the first flight (%.3f..%.3f s after start)"
          % (start % 1000, len(flight), flight[0].header.stamp.to_sec() - start,
             flight[-1].header.stamp.to_sec() - start))
    same = [(t, m) for t, m in trajs if abs(m.start_time.to_sec() - start) < 1e-6]
    det_t = sorted(d.header.stamp.to_sec() for d in det if d.header.stamp.to_sec() >= start - 1e-6)
    rows = []
    if len(det_t) >= 7:
        after7 = [(t, m) for t, m in same if t >= det_t[6]]
        if after7:
            rows.append(("7 det", after7[0]))
    rows.append(("final", same[-1]))
    best = min(same, key=lambda tm: fmt(ape(tm[1], flight))[1])
    rows.append(("best", best))
    rmses = {}
    for label, (t, m) in rows:
        s, rmses[label] = fmt(ape(m, flight))
        print("[eval] %-5s (traj %d, %.3f s after start): v0=(%.2f, %.2f, %.2f) m/s  APE %s"
              % (label, m.traj_id, t - start, m.coef_x[4], m.coef_y[4], m.coef_z[4], s))
    # sanity gate, not the paper's number: some estimate of the throw must
    # follow the Vicon track to within half a metre
    return 0 if rmses["best"] < 0.5 else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))

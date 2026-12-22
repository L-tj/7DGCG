"""Headless test of 7DGCG on the two bundled scenes.

1. Runs the unmodified scripts/7dgcg_offline.py; the 2D box comes from here instead of the mouse and
   each Open3D window is saved as a PNG file.
2. Repeats the grasp generation with several seeds and checks every grasp again, with code of its own,
   on the full-resolution point cloud: collision with the gripper solids, and grasp on the target.
"""
import argparse
import copy
import csv
import os
import runpy
import sys
import tempfile
import time

import cv2
import numpy as np
import open3d as o3d

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(ROOT, "scripts")
DATA = os.path.join(ROOT, "data", "points_bag", "object2")
sys.path.insert(0, SCRIPTS)

import gripper  # noqa: E402
import load_pc  # noqa: E402

FX, FY, CX, CY = 605.7191772460938, 605.8008422851562, 426.1901550292969, 260.697998046875
WIDTH, HEIGHT = 848, 480
MAX_GRASPS = 8            # max_generate_nums of 7dgcg_offline.py
COLLISION_POINTS = 10     # more points than this inside the gripper solids is a collision

# 2D boxes read from the images (x1, y1, x2, y2)
BOXES = {
    1: {"jar": (443, 210, 515, 333), "tomato": (155, 310, 260, 400), "orange": (504, 190, 569, 262),
        "carton": (175, 145, 284, 308), "white_bottle": (250, 122, 329, 241),
        "black_bottle": (352, 200, 445, 262), "tea_bottle": (376, 0, 460, 200)},
    2: {"jar": (313, 208, 371, 302), "tomato": (475, 225, 540, 266), "orange": (398, 200, 454, 260),
        "carton": (350, 92, 402, 202), "pink_bottle": (287, 111, 347, 215),
        "black_bottle": (240, 154, 297, 243), "white_bottle": (206, 243, 308, 309)},
}


class Windows:
    """Stands in for the OpenCV mouse window and the Open3D viewer."""

    def __init__(self, out):
        self.out, self.box, self.callback, self.shots, self.name = out, None, None, [], "view"
        cv2.namedWindow = lambda *a, **k: None
        cv2.imshow = lambda *a, **k: None
        cv2.destroyAllWindows = lambda *a, **k: None
        cv2.setMouseCallback = self.set_callback
        cv2.waitKey = self.wait_key
        o3d.visualization.draw_geometries = self.draw

    def set_callback(self, _window, callback):
        self.callback = callback

    def wait_key(self, _delay=0):
        box = self.box() if callable(self.box) else self.box
        self.callback(cv2.EVENT_LBUTTONDOWN, box[0], box[1], 0, None)
        self.callback(cv2.EVENT_LBUTTONDOWN, box[2], box[3], 0, None)
        return 27

    def draw(self, geometries, **_kwargs):
        vis = o3d.visualization.Visualizer()
        vis.create_window(width=2 * WIDTH, height=2 * HEIGHT, visible=True)
        for geometry in geometries:
            vis.add_geometry(geometry)
        # The view of the real camera, at twice its resolution (the scripts turn the scene about x)
        camera = o3d.camera.PinholeCameraParameters()
        camera.intrinsic = o3d.camera.PinholeCameraIntrinsic(2 * WIDTH, 2 * HEIGHT, 2 * FX, 2 * FY, 2 * CX, 2 * CY)
        camera.extrinsic = np.diag([1.0, -1.0, -1.0, 1.0])
        vis.get_view_control().convert_from_pinhole_camera_parameters(camera, allow_arbitrary=True)
        vis.poll_events()
        vis.update_renderer()
        path = os.path.join(self.out, "%s_%d.png" % (self.name, len(self.shots) + 1))
        vis.capture_screen_image(path, do_render=True)
        vis.destroy_window()
        self.shots.append(path)


def rank(grasps):
    """Ranking of 7dgcg_offline.py (lines 59-61)."""
    grasps = np.array(grasps, dtype=object)
    grasps[:, -1] += 0.12 * grasps[:, -2] / np.max(grasps[:, -2])
    return sorted(grasps, key=lambda g: g[-1], reverse=True)


class Checker:
    """Second opinion on a grasp, on the full-resolution cloud, without the code of gripper.py."""

    def __init__(self, cloud, box, depth, cfg):
        self.points = cloud[np.isfinite(cloud).all(axis=1) & (cloud[:, 2] > 0)]
        x1, y1, x2, y2 = box
        patch = depth[y1:y2, x1:x2]
        self.target_depth = np.median(patch[patch > 0]) * 0.001
        self.box, self.cfg = box, cfg

    def __call__(self, grasp):
        """Return (points inside the gripper solids, share of the enclosed points on the target)."""
        cfg = self.cfg
        origin = grasp[0] - 0.01 * grasp[1][0]                  # palm centre (center_height)
        local = (self.points - origin).dot(np.asarray(grasp[1], dtype=float).T)
        along, side, thick = local[:, 0], np.abs(local[:, 1]), np.abs(local[:, 2])
        slab = thick < cfg["finger_depth"] / 2
        half = grasp[2] / 2
        in_length = (along > 0) & (along < cfg["finger_height"])
        palm = slab & (along > -cfg["hand_height"]) & (along < 0) & (side < half + cfg["finger_width"])
        fingers = slab & in_length & (side > half) & (side < half + cfg["finger_width"])
        inside = self.points[slab & in_length & (side < half)]
        if len(inside) == 0:
            return int(palm.sum() + fingers.sum()), 0.0
        u = FX * inside[:, 0] / inside[:, 2] + CX
        v = FY * inside[:, 1] / inside[:, 2] + CY
        x1, y1, x2, y2 = self.box
        hit = (u >= x1) & (u <= x2) & (v >= y1) & (v <= y2) & (np.abs(inside[:, 2] - self.target_depth) < 0.08)
        return int(palm.sum() + fingers.sum()), float(hit.mean())


class Counter:
    """Counts the candidates at the two filters of sample_grasps2."""

    def __init__(self, sampler):
        self.sampler, self.adjust, self.collide = sampler, sampler.translation_hand1, sampler.check_points_collision
        self.tried = self.adjusted = self.free = 0
        self.raw = []
        sampler.translation_hand1 = self.on_adjust
        sampler.check_points_collision = self.on_collide

    def on_adjust(self, centre, matrix, *args, **kwargs):
        self.tried += 1
        self.raw.append([np.array(centre), np.array(matrix), self.sampler.gripper_cfg["max_width"]])
        return self.adjust(centre, matrix, *args, **kwargs)

    def on_collide(self, *args, **kwargs):
        self.adjusted += 1
        result = self.collide(*args, **kwargs)
        self.free += bool(result[0])
        return result


def run_upstream(windows):
    """Run scripts/7dgcg_offline.py as it is and return the grasps of each scene."""
    found = []
    original = gripper.GraspSampler.sample_grasps2

    def recorded(self, *args, **kwargs):
        start = time.perf_counter()
        grasps = original(self, *args, **kwargs)
        found.append((len(grasps), time.perf_counter() - start))
        return grasps

    gripper.GraspSampler.sample_grasps2 = recorded
    boxes = iter([BOXES[1]["jar"], BOXES[2]["jar"]])
    windows.box, windows.name = lambda: next(boxes), "offline_scene"
    np.random.seed(0)
    runpy.run_path(os.path.join(SCRIPTS, "7dgcg_offline.py"), run_name="__main__")
    gripper.GraspSampler.sample_grasps2 = original
    return found


def evaluate(windows, scene, name, box, seeds, limit):
    """Generate grasps for one target with several seeds; return one row per seed."""
    windows.box = box
    start = time.perf_counter()
    full, attention, region, vertex, centre = load_pc.load_select_area1(DATA, nameid=scene)
    load_time = time.perf_counter() - start
    sampler = gripper.GraspSampler(ROOT, "robotiq_85")
    depth = cv2.imread(os.path.join(DATA, "depth%d.png" % scene), cv2.IMREAD_UNCHANGED)
    check = Checker(np.asarray(full.points), box, depth, sampler.gripper_cfg)
    rows, best = [], None
    for seed in range(seeds):
        clouds = copy.deepcopy(region), copy.deepcopy(attention)
        np.random.seed(seed)
        start = time.perf_counter()
        grasps = sampler.sample_grasps2(clouds[0], clouds[1], limit, centre, vertex)
        ranked = rank(grasps) if grasps else []
        elapsed = time.perf_counter() - start

        # Same seed again with counters, outside the timed run
        counted = gripper.GraspSampler(ROOT, "robotiq_85")
        counter = Counter(counted)
        np.random.seed(seed)
        counted.sample_grasps2(copy.deepcopy(region), copy.deepcopy(attention), limit, centre, vertex)

        checks = [check(g) for g in ranked]
        raw_free = sum(check(g)[0] <= COLLISION_POINTS for g in counter.raw)
        rows.append({
            "scene": scene, "object": name, "seed": seed, "grasps": len(ranked), "time_s": round(elapsed, 4),
            "load_s": round(load_time, 3), "tried": counter.tried, "adjusted": counter.adjusted,
            "free_upstream": counter.free, "raw_free": raw_free,
            "free_ours": sum(c[0] <= COLLISION_POINTS for c in checks),
            "free_ours_0pt": sum(c[0] == 0 for c in checks),
            "max_points": max([c[0] for c in checks], default=0),
            "on_target": sum(c[1] >= 0.5 for c in checks),
            "best_free": int(bool(checks) and checks[0][0] <= COLLISION_POINTS),
            "best_on_target": int(bool(checks) and checks[0][1] >= 0.5),
            "best_width_mm": round(1000 * ranked[0][2], 1) if ranked else "",
            "best_score": round(float(ranked[0][-1]), 3) if ranked else "",
        })
        if seed == 0:
            best = ranked
    if best:
        windows.name = "scene%d_%s" % (scene, name)
        rot = np.diag([1.0, -1.0, -1.0])
        shown = [copy.deepcopy(full), sampler.get_show_hand1(best[:6])]
        for geometry in shown:
            geometry.rotate(rot, center=(0.0, 0.0, 0.0))
        windows.draw(shown)
    return rows


def summary(rows):
    total = sum(r["grasps"] for r in rows)
    tried = sum(r["tried"] for r in rows)
    times = [r["time_s"] for r in rows]
    share = (lambda k: 100.0 * sum(r[k] for r in rows) / total if total else 0.0)
    print("[demo] scene %d %-13s grasps/run %4.1f  time median %.3f s max %.3f s  candidates/run %5.1f  "
          "free: start pose %3.0f %%, returned %5.1f %% (0 points: %5.1f %%, worst %d)  on target %5.1f %%  "
          "best grasp on target %d/%d, free %d/%d"
          % (rows[0]["scene"], rows[0]["object"], total / len(rows), np.median(times), max(times),
             tried / len(rows), 100.0 * sum(r["raw_free"] for r in rows) / max(tried, 1),
             share("free_ours"), share("free_ours_0pt"), max(r["max_points"] for r in rows),
             share("on_target"), sum(r["best_on_target"] for r in rows), len(rows),
             sum(r["best_free"] for r in rows), len(rows)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=20)
    parser.add_argument("--objects", choices=["jar", "all"], default="jar")
    parser.add_argument("--limit", type=int, default=MAX_GRASPS, help="stop after this number of grasps")
    parser.add_argument("--box", nargs=2, metavar=("SCENE", "X1,Y1,X2,Y2"), help="only this box, no verdict")
    args = parser.parse_args()
    out = os.environ.get("GCG_RESULTS") or tempfile.mkdtemp(prefix="gcg_")
    windows = Windows(out)

    if args.box:
        box = tuple(int(v) for v in args.box[1].split(","))
        summary(evaluate(windows, int(args.box[0]), "box", box, args.seeds, args.limit))
        print("[demo] pictures in", out)
        return 0

    found = run_upstream(windows)
    for scene, (count, seconds) in enumerate(found, 1):
        print("[demo] 7dgcg_offline.py scene %d: %d grasps in %.3f s" % (scene, count, seconds))

    rows = []
    for scene, boxes in BOXES.items():
        for name, box in boxes.items():
            if name == "jar" or args.objects == "all":
                part = evaluate(windows, scene, name, box, args.seeds, args.limit)
                summary(part)
                rows += part
    with open(os.path.join(out, "grasps.csv"), "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    jar = [r for r in rows if r["object"] == "jar"]
    total = sum(r["grasps"] for r in jar)
    free = sum(r["free_ours"] for r in jar) / total if total else 0.0
    target = sum(r["best_on_target"] for r in jar) / len(jar)
    median = float(np.median([r["time_s"] for r in jar]))
    checks = [
        ("C1 offline script gives %d grasps in both scenes" % MAX_GRASPS,
         [count for count, _ in found] == [MAX_GRASPS] * 2),
        ("C2 collision-free on the full cloud %.1f %% (>= 90)" % (100 * free), free >= 0.9),
        ("C3 best grasp on the target %.1f %% of the runs (>= 90)" % (100 * target), target >= 0.9),
        ("C4 median time %.3f s (< 1)" % median, median < 1.0),
    ]
    for text, passed in checks:
        print("[demo] %s: %s" % (text, "ok" if passed else "NOT MET"))
    good = all(passed for _, passed in checks)
    print("[demo] pictures and grasps.csv in", out)
    print("[demo] RESULT:", "PASS" if good else "FAIL")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())

---
venue: ICRA
year: 2025
repo: L-tj__7DGCG
url: https://github.com/L-tj/7DGCG
commit: 7f21474
paper: Efficient 7-DoF Grasp for Target-Driven Object in Dense Cluttered Scenes
languages: Python
ros: ROS 1 (online node only, not run)
upstream_docker: none
replication_files: Dockerfile, docker/demo.py
base_image: python:3.8-slim-bookworm
gpu_required: "no"
data: bundled (two RGB-D scenes)
demo: "unmodified offline script on the two bundled scenes with a given 2D box, then 20 seeds per scene with an independent collision and on-target check on the full-resolution cloud"
run_command: "docker build -t 7dgcg . && docker run --rm 7dgcg"
result: partial
result_detail: "PASS on our own criterion, no paper number compared (full text not accessible; success rates need the robot): toothpick jar, 2 scenes x 20 seeds: 320/320 grasps collision-free on the full cloud, best grasp on the target 40/40, median 0.22 s on 2 CPUs; 14 objects x 10 seeds: 1108/1120 collision-free, best grasp free and on target 140/140; the picture of the README is matched in kind only (its box and seed are not given)"
fixes: "mouse box and Open3D window replaced from outside (no upstream file changed); Xvfb with software OpenGL; tini because xvfb-run hangs as process 1; CPU build of Open3D and headless OpenCV at the versions of requirements.txt; maths threads set to 2"
image_size: 1.37 GB
build_minutes: 3
work_minutes: 40
date: "2026-12-23"
---

## Summary

The released grasp generator runs without display, ROS or GPU on the two bundled scenes and gives 8 grasps for the target in each. In our own re-check on the full-resolution cloud, the grasps for the README's target (a toothpick jar) are free of collision and on the target.

**No number of the paper was compared.** The paper is closed access and we found no preprint, so we know only its abstract, which claims "higher success rates and reduced runtime compared to baseline methods" on a real robot without figures. The success rates need the robot and could not be repeated in any case. We also do not know whether the paper has an experiment on a public dataset or in simulation; the abstract mentions only real-world ones and the repository has none. The thresholds below are ours. Result: `partial`.

## Repository

One commit, one branch, no licence file. One open issue (#1, "Paper not available"), no pull requests. Offline script, ROS 1 node, two recorded scenes (colour, depth, cloud), and a result picture. `scripts/show_result.py` reads `7DGCG_result.npz` from a fixed path outside the repository; that file is not in the repository. No baseline code, no evaluation script and no robot data.

## Steps

1. Looked for the paper: OpenAlex and Semantic Scholar list it as closed; no arXiv version found; IEEE Xplore page without readable text. No table could be read.
2. Pass criterion, written before the first run and not changed. Target: the toothpick jar, box read from the images (scene 1: 443,210-515,333; scene 2: 313,208-371,302). Upstream defaults.
   - C1: the unmodified `7dgcg_offline.py` ends and gives 8 grasps in both scenes.
   - C2: at least 90 % of the grasps (20 seeds x 2 scenes) are collision-free on the full-resolution cloud. Collision means more than 10 points inside the palm and finger boxes of `params.yaml`.
   - C3: in at least 90 % of the runs the best-ranked grasp is on the target: at least half of the points between the fingers project into the 2D box and lie within 8 cm of the target's median depth.
   - C4: median time of generation and ranking below 1 s on 2 CPUs.
3. First container start printed nothing for three minutes: `xvfb-run` as process 1 does not get the signal it waits for. Fixed with `tini`; no result had been produced before that.
4. Run 1: PASS, median 0.644 s. The maths library started one thread per core of the computer (16) against a limit of 2 CPUs. With 2 threads (runs 2 to 4) the median is 0.21 to 0.23 s. Runs 1 and 2 are identical in everything but the times.
5. Changed the view of the pictures to that of the real camera (after run 1), and PyYAML from 6.0.1 to the 6.0 of `requirements.txt` (before run 4).
6. Run 3: seven objects per scene, 10 seeds each. Extra scripts, not in the repository: time split, display offset, orientation of the normals, origin of the remaining collisions.

The raw outputs and the extra scripts are kept by us and are not in this repository.

Containers ran on 2 CPU cores, without GPU, on a computer shared with other jobs, so the times are indicative.

## Result

Final image, default command (run 4):

```
[demo] 7dgcg_offline.py scene 1: 8 grasps in 0.253 s
[demo] 7dgcg_offline.py scene 2: 8 grasps in 0.208 s
[demo] scene 1 jar  grasps/run 8.0  time median 0.215 s max 0.318 s  candidates/run 47.9  free: start pose 9 %, returned 100.0 % (0 points: 96.9 %, worst 10)  on target 100.0 %  best grasp on target 20/20, free 20/20
[demo] scene 2 jar  grasps/run 8.0  time median 0.214 s max 0.390 s  candidates/run 46.1  free: start pose 5 %, returned 100.0 % (0 points: 97.5 %, worst 1)  on target 99.4 %  best grasp on target 20/20, free 20/20
[demo] RESULT: PASS
```

| Quantity | Paper | Jar, 2 scenes x 20 seeds | 14 objects x 10 seeds |
| --- | --- | --- | --- |
| Grasp success with the robot | not accessible to us | not replicable | not replicable |
| Computing time, median / max | not accessible to us | 0.22 / 0.39 s (run 4) | 0.23 / 3.03 s (run 3) |
| Candidate poses tried per run | not accessible to us | 47 | 45 |
| Start poses free of collision, before the adjustment | - | 133/1880 (7 %) | 334/6329 (5 %) |
| Returned grasps free of collision (at most 10 points) | - | 320/320 | 1108/1120 (98.9 %) |
| Returned grasps with no point at all in the gripper | - | 311/320 | 1084/1120 (96.8 %) |
| Returned grasps on the target | - | 319/320 | 1109/1120 (99.0 %) |
| Best-ranked grasp free and on target | - | 40/40 | 140/140 |

The worst jar grasp has exactly 10 points in the gripper, the limit of our criterion. The time excludes loading and cropping the cloud (about 0.1 s) and the detection of the object.

**Picture.** `data/sence1result.png` shows six grasps, the best in red, around the toothpick jar of scene 1. Our picture shows the same kind of result on the same object: six grasps around the jar, the best in red. The poses are not the same ones. The box and the random seed of the README picture are not given, so a closer comparison is not possible.

## Observations about the code

- **Collisions outside the cropped region are not seen.** All 12 colliding grasps are in scene 2 (carton, black bottle, white bottle; 14 to 464 points). In all 12, none of the points is inside the attention region, the only part of the cloud that is checked (`load_pc.py:161-163`). None was the best-ranked grasp.
- **A full N x N product is computed to read its diagonal** (`gripper.py:591`, `np.dot(vector_p2cam, normals.T).diagonal()`). A row-wise product gives the same values. It takes 0.13 of 0.23 s for the jar of scene 1, and 0.40 of 0.56 s and 0.69 GB for the tea bottle.
- **The normals used in the score are not oriented.** The code turns the normals of the sampling region towards the camera, but the score uses `all_normals` of the attention region (`gripper.py:581`), whose sign is arbitrary, in a signed sum (`tmp_y`, line 686). With these normals also turned to the camera, the poses are the same and the best-ranked grasp changes in 18 of 80 runs (4 targets x 20 seeds). Whether the paper intends this is a question for the authors.
- **The grasps are drawn 1 to 6 mm away from their real pose** in the cases measured: `hand.rotate(a.T)` (`gripper.py:869, 878`) turns the hand about its own centre, after the translation. Only the picture is affected.
- Generation stops at the first 8 grasps, so usually not all 40 key points are used; the ranking is among those 8.

## Small changes tried for the pull request

Each change was made in a copy of the code inside the container, on 1 CPU core, 10 seeds per object. None is applied in the image.

- **Row-wise product**, `tmp = np.sum(vector_p2cam * normals, axis=1)` in line 591: grasps and scores are identical in 40 of 40 runs (jar and tea bottle of scene 1, jar and carton of scene 2). The median time goes from 0.20 to 0.10 s, 0.71 to 0.25 s, 0.27 to 0.20 s and 0.29 to 0.19 s.
- **Larger attention region**, `[0.15,0.15,0.15]` in place of `[0.1,0.1,0.08]` in `load_pc.py:162`: 0 of 1120 grasps collide instead of 12, but the generation takes 1.2 to 2.3 times as long. With `[0.2,0.2,0.2]` one grasp has 13 points in the gripper.
- **Rotation before translation in the drawing**, `hand.rotate(a.T, center=(0, 0, 0))` moved before `hand.translate(...)` in `get_show_hand1`: the hand is drawn at its real pose (offset 0.0 mm).
- Rank of the 12 colliding grasps among the 8 of their run: one is second, the others are fourth to seventh.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/L-tj__7DGCG.git
cd L-tj__7DGCG
docker build -t 7dgcg .
docker run --rm 7dgcg
# pictures, table and all objects; <results> must be writable by uid 1000
docker run --rm -v <results>:/results -e GCG_RESULTS=/results 7dgcg --objects all --seeds 10
```

## Limitations / notes

- The re-check sees only what the camera saw. A collision with the hidden side of an object, or with a surface without depth (glass, shiny parts), is not detected. It says nothing about whether a grasp would hold.
- The re-check is our own code but uses the same gripper dimensions and pose convention as the repository.
- The boxes were typed by hand from the images, in place of a detector.
- The big blue disc in our offline pictures is the camera's coordinate frame seen from the camera.
- The ROS node, the robot, the detector and the baselines were not run.

## Reviewer note (2026-12-23)

- Result `partial` confirmed, although the demo prints PASS: the criterion is our own and no number of the paper was compared, because the paper is not public (upstream issue #1 asks for it) and its success rates need the robot.
- Checked: the pass criterion was written before the first build; the numbers of run 4; and in the source the cropped region that limits the collision check (`load_pc.py:161-163`), the N x N product read only on its diagonal (`gripper.py:591`), the normals of the score that are not turned to the camera (`gripper.py:581`, `686`) and the rotation after the translation in the drawing (`gripper.py:867-869`, `876-878`).

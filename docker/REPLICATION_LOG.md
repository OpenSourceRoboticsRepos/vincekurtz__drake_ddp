---
venue: IROS
year: 2022
repo: vincekurtz__drake_ddp
url: https://github.com/vincekurtz/drake_ddp
commit: b4b22a5
paper: Contact-Implicit Trajectory Optimization with Hydroelastic Contact and iLQR
languages: Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_example.py, docker/run_demo.sh, docker/summarize.py, docker/Dockerfile.paper2022
base_image: ubuntu:22.04 (paper-era variant ubuntu:20.04 + Drake v0.39.0 tarball)
gpu_required: "no"
data: none (models bundled)
demo: "iLQR over hydroelastic contact in Drake: pendulum/cart-pole iLQR vs direct-transcription SQP baseline, cart-pole-with-wall modulus sweep (Fig. 2), Kinova Gen3 whole-arm ball push (side/forward/lift), Mini Cheetah gait solve; prints checks, paper-claim comparison and RESULT"
run_command: docker build --progress=plain -t osrr/vincekurtz__drake_ddp:demo . && docker run --rm --cpus=3 --name osrr_drake_ddp osrr/vincekurtz__drake_ddp:demo
result: partial
result_detail: "Cart-pole+wall solves in 1.2 s (paper 1-2 s), cost/overlap trend vs modulus as in Fig. 2; Mini Cheetah 5-7 it/resolve (paper 5-6). Kinova (paper 21/30/33 it, 80/225/361 s): Drake 1.29 side 8 it/14 s, ball moved 6.4 of 15 cm; forward 28 it/110 s, 19.2 of 20 cm; lift fails (ball not lifted). Paper-era Drake 0.39: side 37 it/89 s, 10.5 cm; forward 6 it, 10.4 cm; lift 21 it, +3.9 of 20 cm. Lift not reproduced in either version. RESULT: PASS"
fixes: X11/GL runtime libs for pydrake; LCM redirected to memq:// (no Meldis); scripts run in memory up to their infinite playback loop with parameter overrides; Parser.AddModelFromFile patched to AddModels for Drake 1.29 (pendulum.py); paper-era image built from upstream commit 73a0cd8 + Drake v0.39.0 binary release
image_size: 818 MB (paper2022 variant 1.8 GB)
build_minutes: 1 (paper2022 variant ~4)
work_minutes: 40
date: "2026-12-08"
---

## Summary

drake_ddp is a pure-Python iLQR solver (`ilqr.py`) that runs over any discrete-time Drake `System`. Dynamics gradients come from Drake AutoDiff. Contact is handled implicitly by Drake's hydroelastic contact model. The repo also ships the paper's examples: no-contact benchmarks, the cart-pole with a compliant wall, a Kinova Gen3 pushing a large ball, and a Mini Cheetah quadruped.

The Docker image installs `drake==1.29.0` from pip (the version the last upstream commit targets). It runs each example headless with a small runner and compares the results with the paper's text. There is no table; the numbers are in Sec. IV.

A second image, `docker/Dockerfile.paper2022`, builds the paper-era code (commit 73a0cd8, March 2022) on Drake v0.39.0 (February 2022). This checks how much the Drake version matters.

- **Reproduced:**
  - The cart-pole with wall converges in about 1.1 s (paper: 1-2 s).
  - The modulus sweep shows the Fig. 2 trend in both Drake versions: maximum overlap grows as the wall gets softer, with tunnelling (218 mm overlap) at 1e5 Pa. Cost is about 16 at 1e6-2e6 Pa and about 1000 for stiff walls (1e7-1e8 Pa).
  - Mini Cheetah: 5-7 iLQR iterations per receding-horizon resolve (paper: 5-6), about 2 s per iteration (paper: about 3 s).
- **Not reproduced:** the Kinova whole-arm manipulation numbers.
  - The paper reports 21, 30 and 33 iterations and 80, 225 and 361 s for the left, forward and up scenarios.
  - With Drake 1.29, the forward push matches well (28 iterations, 110 s, ball moved 19.2 of 20 cm). The left (side) push stops after 8 iterations with the ball moved only 6.4 of 15 cm. The lift fails: the ball is not lifted.
  - With paper-era Drake 0.39, the side push is close (37 iterations, 89 s, 10.5 of 15 cm). The forward push stalls after 6 iterations (10.4 of 20 cm). The lift reaches only +3.9 of 20 cm.
  - The upward lift, shown on hardware in Fig. 1, is not reproduced with either Drake version.
- The default demo ends `RESULT: PASS` (pipeline checks) and `PAPER CLAIMS MET: 5/6` (6/6 on the paper-era image, where only the side scenario runs by default). Because a main Kinova claim fails, the overall result is **partial**.

## Repository

- `ilqr.py` (solver); example scripts `pendulum.py`, `acrobot.py`, `cart_pole.py`, `cart_pole_with_wall.py`, `kinova_gen3.py`, `mini_cheetah.py`, `panda_fr3.py`; `models/` (URDFs and meshes).
- Every script ends in an infinite `while True` loop that plays the trajectory back to Meldis over LCM. There is no test, no headless mode and no Docker setup.
- The local clone is shallow (one commit). The full history, cloned to the scratch directory, shows the paper code at 73a0cd8 (2022-03-01). Later commits added a Drake 1.17 port, the Panda example, derivative interpolation (Russell et al., off by default) and a Drake 1.29 port. The cost and contact parameters of the paper examples did not change, apart from the Mini Cheetah `dt` (5e-3 → 4e-3) and `num_resolves` (100 → 1).

## Steps

1. Read the README, the scripts and the paper (arXiv 2202.13986; I extracted the text and figures with pdftotext/pdftoppm). The quantitative claims are in Sec. IV:
   - Mini Cheetah: 5-6 iterations per resolve, about 3 s per iteration, 100 resolves, about 25 min in total.
   - Kinova: 21, 30 and 33 iterations and 80, 225 and 361 s for left, forward and up; 4-12 s per iteration.
   - Cart-pole with wall: 1-2 s; Fig. 2 trend of overlap and cost against hydroelastic modulus.
2. `Dockerfile`: ubuntu:22.04 with pip `drake==1.29.0` and `numpy<2`. The first run failed with `ImportError: libX11.so.6`, so I added libx11-6, libsm6, libxt6, libgl1, libegl1 and libgomp1. `LCM_DEFAULT_URL=memq://` keeps the visualizer messages in-process.
3. `docker/run_example.py`:
   - Executes a script's source up to the `# Playback` header, with `name=value` overrides of its top-level parameters.
   - Patches `AddModelFromFile` when Drake no longer has it (pendulum.py fails on Drake 1.29 otherwise).
   - Parses the iLQR iteration table and writes a JSON summary: time, cost, iterations per solve, a common cost (the iLQR objective, also evaluated on the SQP solution), and the pole/wall overlap, ball displacement or cheetah base motion.
   - `docker/run_demo.sh` runs the whole set; `docker/summarize.py` prints the tables, the pipeline checks and the `[claim]` comparisons.
4. Full run on Drake 1.29 with all three Kinova scenarios (`run_1.29.log`). Kinova side and lift moved the ball much less than the target.
5. To rule out Drake-version drift, I built `docker/Dockerfile.paper2022`: upstream 73a0cd8 cloned from GitHub, the Drake v0.39.0 focal tarball and `install_prereqs`. The 2022 iteration table has 6 columns instead of 10, so I generalized the parser.
   - The first paper-era run also ran the original `num_resolves = 100` for the Mini Cheetah. It completed 69 resolves (median 6 iterations per resolve, 1.73 s per iteration, 708 s of iterations), then aborted at resolve 70 with `Failure at multibody/plant/tamsi_solver.cc:217 ... condition 'Delta > 0' failed`. The paper itself notes that TAMSI often failed to converge on long trajectories; the authors did get 100 resolves.
   - The demo now defaults to `num_resolves=1`; set `DEMO_CHEETAH_RESOLVES` to change it.
6. I split the checks:
   - `RESULT` covers only pipeline sanity: every example runs, iLQR reduces the error to the target, and the cart-pole uses the wall.
   - Comparisons with the paper are printed as `[claim] MET/NOT MET`.
   - The Mini Cheetah runs with `dt=5e-3` (0.2 s = 40 steps, as in the paper).
7. Final default runs of both images (side scenario only; the full three-scenario numbers come from step 4 and the paper-era full run).

## Result

All runs used `--cpus=3`. Host load average was about 3-6 during the runs.

Default demo, Drake 1.29 image (`final_demo.log`, load 5.3 → 5.5, 72 s wall):
```
[claim] MET: cart-pole-with-wall (E=2e6) solves in 1.17 s (paper: 1-2 s)
[claim] MET: overlap is larger for the softest wall than for the stiffest (Fig. 2 trend)
[claim] MET: softer wall (1e6) gives lower optimal cost than stiff wall (1e8) (Fig. 2 trend)
[summary] Kinova side: [8] iterations, 14 s, mean iter 1.69 s (paper: 21 it, 80 s); cost 2.610; ball displacement [-0.0121, 0.0636, -0.0042] vs target [0.0, 0.15, 0.0]
[claim] NOT MET: Kinova side: ball moved > 50% of the target displacement along axis 1 (+0.064 / +0.150 m)
[summary] Mini Cheetah: iterations per solve [7, 5] (paper: 5-6), mean iter 1.97 s (paper ~3 s), total 24 s; base x 0.000 -> 0.092 m over 0.220 s, final vx 0.78 m/s
[demo] PAPER CLAIMS MET: 5/6
[demo] RESULT: PASS
```

Cart-pole with wall sweep (Drake 1.29; Drake 0.39 gives the same numbers within 4%):
```
    E [Pa]   solve s  iters        cost  max overlap mm   |xN-xnom|
     1e+04      2.81     45    211.7183           31.91      0.9894
     1e+05      4.11     39     84.6800          217.61      0.5853   <- tunnelling through the wall
     1e+06      1.19     19     16.1369           14.63      0.5795
     2e+06      1.18     20     16.9194           12.28      0.5385   (script default)
     1e+07      0.98     15    934.7896            7.27      2.6379
     1e+08      1.12     16   1009.1332            4.93      2.0702
```
The non-monotonic point at 1e4 Pa (higher cost than at 1e5-1e6) is consistent with the paper's statement that very soft walls give much worse solutions.

Kinova, all three scenarios (paper: 21/30/33 iterations, 80/225/361 s):

| scenario | Drake 1.29 (HEAD) | Drake 0.39 (73a0cd8, paper era) |
|---|---|---|
| side / left (+15 cm y) | 8 it, 13 s, cost 2.61, ball +6.4 cm | 37 it, 89-94 s, cost 1.51, ball +10.5 cm |
| forward (+20 cm x) | 28 it, 110 s, cost 1.58, ball +19.2 cm | 6 it, 88 s, cost 5.11, ball +10.4 cm |
| lift (+20 cm z) | 9 it, 46 s, cost 7.35, ball -0.4 cm | 21 it, 163 s, cost 5.57, ball +3.9 cm |

Mean iteration times were 1.7-5.1 s (Drake 1.29) and 2.4-14.6 s (Drake 0.39); the paper reports 4-12 s.

Baseline (direct transcription in Drake via SNOPT, from the repo's `method="sqp"`), Drake 1.29, common iLQR objective:
```
case                     solve s   iters   common cost   |xN-xnom|
pendulum_ilqr               0.27     [6]        0.2400      0.0006
pendulum_sqp                2.70       -        0.2257      0.0003
cart_pole_ilqr             12.60   [124]      136.3273      0.1432
cart_pole_sqp               2.41       -       54.1856      0.0460
```
On the pendulum, iLQR is 10x faster with a 6% higher cost. On the cart-pole (HEAD parameters) it converges to a worse local minimum. With the 2022 cart-pole parameters (a small perturbation from upright), iLQR took 0.11 s with cost 0.55, against SQP's 0.92 s with cost 176. The paper does not report this comparison numerically.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/vincekurtz__drake_ddp.git
cd vincekurtz__drake_ddp
docker build --progress=plain -t osrr/vincekurtz__drake_ddp:demo .
docker run --rm --cpus=3 --name osrr_drake_ddp osrr/vincekurtz__drake_ddp:demo                      # ~1.5 min
docker run --rm --cpus=3 -e DEMO_KINOVA="side forward lift" osrr/vincekurtz__drake_ddp:demo         # ~5 min
# paper-era code + Drake v0.39.0
docker build --progress=plain -f docker/Dockerfile.paper2022 -t osrr/vincekurtz__drake_ddp:paper2022 .
docker run --rm --cpus=3 -e DEMO_KINOVA="side forward lift" osrr/vincekurtz__drake_ddp:paper2022   # ~8 min
# one example with overrides, results as JSON in a mounted dir
docker run --rm --cpus=3 -v <out>:/out osrr/vincekurtz__drake_ddp:demo \
  python3 docker/run_example.py cart_pole_with_wall.py hydroelastic_modulus=1e5 --json /out/r.json
```

## Limitations / notes

- CPU only; no GPU is used or needed. Timings are on a shared host (load average 3-6) with 3 cores per container, so they are only indicative. The paper's hardware is not stated.
- The Kinova outcome depends on the Drake version. The contact solver and hydroelastic internals changed between 0.39 and 1.29, and iLQR converges to quite different local minima: the forward push is good on 1.29, the side push is good on 0.39, and the lift is poor on both. The success threshold (ball moved more than 50% of the target displacement) is my own; the paper reports only iteration counts, times and snapshots.
- The Mini Cheetah was run with 1 resolve (0.22 s of motion), not 100. The paper-era run of the full 100-resolve setting aborted at resolve 70 with a TAMSI assertion (a solver failure the paper itself mentions).
- The hardware experiments (Kinova Gen3 executing the trajectories open-loop) are out of scope.
- Visualization: run `python -m pydrake.visualization.meldis` on the host and the original scripts with `--network host -e LCM_DEFAULT_URL=`.
- Logs: `/data/ecervera/replication_scratch/vincekurtz__drake_ddp/` (`build*.log`, `run_1.29.log`, `run_2022.log`, `final_demo.log`, `final_paper2022.log`, per-example JSON in `run_1.29/` and `run_2022/`).

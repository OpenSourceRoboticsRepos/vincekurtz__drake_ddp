# CLAUDE.md

## What this is
`drake_ddp` (Vince Kurtz, Hai Lin) — code for *Contact-Implicit Trajectory Optimization with Hydroelastic
Contact and iLQR* (IROS 2022, arXiv:2202.13986). A pure-Python iLQR solver (`ilqr.py`) that runs over any
discrete-time Drake `System`; dynamics partials fx, fu come from Drake AutoDiffXd (optionally only at key-points
with linear interpolation, `utils_derivs_interpolation.py`, from Russell et al. ICRA 2023). Contact is handled
implicitly by Drake's hydroelastic contact model inside the time-stepping MultibodyPlant.

## Layout
- `ilqr.py` — `IterativeLinearQuadraticRegulator(system, N, input_port_index, delta, beta, gamma, derivs_keypoint_method)`;
  `SetInitialState/SetTargetState/SetRunningCost/SetTerminalCost/SetInitialGuess`, `Solve()` -> (x, u, time, cost),
  prints one table row per iteration; `SaveSolution(file)`.
- Examples (each is a script with parameters at the top, then solve, then an infinite Meldis playback loop):
  `pendulum.py`, `acrobot.py` (50 MPC resolves), `cart_pole.py` — no contact, each has `method = "ilqr" | "sqp"`
  (direct transcription baseline via Drake `Solve`, SNOPT in the pip wheel);
  `cart_pole_with_wall.py` (paper Fig. 2/7), `kinova_gen3.py` (`scenario = "side"|"forward"|"lift"`, paper IV-B),
  `mini_cheetah.py` (paper IV-A; `num_resolves`), `panda_fr3.py` (later addition).
- `models/` — URDFs/meshes (Kinova Gen3, Robotiq 2F-85, Mini Cheetah, Panda FR3, sphere).

## Build / run (native)
`pip install drake==1.29.0 numpy` (last commit targets Drake v1.29.0), then `python cart_pole_with_wall.py`
with `python -m pydrake.visualization.meldis` running to see the trajectory. Scripts never terminate (playback loop).
`pendulum.py` still uses `Parser.AddModelFromFile`, removed in recent Drake.

## Docker (replication)
- `Dockerfile` — Ubuntu 22.04, pip `drake==1.29.0`, `numpy<2`, X11/GL runtime libs needed by pydrake;
  `LCM_DEFAULT_URL=memq://` so visualizer messages stay in-process. CPU only.
- `docker/run_example.py SCRIPT [name=value ...] [--json f]` — runs an upstream script in memory with
  parameter overrides, cut before its Playback section, patches `AddModelFromFile`, prints a JSON SUMMARY
  (solve time, cost, iterations per solve, final-state error, common cost; pole/wall overlap; ball displacement;
  cheetah base motion).
- `docker/run_demo.sh` (default CMD) — pendulum & cart-pole iLQR vs SQP, cart-pole-with-wall modulus sweep,
  Kinova scenarios (`DEMO_KINOVA`, default `side`), Mini Cheetah; `docker/summarize.py` prints tables and
  checks; `[claim] MET/NOT MET` lines + `PAPER CLAIMS MET: k/n` compare with the paper; final line
  `[demo] RESULT: PASS|FAIL` (pipeline checks only). Env: `DEMO_KINOVA="side forward lift"`,
  `DEMO_MODULI`, `DEMO_CHEETAH_RESOLVES` (paper: 100), `DEMO_SKIP_CHEETAH=1`.
- `docker/Dockerfile.paper2022` — paper-era variant: upstream commit 73a0cd8 (cloned from GitHub) on the
  Drake v0.39.0 focal binary tarball (Feb 2022); same helper scripts. Results differ from Drake 1.29 for the
  Kinova scenarios (the contact solver changed), see the replication log.

```
docker build --progress=plain -t osrr/vincekurtz__drake_ddp:demo .
docker run --rm --cpus=3 --name osrr_drake_ddp osrr/vincekurtz__drake_ddp:demo
```

#!/usr/bin/env python3
"""Run one upstream drake_ddp example headlessly.

Usage: run_example.py SCRIPT.py [name=value ...] [--json OUT.json]

* Each name=value replaces the top-level assignment `name = ...` in the script
  (value is inserted verbatim as Python source).
* The script is executed only up to its "# Playback" section (the upstream scripts end in an
  infinite `while True` visualizer playback loop).
* Drake API calls removed since the script was written are patched in memory
  (Parser.AddModelFromFile -> AddModels(...)[0]). Upstream files are not modified.
* Afterwards a JSON summary (solve time, cost, iterations, final-state error, and for the
  cart-pole-with-wall the maximum pole/wall overlap) is printed and optionally written.
"""
import io, json, os, re, sys, contextlib
import numpy as np

repo = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(repo)
sys.path.insert(0, repo)

args = sys.argv[1:]
out_json = None
if "--json" in args:
    i = args.index("--json"); out_json = args[i + 1]; del args[i:i + 2]
script, overrides = args[0], args[1:]
src = open(script).read()

for ov in overrides:
    name, val = ov.split("=", 1)
    pat = re.compile(r"^(%s\s*=\s*)([^#\n]*)" % re.escape(name), re.M)
    src, n = pat.subn(lambda m: m.group(1) + val + "  ", src, count=1)
    if n != 1:
        sys.exit(f"[run_example] cannot override {name!r} in {script}")

# cut before the playback section
m = re.search(r"^#+\s*\n#\s*Playback", src, re.M)
if m:
    src = src[:m.start()]
from pydrake.all import Parser
if not hasattr(Parser, "AddModelFromFile"):
    src = src.replace("Parser(plant=plant).AddModelFromFile(urdf)",
                      "Parser(plant=plant).AddModels(urdf)[0]")

# count iLQR iterations by capturing the per-iteration table rows
class Tee(io.TextIOBase):
    def __init__(self, s): self.s, self.buf = s, []
    def write(self, x): self.s.write(x); self.buf.append(x); return len(x)
    def flush(self): self.s.flush()
tee = Tee(sys.stdout)
ns = {"__name__": "__main__", "__file__": os.path.abspath(script)}
with contextlib.redirect_stdout(tee):
    exec(compile(src, script, "exec"), ns)
text = "".join(tee.buf)
# iteration rows: "iter cost eps ls ... iter_time total_time" (6 columns in 2022 code, 10 later)
ROW = r"^\s{3,}\d+\s+-?[\d.]+(e[+-]?\d+)?\s+[\d.]+\s+\d+\s"
iters = [int(l.split()[0]) for l in text.splitlines()
         if re.match(ROW, l)]
# per-solve iteration counts (a new solve restarts at iteration 1)
solves, cur = [], 0
for it in iters:
    if it == 1 and cur: solves.append(cur)
    cur = it
if cur: solves.append(cur)
iter_times = [float(l.split()[-2]) for l in text.splitlines()
              if re.match(ROW, l)]

res = {"script": script, "overrides": overrides,
       "method": ns.get("method", "ilqr"),
       "solve_time_s": float(ns["solve_time"]) if "solve_time" in ns else None,
       "optimal_cost": float(ns["optimal_cost"]) if ns.get("optimal_cost") is not None else None,
       "ilqr_iterations_per_solve": solves,
       "mean_iter_time_s": float(np.mean(iter_times)) if iter_times else None}
states = np.asarray(ns["states"])
x_nom = np.asarray(ns["x_nom"]) if "x_nom" in ns else None
if x_nom is not None and states.ndim == 2 and states.shape[0] == x_nom.shape[0]:
    xf = states[:, -1]
    res["final_state"] = [round(float(v), 4) for v in xf]
    res["final_state_err_norm"] = float(np.linalg.norm(xf - x_nom))
    if "x0" in ns:
        res["initial_state_err_norm"] = float(np.linalg.norm(np.asarray(ns["x0"]) - x_nom))

# common cost  sum_t dt*(e'Qe + u'Ru) + e_N'Qf e_N  (the iLQR objective; the upstream SQP branch
# uses Q, R without the dt factor, so its reported optimal_cost is not directly comparable)
if all(k in ns for k in ("Q", "R", "Qf", "dt", "inputs")) and x_nom is not None:
    U = np.atleast_2d(np.asarray(ns["inputs"])); N = states.shape[1]; dt = ns["dt"]
    Q, R, Qf = ns["Q"], ns["R"], ns["Qf"]
    L = 0.0
    for t in range(N - 1):
        e = states[:, t] - x_nom; u = U[:, t]
        L += dt * (e @ Q @ e + u @ R @ u)
    e = states[:, -1] - x_nom
    res["common_cost"] = float(L + e @ Qf @ e)

base = os.path.basename(script)
if base == "cart_pole_with_wall.py":
    # pole-end sphere (r=0.05) is centred on the Pole body frame; wall face at x=-0.45
    plant, ctx = ns["plant"], ns["plant_context"]
    pole = plant.GetBodyByName("Pole")
    xs = []
    for k in range(states.shape[1]):
        plant.SetPositionsAndVelocities(ctx, states[:, k])
        xs.append(plant.EvalBodyPoseInWorld(ctx, pole).translation()[0])
    xs = np.array(xs)
    res["min_ball_center_x"] = float(xs.min())
    res["max_overlap_m"] = float(max(0.0, -0.45 - (xs.min() - 0.05)))
if base == "kinova_gen3.py":
    nq_arm = 7
    p_ball = states[nq_arm + 4:nq_arm + 7, :]
    res["ball_pos_start"] = [round(float(v), 4) for v in p_ball[:, 0]]
    res["ball_pos_end"] = [round(float(v), 4) for v in p_ball[:, -1]]
    res["ball_pos_target"] = [round(float(v), 4) for v in x_nom[nq_arm + 4:nq_arm + 7]]
    res["ball_displacement"] = [round(float(v), 4) for v in p_ball[:, -1] - p_ball[:, 0]]
if base == "mini_cheetah.py":
    nq = ns["plant"].num_positions()
    res["base_x_start"] = float(states[4, 0]); res["base_x_end"] = float(states[4, -1])
    res["base_z_min"] = float(states[6].min())
    res["base_vx_end"] = float(states[nq + 3, -1])
    res["horizon_s"] = float(states.shape[1] * ns["dt"])

print("[run_example] SUMMARY " + json.dumps(res))
if out_json:
    with open(out_json, "w") as f: json.dump(res, f, indent=1)

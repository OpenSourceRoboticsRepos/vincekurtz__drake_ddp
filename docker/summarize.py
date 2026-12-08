#!/usr/bin/env python3
"""Summarize docker/run_demo.sh outputs and apply pass checks."""
import glob, json, os, sys
d = sys.argv[1]
R = {os.path.basename(f)[:-5]: json.load(open(f)) for f in sorted(glob.glob(os.path.join(d, "*.json")))}
ok = True
claims = []
def chk(cond, msg, claim=False):
    """claim=False: pipeline sanity check (affects RESULT); claim=True: paper-claim comparison (reported only)."""
    global ok
    tag = "claim" if claim else "check"
    print(f"[{tag}] {'MET' if (cond and claim) else 'NOT MET' if claim else 'PASS' if cond else 'FAIL'}: {msg}")
    if claim: claims.append(bool(cond))
    else: ok &= bool(cond)

print("\n[summary] no-contact benchmarks (common cost = iLQR objective)")
print(f"{'case':22s}{'solve s':>10s}{'iters':>8s}{'common cost':>14s}{'|xN-xnom|':>12s}")
for k in ("pendulum_ilqr", "pendulum_sqp", "cart_pole_ilqr", "cart_pole_sqp"):
    if k in R:
        r = R[k]; print(f"{k:22s}{r['solve_time_s']:10.2f}{str(r['ilqr_iterations_per_solve'] or '-'):>8s}"
                       f"{r.get('common_cost', float('nan')):14.4f}{r['final_state_err_norm']:12.4f}")
for s in ("pendulum", "cart_pole"):
    if f"{s}_ilqr" in R:
        chk(R[f"{s}_ilqr"]["final_state_err_norm"] < R[f"{s}_ilqr"]["initial_state_err_norm"],
            f"{s} iLQR reduces the error to the target state")

cp = sorted([(float(k.split("_E")[1]), r) for k, r in R.items() if k.startswith("cpwall_E")])
if cp:
    print("\n[summary] cart-pole with wall, hydroelastic modulus sweep (paper Fig. 2)")
    print(f"{'E [Pa]':>10s}{'solve s':>10s}{'iters':>7s}{'cost':>12s}{'max overlap mm':>16s}{'|xN-xnom|':>12s}")
    for E, r in cp:
        print(f"{E:10.0e}{r['solve_time_s']:10.2f}{r['ilqr_iterations_per_solve'][0]:7d}{r['optimal_cost']:12.4f}"
              f"{1000*r['max_overlap_m']:16.2f}{r['final_state_err_norm']:12.4f}")
    if 2e6 in dict(cp):
        r = dict(cp)[2e6]
        chk(r["solve_time_s"] < 10, f"cart-pole-with-wall (E=2e6) solves in {r['solve_time_s']:.2f} s (paper: 1-2 s)", claim=True)
        chk(r["max_overlap_m"] > 0, "cart-pole-with-wall (E=2e6) uses contact with the wall")
    ov = [r["max_overlap_m"] for _, r in cp]
    chk(ov[0] > ov[-1], "overlap is larger for the softest wall than for the stiffest (Fig. 2 trend)", claim=True)
    cost = dict((E, r["optimal_cost"]) for E, r in cp)
    if 1e6 in cost and 1e8 in cost:
        chk(cost[1e6] < cost[1e8], "softer wall (1e6) gives lower optimal cost than stiff wall (1e8) (Fig. 2 trend)", claim=True)

for sc, paper in (("side", (21, 80)), ("forward", (30, 225)), ("lift", (33, 361))):
    k = f"kinova_{sc}"
    if k in R:
        r = R[k]; disp = r["ball_displacement"]; tgt = [t - s for t, s in zip(r["ball_pos_target"], r["ball_pos_start"])]
        print(f"\n[summary] Kinova {sc}: {r['ilqr_iterations_per_solve']} iterations, {r['solve_time_s']:.0f} s, "
              f"mean iter {r['mean_iter_time_s']:.2f} s (paper: {paper[0]} it, {paper[1]} s); cost {r['optimal_cost']:.3f}; "
              f"ball displacement {disp} vs target {tgt}")
        ax = 2 if sc == "lift" else max(range(3), key=lambda i: abs(tgt[i]))  # lift: x,y unpenalized
        chk(disp[ax] / tgt[ax] > 0.5, f"Kinova {sc}: ball moved > 50% of the target displacement along axis {ax} ({disp[ax]:+.3f} / {tgt[ax]:+.3f} m)", claim=True)
        chk(r["ilqr_iterations_per_solve"][0] < 40, f"Kinova {sc}: < 40 iterations (paper: {paper[0]})", claim=True)
if "mini_cheetah" in R:
    r = R["mini_cheetah"]
    print(f"\n[summary] Mini Cheetah: iterations per solve {r['ilqr_iterations_per_solve']} (paper: 5-6), "
          f"mean iter {r['mean_iter_time_s']:.2f} s (paper ~3 s), total {r['solve_time_s']:.0f} s; base x {r['base_x_start']:.3f} -> "
          f"{r['base_x_end']:.3f} m over {r['horizon_s']:.3f} s, final vx {r['base_vx_end']:.2f} m/s, min base z {r['base_z_min']:.3f}")
    chk(r["base_x_end"] - r["base_x_start"] > 0.0, "Mini Cheetah base moves forward")
    chk(max(r["ilqr_iterations_per_solve"]) <= 8, "Mini Cheetah: <= 8 iLQR iterations per resolve (paper: 5-6)", claim=True)
if claims:
    print(f"[demo] PAPER CLAIMS MET: {sum(claims)}/{len(claims)}")
sys.exit(0 if ok else 1)

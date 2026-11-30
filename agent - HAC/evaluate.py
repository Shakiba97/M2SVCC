"""Evaluate a trained HAC agent with deterministic policies.

Writes one results file per (pedestrian level, cyclist level, seed) in the repo's format, so
they can sit next to the MPC and actuated results and be parsed by the same figure scripts.
A seed sets both the SUMO seed and the route generator's random_seed, as the repo's main.py
--seed does. The default seeds, 30000-30009, are a block of their own (hrl/runner.py
EVAL_SEEDS): no training, Stage 0 or MPC-recording episode uses them, and they are the same
for every run. Run the MPC and actuated baselines with the same seeds (main.py --seed N).
--demand sampled instead plays a fixed suite of varied demands (hrl/env/demand.py, one per
stratified level cell for --n-demands 27, seeds 30000 + i), to test generalisation.

    python evaluate.py --run-name phase1
    python evaluate.py --run-name phase1 --demand sampled
    python evaluate.py --run-name phase1 --set upper_lookahead=True    # -> runs/phase1/eval_lookahead/
"""
import csv
import os

from common_cli import parser, setup
from hrl.runner import BIKE_LABEL, EVAL_SEEDS, PED_LABEL, build_agents, eval_demand, load_checkpoint, run_episode


def main():
    p = parser(__doc__)
    p.add_argument("--checkpoint", help="default: runs/<run>/checkpoints/latest.pt")
    p.add_argument("--seeds", type=int, nargs="+", default=list(EVAL_SEEDS))
    p.add_argument("--ped", type=float, nargs="+", default=[0.01, 0.04, 0.07])
    p.add_argument("--bike", type=float, nargs="+", default=None,
                   help="cyclist rates (default: the one in configs/set_parameters.py)")
    p.add_argument("--demand", choices=["repo", "sampled"], default="repo",
                   help="repo: the repo's generator at --ped x --bike x --seeds; sampled: the varied suite")
    p.add_argument("--n-demands", type=int, default=27, help="size of the sampled suite")
    p.add_argument("--out", help="results folder under runs/<run>/ (default: eval, or eval_lookahead with "
                                 "--set upper_lookahead=True, so the two evaluations do not overwrite each other)")
    args = p.parse_args()
    cfg, run_dir = setup(args)
    seen = [s for s in args.seeds if s < EVAL_SEEDS[0]]
    if seen:
        print(f"WARNING seeds {seen} are below {EVAL_SEEDS[0]}, in the blocks used for training (base_seed + "
              f"episode), Stage 0 (10000 + ...) or MPC recording (20000 + ...); the agent may have seen this traffic")
    plan, lower, upper, wm = build_agents(cfg)
    ck = args.checkpoint or os.path.join(run_dir, "checkpoints", "latest.pt")
    load_checkpoint(ck, lower, upper, wm, scenario=plan.scenario.name)
    out_dir = os.path.join(run_dir, args.out or ("eval_lookahead" if cfg.upper_lookahead else "eval"))
    rows = []
    # Each evaluation's SUMO files (runs/<run>/sim/<label>: routes, tripinfo, queues, SSM) get
    # their own name, so the files behind every results file are kept (e.g. to recount the
    # conflicts from the SSM file) and evaluations of one run can go in parallel.
    tag = os.path.basename(out_dir)
    if args.demand == "sampled":
        for i in range(args.n_demands):
            seed, d = eval_demand(cfg, i)
            s = run_episode(cfg, run_dir, f"{tag}_sampled_{seed}", seed, d.info["ped_gamma"], lower=lower, upper=upper,
                            world_model=wm, training=False, results_dir=os.path.join(out_dir, "sampled"),
                            bike_gamma=d.info["bike_gamma"], demand=d)
            rows.append(s)
            print(f"demand {d.info['cell']} ({d.info['veh_pattern']} veh {d.info['veh_peak']:.0f}) seed {seed}: "
                  f"veh TL {s['veh_time_loss']:.1f}s  ped TL {s['ped_time_loss']:.1f}s  bike TL "
                  f"{s['bike_time_loss']:.1f}s  red viol {s['red_light_violations']}  collisions {s['collisions']}")
        out_dir = os.path.join(out_dir, "sampled")
    for bike in ([] if args.demand == "sampled" else (args.bike or [None])):
        for ped in args.ped:
            for seed in args.seeds:
                label = f"{tag}_{PED_LABEL.get(ped, ped)}_{BIKE_LABEL.get(bike, bike) if bike else 'defaultBike'}_{seed}"
                s = run_episode(cfg, run_dir, label, seed, ped, lower=lower, upper=upper, world_model=wm,
                                training=False, results_dir=out_dir, bike_gamma=bike)
                rows.append(s)
                print(f"{PED_LABEL.get(ped, ped)} {BIKE_LABEL.get(s['bike_gamma'], s['bike_gamma'])} seed {seed}: "
                      f"veh TL {s['veh_time_loss']:.1f}s  ped TL {s['ped_time_loss']:.1f}s  bike TL "
                      f"{s['bike_time_loss']:.1f}s  fuel {s['fuel_cav_mg']:.1f}  conflicts {s['rt_conflicts']}  "
                      f"bike-veh conflicts {s['bike_veh_conflicts']}  red viol {s['red_light_violations']}  "
                      f"collisions {s['collisions']}")
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=sorted({k for r in rows for k in r}))
        w.writeheader()
        w.writerows(rows)
    print(f"results in {out_dir}")


if __name__ == "__main__":
    main()

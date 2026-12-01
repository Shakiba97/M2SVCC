"""MPC warm start, step 1 of 3: record the MPC's phase decisions as upper-level transitions.

At every upper decision the repo's MPC-MINLP (slower-scale problem of agent/mpc_agent.py)
picks the phase instead of the upper SAC. HAC's own code builds S_upper, runs the option
(clearance + 5 s window), sums r_upper and writes the transition, so each row is exactly
what the upper SAC stores in B_upper during training. Nothing is trained.

The CAVs (--cav-driving): "sumo" (default) leaves them to SUMO's car following, the same as
the human-driven cars (one vType), so the recorded traffic and delays are those of ordinary
driving; "random" lets the lower level act uniformly at random through the CBF filter, as at
the start of training (the files recorded before this option). The MPC's own pedestrian
extension is off unless --mpc-ped-extension (hrl/upper/mpc_teacher.py: HAC's G_p mask alone).

    python record_mpc_upper.py --run-name phase1 --episodes 54         # needs GAMS
    python pretrain_upper_from_mpc.py --run-name phase1
    python train.py --run-name phase1 --init-upper runs/phase1/upper_mpc_init.pt

Needs the GAMS Python API next to torch/traci/sumolib (pip install gamsapi matching /opt/gams).
Writes runs/<run>/mpc_upper_demos.pt (rows + per-episode summary) and repo-format results
files under runs/<run>/mpc_upper_results/. Seeds are 20000 + base_seed + episode, a block of
their own (hrl/runner.py SEED_BASE), apart from training, Stage 0 and evaluation.
"""
import os
import time

import torch

from common_cli import parser, setup
from hrl.runner import build_agents, episode_demand, episode_seed, run_episode
from hrl.upper.mpc_teacher import MpcPhaseTeacher


def main():
    p = parser(__doc__)
    # With demand_source "sampled", every 27 episodes cover each (car, pedestrian, cyclist) level
    # combination once (hrl/runner.py _cell); 54 gives each two different demands.
    p.add_argument("--episodes", type=int, default=54,
                   help="MPC episodes to record (each draws its own demand; 27 cover every level combination once)")
    p.add_argument("--epsilon", type=float, default=0.1,
                   help="probability of applying a random legal phase instead of the MPC's (critic coverage)")
    p.add_argument("--out", help="default: runs/<run>/mpc_upper_demos.pt")
    p.add_argument("--append", action="store_true", help="add episodes to an existing demos file")
    p.add_argument("--world-model", help="world_model.pt for the CAV targets with --cav-driving random "
                                          "(default: runs/<run>/world_model.pt)")
    p.add_argument("--cav-driving", choices=("sumo", "random"), default="sumo",
                   help="sumo: SUMO drives the CAVs like the human-driven cars; random: the lower level acts at "
                        "random through the CBF filter")
    p.add_argument("--mpc-ped-extension", action="store_true",
                   help="keep the MPC's own pedestrian extension on top of HAC's G_p mask")
    args = p.parse_args()
    cfg, run_dir = setup(args)
    out = args.out or os.path.join(run_dir, "mpc_upper_demos.pt")

    # Record only: the lower level (with --cav-driving random) stays random and neither SAC is updated.
    cfg.lower_warmup_transitions = 10 ** 12
    cfg.upper_warmup_transitions = 10 ** 12
    plan, lower, upper, wm = build_agents(cfg)
    scenario = plan.scenario.name
    data = {"rows": [], "episodes": [], "config": cfg.to_dict(), "epsilon": args.epsilon, "scenario": scenario,
            "cav_driving": args.cav_driving, "mpc_ped_extension": args.mpc_ped_extension}
    if os.path.exists(out):
        if not args.append:
            raise SystemExit(f"{out} exists; pass --append to add episodes or --out for a new file")
        data = torch.load(out, weights_only=False)
        if data.get("scenario") != scenario:
            raise SystemExit(f"{out} was recorded with signal set-up {data.get('scenario')}, not {scenario}")
        # Files from before these options: random CAVs, the MPC's extension on.
        recorded = (data.get("cav_driving", "random"), data.get("mpc_ped_extension", True))
        if recorded != (args.cav_driving, args.mpc_ped_extension):
            raise SystemExit(f"{out} was recorded with --cav-driving {recorded[0]} and the MPC's pedestrian extension "
                             f"{'on' if recorded[1] else 'off'}; record into a new file (--out) or use the same options")
    first = len(data["episodes"])
    drive_cavs = args.cav_driving == "random"
    wm_path = args.world_model or os.path.join(run_dir, "world_model.pt")
    if drive_cavs:               # the world model only gives the controlled CAVs their targets
        if os.path.exists(wm_path):
            wm.load_state_dict(torch.load(wm_path))
            print(f"loaded world model {wm_path}")
        else:
            print("no Stage 0 world model; CAV targets use the IDM backbone (does not affect the recorded phases)")
    print(f"CAVs driven by {'SUMO (like the human-driven cars)' if not drive_cavs else 'the random lower level'}; "
          f"MPC pedestrian extension {'on' if args.mpc_ped_extension else 'off'}")

    results_dir = os.path.join(run_dir, "mpc_upper_results")
    for ep in range(first, first + args.episodes):
        seed = episode_seed(cfg, "mpc_record", ep)
        ped, bike, demand = episode_demand(cfg, "mpc_record", ep)
        t0 = time.time()
        stats = run_episode(cfg, run_dir, f"mpc_upper_{ep}", seed, ped, lower=lower, upper=upper, world_model=wm,
                            training=True, episode=0, results_dir=results_dir, record_upper=True, bike_gamma=bike,
                            demand=demand, drive_cavs=drive_cavs,
                            teacher_factory=lambda paras, env, s=seed: MpcPhaseTeacher(
                                paras, env, cfg, epsilon=args.epsilon, seed=s,
                                mpc_ped_extension=args.mpc_ped_extension))
        rows = stats.pop("upper_rows")
        for r in rows:
            r["episode"] = ep
        data["rows"].extend(rows)
        summary = {k: v for k, v in stats.items() if not isinstance(v, (list, dict))}
        summary.update(episode=ep, n_rows=len(rows), wall_s=round(time.time() - t0, 1))
        data["episodes"].append(summary)
        torch.save(data, out)
        print(f"[mpc upper] ep {ep} seed {seed} ped {ped}: {len(rows)} transitions "
              f"(mpc {stats['teacher_mpc']}, noise {stats['teacher_noise']}, fallback {stats['teacher_fallback']}, "
              f"failed solves {stats['teacher_failed']}, MPC extensions {stats['teacher_ped_ext']}"
              f"{' dropped' if not args.mpc_ped_extension else ''}, {stats['teacher_solve_s']} s/solve)  veh TL "
              f"{stats['veh_time_loss']:.1f}s  ped TL {stats['ped_time_loss']:.1f}s  ({summary['wall_s']}s)")
    print(f"{len(data['rows'])} transitions from {len(data['episodes'])} episodes in {out}")


if __name__ == "__main__":
    main()

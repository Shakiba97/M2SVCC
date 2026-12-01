"""Phase I training loop (Sec. 6): Phase A (SUMO experience) with Phase B updates interleaved.

    python stage0_world_model.py --run-name phase1      # once: world model
    python train.py --run-name phase1                   # then: both SACs

MPC warm start of the upper level (record_mpc_upper.py, pretrain_upper_from_mpc.py):

    python train.py --run-name phase1 --init-upper runs/phase1/upper_mpc_init.pt

Writes runs/<run>/train_log.csv, checkpoints/ep_XXXX.pt, latest.pt and per-episode
results files in the repo's format under runs/<run>/results/.
"""
import csv
import os
import time

import torch

from common_cli import parser, setup
from hrl.runner import build_agents, episode_demand, episode_seed, load_checkpoint, run_episode, save_checkpoint
from hrl.world_model.data import ModelBuffer
from hrl.world_model.training import train_residuals

LOG_FIELDS = ["episode", "seed", "ped_gamma", "bike_gamma", "sim_steps", "wall_s", "veh_waiting_time", "veh_time_loss",
              "ped_time_loss", "bike_time_loss", "bike_waiting_time", "queue_m", "bike_queue_m", "rt_conflicts",
              "bike_veh_conflicts", "veh_veh_conflicts", "fuel_cav_mg", "r_lower_sum", "r_upper_sum",
              "upper_decisions", "phase_changes", "masked_decisions", "lower_steps", "cbf_intervention_rate",
              "cbf_infeasible", "red_infeasible", "cbf_raise_rate", "cbf_speed_clips", "cbf_interventions_red",
              "cbf_interventions_green", "cbf_interventions_stop", "cbf_infeasible_red", "cbf_infeasible_green",
              "cbf_infeasible_stop", "red_light_violations", "sumo_overrides", "min_gap", "gap_below_d0_new_leader",
              "gap_below_d0_same_leader", "sumo_overrides_stopline", "sumo_overrides_junction", "sumo_overrides_other",
              "collisions", "teleports", "mean_goal_shortfall", "lower_q_loss", "lower_alpha", "upper_q_loss",
              "upper_alpha", "wm_loss", "lower_buffer", "upper_buffer", "leader_junction_foes", "leader_bad_gaps",
              "nonfinite_transitions", "veh_trips_completed", "bike_trips_completed", "demand_cell", "demand_veh_peak",
              "demand_ped_gamma", "demand_bike_gamma", "demand_veh_pattern", "demand_ped_pattern", "demand_bike_pattern",
              "demand_veh_busiest", "demand_veh_total", "demand_veh_capped", "red_credit_sum", "red_uncredited_sum",
              "shaping_sum"]  ## columns of train_log.csv  (one row per episode)


def main():
    p = parser(__doc__)
    p.add_argument("--resume", action="store_true", help="continue from runs/<run>/checkpoints/latest.pt")
    p.add_argument("--world-model", help="world_model.pt from Stage 0 (default: runs/<run>/world_model.pt)")
    p.add_argument("--init-upper", help="MPC warm start of the upper level: upper_mpc_init.pt from "
                                        "pretrain_upper_from_mpc.py (lower level unchanged)")
    args = p.parse_args()
    cfg, run_dir = setup(args)
    if args.init_upper:
        cfg.upper_init = os.path.abspath(args.init_upper)  ## to know that a warm start is active. When it is: - there are no random-phase episodes - the actor is frozen for the first 3 episodes
    ck_dir = os.path.join(run_dir, "checkpoints")
    os.makedirs(ck_dir, exist_ok=True)
    
    ## signal plan, lower sac, upper sac, lane world model
    plan, lower, upper, wm = build_agents(cfg)
    scenario = plan.scenario.name
    print(f"signal set-up {scenario} (configs/set_parameters.py): {plan.n_phases} phases, "
          f"{len(plan.lane_ids)} car lanes, {len(plan.bike_lane_ids)} bike lanes")

    start = 0 # starting episode
    latest = os.path.join(ck_dir, "latest.pt")  #If you type `--resume`and and latest.pt exists latest would be the starting point
    if args.resume and os.path.exists(latest):
        ### resuming (not a new run)
        ck = load_checkpoint(latest, lower, upper, wm, scenario=scenario)
        start = ck["episode"] + 1
        if not cfg.upper_init and ck["config"].get("upper_init"):
            # Keep the warm-start behaviour (no random-phase episodes, actor freeze) on resume.
            cfg.upper_init = ck["config"]["upper_init"]
        print(f"resumed from {latest} at episode {start} (replay buffers start empty)")
    else:
        ### new run, load the Stage 0 world model
        wm_path = args.world_model or os.path.join(run_dir, "world_model.pt")
        if os.path.exists(wm_path):
            wm.load_state_dict(torch.load(wm_path))
            print(f"loaded Stage 0 world model {wm_path}")
        else:
            print("WARNING: no Stage 0 world model found; HDV residuals start at zero (pure IDM backbone)")
        if cfg.upper_init:
        ### new run, MPC warm-start of the upper level
            init = torch.load(cfg.upper_init, weights_only=False)
            if init.get("scenario") != scenario:
                raise SystemExit(f"{cfg.upper_init} was recorded with signal set-up {init.get('scenario')}, "
                                 f"not {scenario}")
            upper.load_state_dict(init["upper"])
            agree = init.get("bc", {}).get("held_out_agreement")
            agree = f"{agree:.0%}" if agree is not None else "n/a"
            rec = init.get("recording", {"cav_driving": "random", "mpc_ped_extension": True})
            print(f"MPC warm start: upper SAC from {cfg.upper_init} (held-out agreement with the MPC {agree}, "
                  f"alpha {float(upper.alpha.detach()):.3g}; recorded with CAVs driven by {rec['cav_driving']}, "
                  f"MPC pedestrian extension {'on' if rec['mpc_ped_extension'] else 'off'}); no random-phase "
                  f"episodes, actor frozen for the first {cfg.upper_actor_freeze_episodes} episodes")
    ### adding MPC transitions to buffer (in both new and resumed runs(replay buffer is empty at resumed at first so mpc helps))
    if cfg.upper_init and cfg.upper_init_preload:
        if os.path.exists(cfg.upper_init):
            upper.buffer.add_batch(**torch.load(cfg.upper_init, weights_only=False)["rows"])
            print(f"B_upper starts with {upper.buffer.size} recorded MPC transitions")
        else:
            print(f"WARNING: {cfg.upper_init} not found; B_upper starts empty")
    cfg.save(os.path.join(run_dir, "config.json"))

    ### add the world model trajectories to the buffer ( the world model will be keeping fine-tuned during training and this would be their first set of data in the replay buffer for them)
    model_buffer = ModelBuffer(cfg.wm_buffer_episodes) ### creates an empty store for world-model training data
    b_model_path = os.path.join(run_dir, "b_model.pt") ### the trajectory data generated at stage 0
    if os.path.exists(b_model_path):
        model_buffer.episodes = torch.load(b_model_path, weights_only=False)[-cfg.wm_buffer_episodes:]

    ### open the log
    log_path = os.path.join(run_dir, "train_log.csv")
    new_log = not os.path.exists(log_path) or start == 0
    fields = LOG_FIELDS
    if not new_log:   # a resumed log keeps its own columns, so rows stay aligned with its header
        with open(log_path, newline="") as f:
            fields = next(csv.reader(f), None) or LOG_FIELDS
        if fields != LOG_FIELDS:
            print(f"{log_path}: resuming with its existing columns; columns added since are not logged")
    with open(log_path, "w" if new_log else "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        if new_log:
            writer.writeheader()

        ## per episode loop
        for ep in range(start, cfg.episodes):
            ### per-episode setup (seeds, time, etc.)
            seed = episode_seed(cfg, "train", ep)
            ped, bike, demand = episode_demand(cfg, "train", ep)
            t0 = time.time()

            ### run one episode, the core of the train.py
            ### stats = a Python dictionary holding one episode's summary numbers: delays, fuel, safety counts, reward totals, losses and so on. It's built in three layers while the episode runs and just after it ends. train.py then writes it as one row of train_log.csv and prints a few of its values.
            stats = run_episode(cfg, run_dir, "train", seed, ped, lower=lower, upper=upper, world_model=wm,
                                training=True, episode=ep, model_buffer=model_buffer, bike_gamma=bike,
                                demand=demand)
            
            # World-model fine-tuning on B_model (Sec. 6.3), N_model-spaced steps of this episode.
            n_wm = cfg.wm_finetune_steps * max(1, stats["sim_steps"] // cfg.wm_finetune_every)
            hist = train_residuals(wm, model_buffer, cfg, n_wm, log_every=0, printer=lambda *_: None)
            stats["wm_loss"] = sum(hist[-20:]) / len(hist[-20:]) if hist else ""
            stats.update(episode=ep, wall_s=round(time.time() - t0, 1),
                         lower_buffer=lower.buffer.size, upper_buffer=upper.buffer.size)
            writer.writerow(stats) ### writes the stats row into log
            f.flush()

            ## print during training
            dem = (f"demand {demand.info['cell']} veh {demand.info['veh_peak']:.0f} ped {ped} bike {bike}"
                   if demand is not None else f"ped {ped} bike {bike}")
            print(f"ep {ep:4d} seed {seed} {dem}: veh TL "
                  f"{stats['veh_time_loss']:.1f}s  ped TL {stats['ped_time_loss']:.1f}s  bike TL "
                  f"{stats['bike_time_loss']:.1f}s  fuel {stats['fuel_cav_mg']:.1f}  CBF {stats['cbf_intervention_rate']:.2%}"
                  f"  red viol {stats['red_light_violations']}  coll {stats['collisions']}  ({stats['wall_s']}s)")

            save_checkpoint(latest, lower, upper, wm, cfg, ep, scenario)
            if (ep + 1) % cfg.checkpoint_every == 0:
                save_checkpoint(os.path.join(ck_dir, f"ep_{ep:04d}.pt"), lower, upper, wm, cfg, ep, scenario)


if __name__ == "__main__":
    main()

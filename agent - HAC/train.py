"""Phase I training loop (Sec. 6): Phase A (SUMO experience) with Phase B updates interleaved.

    python stage0_world_model.py --run-name phase1      # once: world model
    python train.py --run-name phase1                   # then: both SACs

MPC warm start of the upper level (record_mpc_upper.py, pretrain_upper_from_mpc.py):

    python train.py --run-name phase1 --init-upper runs/phase1/upper_mpc_init.pt

Writes runs/<run>/train_log.csv, checkpoints/ep_XXXX.pt, latest.pt and per-episode
results files in the repo's format under runs/<run>/results/, and wm_validation.jsonl (the
full world-model check of every episode; README "Training log" lists the columns).
"""
import csv
import json
import os
import time

import torch

from common_cli import parser, setup
from hrl.runner import (build_agents, episode_seed, episode_traffic, load_checkpoint, run_episode, save_checkpoint,
                        warm_start)
from hrl.world_model.data import ModelBuffer
from hrl.world_model.training import train_residuals, validate

LOG_FIELDS = ["episode", "seed", "ped_gamma", "bike_gamma", "sim_steps", "wall_s", "veh_waiting_time", "veh_time_loss",
              "ped_time_loss", "bike_time_loss", "bike_waiting_time", "queue_m", "bike_queue_m", "rt_conflicts",
              "rt_conflicts_moving",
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
              "shaping_sum",
              # CBF reliance: count, correction size (per CAV-step, per intervention, per barrier),
              # material interventions, barrier margins of the observed states, driving quality
              "cbf_interventions", "cbf_corr_per_step", "cbf_corr_per_intervention", "cbf_corr_per_intervention_red",
              "cbf_corr_per_intervention_green", "cbf_corr_per_intervention_stop", "cbf_rate_gt01", "cbf_rate_gt05",
              "cbf_corr2_sum", "h_green_neg_rate", "h_green_neg_depth_mean", "red_cannot_stop_rate", "dilemma_commits",
              "hard_brake_rate", "jerk_abs_mean",
              # lower level: reward per CAV-step and by term, targets, raw actions, SAC diagnostics
              "r_lower_per_step", "r_lower_energy_sum", "r_lower_distance_sum", "r_lower_intervention_sum",
              "r_lower_headway_sum", "r_lower_goal_sum", "r_lower_standstill_sum", "r_lower_closing_sum", "r_lower_halt_sum", "halts_short",
              "r_lower_intervention_share",
              "goal_reached_share", "mean_goal_overshoot", "stand_gap_share", "mean_stand_excess",
              "last_word_cbf_rate", "last_word_sumo_rate", "last_word_cbf", "last_word_sumo", "last_word_sumo_after_cbf",
              "last_word_steps", "a_raw_mean", "a_raw_std", "a_raw_saturation", "lower_random_steps",
              "lower_pi_loss", "lower_q_mean", "lower_entropy", "lower_updates",
              # upper level: reward by term, weights, how phases were chosen, SAC diagnostics
              "upper_cost_veh", "upper_cost_ped", "upper_cost_bike", "upper_cost_wait", "upper_cost_wait_prio", "veh_wait_max",
              "upper_cost_ped_wait", "ped_wait_max_now",
              "upper_switch_penalty", "upper_cbf_penalty",
              "weight_veh", "weight_ped", "weight_bike", "decisions_policy", "decisions_random", "upper_pi_loss",
              "upper_q_mean", "upper_entropy_ratio", "upper_updates", "max_green_outs", "gap_outs", "upper_nonfinite_rows", "wm_nonfinite_targets",
              # world model: online error at each option's end, and the episode's held-out check
              "wm_online_hdv_pos_rmse", "wm_online_hdv_pos_bias", "wm_online_bike_pos_rmse", "wm_online_bike_pos_bias",
              "wm_online_bike_shared_pos_rmse", "wm_online_bike_lane_pos_rmse", "wm_val_bike_shared_pos_rmse_10s",
              "wm_val_bike_lane_pos_rmse_10s",
              # phase prediction scored against the phases then chosen, and predicted waiting pedestrians
              "phase_pred2_acc", "phase_hold2_acc", "phase_pred3_acc", "phase_hold3_acc", "ped_pred_mae", "ped_pred_bias",
              "wm_online_queue_mae", "wm_online_queue_bias", "wm_pred_options", "wm_val_hdv_pos_rmse_5s",
              "wm_val_hdv_pos_rmse_10s", "wm_val_hdv_pos_rmse_15s", "wm_val_hdv_speed_rmse_10s",
              "wm_val_hdv_pos_rmse_10s_backbone", "wm_val_bike_pos_rmse_10s", "wm_val_bike_pos_rmse_10s_backbone",
              "wm_val_discharge_events", "wm_val_discharge_sumo", "wm_val_discharge_model", "wm_val_s",
              # traffic: tails and CAV vs HDV from tripinfo, energy
              "veh_time_loss_p95", "veh_time_loss_max", "bike_time_loss_p95", "bike_time_loss_max", "ped_time_loss_p95",
              "ped_time_loss_max", "ped_wait_max", "cav_trips", "hdv_trips", "cav_time_loss", "hdv_time_loss",
              "cav_stops", "hdv_stops", "fuel_hdv_mg", "power_cav_kws",
              # compute time per decision (phase choice + world-model targets) and per lower step
              "upper_decision_ms_mean", "upper_decision_ms_max", "lower_act_ms_mean", "lower_act_ms_max",
              ]  ## columns of train_log.csv  (one row per episode)


def wm_validation_columns(report):
    """Flatten validate()'s report into wm_val_* columns: <group>_<pos|speed>_rmse_<horizon>, with
    "_backbone" for the IDM backbone alone, and the queue-discharge check (veh/h per lane)."""
    cols = {}
    for mode, suffix in (("backbone+residual", ""), ("backbone", "_backbone")):
        for group, by_h in report.get(mode, {}).items():
            for h, m in by_h.items():
                cols[f"wm_val_{group}_pos_rmse_{h}{suffix}"] = m["pos_rmse"]
                cols[f"wm_val_{group}_speed_rmse_{h}{suffix}"] = m["speed_rmse"]
    d = report.get("discharge", {})
    cols["wm_val_discharge_events"] = d.get("events", 0)
    cols["wm_val_discharge_sumo"] = d.get("sumo_veh_per_h", float("nan"))
    cols["wm_val_discharge_model"] = d.get("model_veh_per_h", float("nan"))
    return cols


def main():
    p = parser(__doc__)
    p.add_argument("--resume", action="store_true", help="continue from runs/<run>/checkpoints/latest.pt")
    p.add_argument("--world-model", help="world_model.pt from Stage 0 (default: runs/<run>/world_model.pt)")
    p.add_argument("--init-from", help="start from a trained checkpoint's networks (README Departures 29): lower "
                                       "SAC and world model as saved, upper with zero weights on new S_upper inputs")
    p.add_argument("--init-upper", help="MPC warm start of the upper level: upper_mpc_init.pt from "
                                        "pretrain_upper_from_mpc.py (lower level unchanged)")
    args = p.parse_args()
    cfg, run_dir = setup(args)
    if args.init_from:
        cfg.init_from = os.path.abspath(args.init_from)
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
        if cfg.init_from:
            ck0 = warm_start(cfg.init_from, lower, upper, wm, scenario)
            print(f"warm start from {cfg.init_from} (episode {ck0.get('episode')}): lower SAC and world model as "
                  f"saved, upper with {ck0['upper_new_inputs']} new zero-weight inputs, alpha_upper "
                  f"{float(upper.alpha.detach()):.3g}; no random-phase episodes or random CAV actions")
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
        if upper.relabel:
            raise SystemExit("upper_init_preload: recorded MPC rows have no cost terms for preference "
                             "relabelling; set pref_relabel=False (README Departures 29)")
        if os.path.exists(cfg.upper_init):
            upper.buffer.add_batch(**torch.load(cfg.upper_init, weights_only=False)["rows"])
            print(f"B_upper starts with {upper.buffer.size} recorded MPC transitions")
        else:
            print(f"WARNING: {cfg.upper_init} not found; B_upper starts empty")
    cfg.save(os.path.join(run_dir, "config.json"))

    ### add the world model trajectories to the buffer ( the world model will be keeping fine-tuned during training and this would be their first set of data in the replay buffer for them)
    model_buffer = ModelBuffer(cfg.wm_buffer_episodes, plan=plan) ### creates an empty store for world-model training data
    b_model_path = os.path.join(run_dir, "b_model.pt") ### the trajectory data generated at stage 0
    if os.path.exists(b_model_path):
        model_buffer.episodes = torch.load(b_model_path, weights_only=False)[-cfg.wm_buffer_episodes:]
        old = model_buffer.frames_without_yield_data()
        if old:
            print(f"WARNING: {old} of {model_buffer.n_frames()} B_model frames in {b_model_path} have no pedestrian "
                  "yield data; their windows train the residuals without yield points (re-run "
                  "stage0_world_model.py to rebuild b_model.pt)")

    ### open the log
    log_path = os.path.join(run_dir, "train_log.csv")
    new_log = not os.path.exists(log_path) or start == 0
    fields = LOG_FIELDS
    if not new_log:   # a resumed log keeps its own columns, so rows stay aligned with its header
        with open(log_path, newline="") as f:
            fields = next(csv.reader(f), None) or LOG_FIELDS
        if fields != LOG_FIELDS:
            print(f"{log_path}: resuming with its existing columns; columns added since are not logged")
    val_path = os.path.join(run_dir, "wm_validation.jsonl")
    if new_log and os.path.exists(val_path):
        os.remove(val_path)      # a new run starts its world-model checks afresh, as its log
    with open(log_path, "w" if new_log else "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        if new_log:
            writer.writeheader()

        ## per episode loop
        for ep in range(start, cfg.episodes):
            ### per-episode setup (seeds, time, etc.)
            seed = episode_seed(cfg, "train", ep)
            ped, bike, demand, veh_scale = episode_traffic(cfg, "train", ep)
            t0 = time.time()

            ### run one episode, the core of the train.py
            ### stats = a Python dictionary holding one episode's summary numbers: delays, fuel, safety counts, reward totals, losses and so on. It's built in three layers while the episode runs and just after it ends. train.py then writes it as one row of train_log.csv and prints a few of its values.
            stats = run_episode(cfg, run_dir, "train", seed, ped, lower=lower, upper=upper, world_model=wm,
                                training=True, episode=ep, model_buffer=model_buffer, bike_gamma=bike,
                                demand=demand, time_to_teleport=cfg.train_time_to_teleport, ssm=cfg.train_ssm,
                                veh_scale=veh_scale)

            # World-model check, test-then-train: this episode's frames (the newest B_model
            # episode) before the model is fine-tuned on them, so held-out traffic under the
            # current policy. Key numbers in the log, the full report in wm_validation.jsonl.
            t_val = time.time()
            held = ModelBuffer(plan=plan)
            held.episodes = model_buffer.episodes[-1:]
            report = validate(wm, held)
            stats.update(wm_validation_columns(report))
            stats["wm_val_s"] = round(time.time() - t_val, 1)
            with open(val_path, "a") as vf:
                vf.write(json.dumps({"episode": ep, **report}) + "\n")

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
                   if demand is not None else f"repo x{veh_scale:.2f} ped {ped} bike {bike}"
                   if veh_scale is not None else f"ped {ped} bike {bike}")
            print(f"ep {ep:4d} seed {seed} {dem}: veh TL "
                  f"{stats['veh_time_loss']:.1f}s  ped TL {stats['ped_time_loss']:.1f}s  bike TL "
                  f"{stats['bike_time_loss']:.1f}s  fuel {stats['fuel_cav_mg']:.1f}  CBF {stats['cbf_intervention_rate']:.2%}"
                  f" ({stats['cbf_corr_per_intervention']:.2f} m/s2)  a_raw {stats['a_raw_mean']:+.2f}"
                  f" sat {stats['a_raw_saturation']:.0%}  WM 10s {stats.get('wm_val_hdv_pos_rmse_10s', float('nan')):.2f} m"
                  f"  red viol {stats['red_light_violations']}  coll {stats['collisions']}  ({stats['wall_s']}s)")

            save_checkpoint(latest, lower, upper, wm, cfg, ep, scenario)
            if (ep + 1) % cfg.checkpoint_every == 0:
                save_checkpoint(os.path.join(ck_dir, f"ep_{ep:04d}.pt"), lower, upper, wm, cfg, ep, scenario)


if __name__ == "__main__":
    main()

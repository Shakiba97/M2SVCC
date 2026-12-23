"""Episode runner shared by train.py, evaluate.py and stage0_world_model.py."""
import os

from .common import paths  # noqa: F401
from configs.set_parameters import set_parameters, set_volume_paras
from .common.scenario import Scenario
from .hac_loop import HACController
from .env.sumo_env import HRLIntersection

# Demand labels of the repo's results files (environment/single_intersection.py performance_results).
PED_LABEL = {0.01: "LowPed", 0.04: "MedPed", 0.07: "HighPed"}
BIKE_LABEL = {0.01: "LowBike", 0.02: "MedBike", 0.03: "HighBike"}

# Seeds. One seed per episode sets SUMO's --seed (pedestrian and cyclist arrivals, which are
# SUMO flows, and SUMO's own randomness) and the route generator's random_seed (vehicle
# arrivals), as the repo's main.py --seed does. Each use draws from its own block, so no
# evaluation episode replays traffic seen in training, Stage 0 or the MPC recordings. The
# evaluation seeds do not move with base_seed: every run is evaluated on the same traffic, and
# the MPC / actuated runs it is compared with use the same seeds (main.py --seed N).
SEED_BLOCK = 10_000
SEED_BASE = {"train": 0, "stage0": 10_000, "mpc_record": 20_000}
EVAL_SEEDS = tuple(range(30_000, 30_010))


def episode_seed(cfg, use, ep):
    """Seed of episode ep of a use ("train", "stage0" or "mpc_record"): its block + base_seed + ep."""
    i = cfg.base_seed + ep
    if not 0 <= i < SEED_BLOCK:
        raise ValueError(f"base_seed + episode = {i}; it must stay in [0, {SEED_BLOCK}) so the {use} seeds do "
                         f"not run into another block (hrl/runner.py SEED_BASE)")
    return SEED_BASE[use] + i


def make_paras(cfg, seed, ped_gamma, bike_gamma=None, veh_scale=None):
    """The repo's parameters (configs/set_parameters.py, including the signal set-up) for one episode.

    seed is both the SUMO seed and the route generator's random_seed, as the repo's main.py
    --seed sets them, so seed N gives the same traffic as the MPC / actuated run with --seed N.
    bike_gamma None keeps set_parameters'. veh_scale multiplies the generator's low_volume_veh and
    high_volume_veh (training episodes from the repo generator, cfg.train_repo_every); None keeps them.
    """
    paras = set_parameters("single_intersection", cfg.volume_type)
    Scenario.from_paras(paras)          # fails early for a set-up the HAC does not support
    if cfg.simulation_duration != paras["simulation_duration"]:
        d = cfg.simulation_duration
        paras["simulation_duration"] = d
        paras["simulation_steps"] = d // paras["delta_T"]
        paras["time_interval_seconds"] = int(d / 6)
        set_volume_paras(paras)
    if veh_scale is not None:
        paras["low_volume_veh"] *= veh_scale
        paras["high_volume_veh"] *= veh_scale
        set_volume_paras(paras)
    paras["sumo_seed"] = seed
    paras["random_seed"] = seed
    paras["poisson_gamma_pedestrian"] = ped_gamma
    if bike_gamma is not None:
        paras["poisson_gamma_bike"] = bike_gamma
    # The reward weights, also what the MPC teacher optimises and the results files are named by.
    paras["weight(Vehicles/Pedestrians/Bikes)"] = (cfg.alpha, cfg.beta, cfg.gamma_bike)
    return paras


def _cell(order_seed, i):
    """Stratified (vehicle, pedestrian, cyclist) level thirds: every 27 episodes cover all 3 x 3 x 3
    combinations once, in shuffled order."""
    import numpy as np
    block, pos = divmod(i, 27)
    c = int(np.random.default_rng(list(order_seed) + [block]).permutation(27)[pos])
    return c // 9, (c // 3) % 3, c % 3


def episode_demand(cfg, use, ep):
    """(ped_gamma, bike_gamma, demand) of episode ep of a use ("train", "stage0", "mpc_record").
    demand_source "sampled": a Demand drawn by hrl/env/demand.py in a stratified level cell (its
    seed is the episode's seed); ped_gamma and bike_gamma are its repo-equivalent rates, for the
    results-file names. "repo": the repo's generator at the ped_demand_levels x bike_demand_levels
    grid (every pedestrian level at each cyclist level), demand None."""
    if cfg.demand_source == "repo":
        n_ped = len(cfg.ped_demand_levels)
        return (cfg.ped_demand_levels[ep % n_ped],
                cfg.bike_demand_levels[(ep // n_ped) % len(cfg.bike_demand_levels)], None)
    if cfg.demand_source != "sampled":
        raise ValueError(f"demand_source = {cfg.demand_source!r}: use 'sampled' or 'repo'")
    import numpy as np
    from .env.demand import sample_demand
    cell = _cell((cfg.base_seed, SEED_BASE[use]), ep)
    d = sample_demand(cfg, np.random.default_rng(episode_seed(cfg, use, ep)), cell)
    return d.info["ped_gamma"], d.info["bike_gamma"], d


def episode_traffic(cfg, use, ep):
    """(ped_gamma, bike_gamma, demand, veh_scale) of episode ep: episode_demand's, except that with
    cfg.train_repo_every = n > 0 every n-th training episode (ep % n == n - 1) is a mix episode at
    the ped_demand_levels x bike_demand_levels grid. cfg.train_mix "skewed" (default): our strongly
    lopsided traffic, demand.skewed_demand (README Departures 15). "repo": the repo's
    asymmetric traffic, its vehicle volumes scaled
    by a factor drawn from cfg.train_repo_veh_scale, rotated by 0-3 approaches when
    cfg.train_repo_rotate: rotation 0 is the repo generator itself (demand None, veh_scale), the others
    demand.repo_like_demand (README Departures 13). With cfg.train_focus_share > 0, that share of the
    training episodes (drawn per episode) is sampled demand from a cfg.train_focus_cells cell instead
    (README Departures 34)."""
    if use == "train" and cfg.train_focus_share > 0 and cfg.demand_source == "sampled":
        import numpy as np
        cells = [c.strip() for c in cfg.train_focus_cells.split(",") if c.strip()]
        if not cells or any(len(c) != 3 or set(c) - set("LMH") for c in cells):
            raise ValueError(f"train_focus_cells = {cfg.train_focus_cells!r}: give cells like 'LLL,LLM'")
        rng = np.random.default_rng((cfg.base_seed, SEED_BASE[use], ep, 17))
        if rng.uniform() < cfg.train_focus_share:
            from .env.demand import sample_demand
            cell = tuple("LMH".index(x) for x in cells[int(rng.integers(len(cells)))])
            d = sample_demand(cfg, np.random.default_rng(episode_seed(cfg, use, ep)), cell)
            return d.info["ped_gamma"], d.info["bike_gamma"], d, None
    n = cfg.train_repo_every
    if use == "train" and n > 0 and ep % n == n - 1 and cfg.demand_source == "sampled":
        import numpy as np
        i = ep // n
        n_ped = len(cfg.ped_demand_levels)
        ped = cfg.ped_demand_levels[i % n_ped]
        bike = cfg.bike_demand_levels[(i // n_ped) % len(cfg.bike_demand_levels)]
        rng = np.random.default_rng((cfg.base_seed, SEED_BASE[use], ep, 13))
        if cfg.train_mix == "skewed":    # strongly lopsided traffic of our own (README Departures 15)
            from .env.demand import skewed_demand
            p = set_parameters("single_intersection", cfg.volume_type)
            d = skewed_demand(cfg, rng, ped, bike if bike is not None else p["poisson_gamma_bike"])
            return ped, d.info["bike_gamma"], d, None
        if cfg.train_mix != "repo":
            raise ValueError(f"train_mix = {cfg.train_mix!r}: use 'skewed' or 'repo'")
        lo, hi = cfg.train_repo_veh_scale
        scale = float(rng.uniform(lo, hi))
        rotation = int(rng.integers(4)) if cfg.train_repo_rotate else 0
        if rotation == 0:            # the repo generator itself: the evaluation grid's pattern
            return ped, bike, None, scale
        from .env.demand import repo_like_demand
        p = set_parameters("single_intersection", cfg.volume_type)
        d = repo_like_demand(cfg, rotation, scale, ped, bike if bike is not None else p["poisson_gamma_bike"],
                             p["low_volume_veh"], p["high_volume_veh"], p["left_right_ratio"])
        return ped, d.info["bike_gamma"], d, None
    return (*episode_demand(cfg, use, ep), None)


def eval_demand(cfg, i):
    """The i-th demand of the sampled evaluation suite and its seed (30000 + i): the same suite for
    every run with the same demand_* ranges, whatever base_seed is."""
    import numpy as np
    from .env.demand import sample_demand
    seed = EVAL_SEEDS[0] + i
    return seed, sample_demand(cfg, np.random.default_rng(seed), _cell((EVAL_SEEDS[0],), i))


def results_name(control, paras, cfg, demand=None):
    """The repo's results file name (performance_results), with the HAC weights for "hrl".
    A sampled demand (hrl/env/demand.py) is marked "_sampled(<cell>)"; its pedestrian and cyclist
    labels are its repo-equivalent rates."""
    ped = PED_LABEL.get(paras["poisson_gamma_pedestrian"], f"ped{paras['poisson_gamma_pedestrian']}")
    # Weights to 3 significant digits: (0.333, 0.333, 0.333) for the equal default.
    w = "_(" + ", ".join(f"{x:.3g}" for x in paras["weight(Vehicles/Pedestrians/Bikes)"]) + ")" if control == "hrl" else ""
    # A cyclist demand other than the repo's default is marked (the repo's names do not carry it).
    default_bike = set_parameters("single_intersection", cfg.volume_type)["poisson_gamma_bike"]
    bike = "" if paras["poisson_gamma_bike"] == default_bike else \
        f"_{BIKE_LABEL.get(paras['poisson_gamma_bike'], 'bike' + str(paras['poisson_gamma_bike']))}"
    return (f"{control}_penetration({paras['penetration']})_EVratio({paras['ratio_ev']})_{paras['ped_phasing']}"
            f"_{paras['ped_subsetting']}_{paras['ped_demand_symmetry']}{w}_{ped}{bike}"
            f"{_demand_tag(demand)}_seed({paras['sumo_seed']}).txt")


def _demand_tag(demand):
    if demand is None:
        return ""
    cell = demand.info.get("cell")
    return f"_sampled({cell})" if cell else f"_{demand.info.get('pattern', 'custom')}"


def run_episode(cfg, run_dir, label, seed, ped_gamma, *, lower=None, upper=None, world_model=None,
                training=False, episode=0, model_buffer=None, program="hrl", results_dir=None,
                max_extra_seconds=1800, printer=print, teacher_factory=None, record_upper=False,
                bike_gamma=None, demand=None, drive_cavs=True, time_to_teleport=None, ssm=True, veh_scale=None):
    """demand: a hrl/env/demand.py Demand replacing the repo generator's traffic (ped_gamma and
    bike_gamma then only label the results file; pass the demand's repo-equivalent rates).
    program: "hrl" (the HAC), "actuated" (the repo's actuated program, Concurrent only),
    "cyclic" (the fixed-time Stage 0 baseline, hrl/env/baseline.py) or "dualring" (the fully
    actuated dual-ring baseline on the HAC's 8 phases, hrl/env/baseline.py; Concurrent only) or
    "dualring4" (the same on the actuated program's 4 phases 0, 3, 4, 7) or "maxpressure" (multimodal
    max-pressure on the HAC's phases with the upper SAC's decision points and constraints,
    hrl/env/baseline.py MaxPressure; README Departures 30) or "actuated_cav" (the repo's actuated program,
    timed by SUMO, with the HAC's CAV layer following its committed plan: hrl/env/baseline.py
    SumoProgramSignal, README Departures 31; needs lower and world_model; "actuated_pb_cav": the same on the
    push-button program, README Departures 32) or "actuated_pb" (the repo's actuated
    program with a pedestrian push button, hrl/env/baseline.py push_button_program / ActuatedPushButton, README
    Departures 32).
    teacher_factory(paras, env), called once SUMO runs, returns an upper-level teacher that
    picks the phases (record_mpc_upper.py). record_upper returns the upper transitions in
    stats["upper_rows"]. drive_cavs False leaves the CAVs to SUMO's car following, like the
    human-driven cars (record_mpc_upper.py --cav-driving sumo). time_to_teleport: None uses
    cfg.time_to_teleport; train.py passes cfg.train_time_to_teleport. ssm False runs without SUMO's
    SSM conflict device (train.py passes cfg.train_ssm). veh_scale: the repo generator's vehicle
    volumes scaled (episode_traffic); its episodes log demand_cell "repo"."""
    from .env.baseline import ActuatedPushButton, CyclicBaseline, DualRingActuated, MaxPressure, SumoProgramSignal
    paras = make_paras(cfg, seed, ped_gamma, bike_gamma, veh_scale=veh_scale)
    env = HRLIntersection(paras, cfg, run_dir, label, demand=demand)
    env.start({"actuated_cav": "actuated", "actuated_pb_cav": "actuated_pb"}.get(program, program),
              time_to_teleport=time_to_teleport, ssm=ssm)
    ctrl = teacher = None
    baseline = (CyclicBaseline(env.plan, cfg.dt) if program == "cyclic" else
                DualRingActuated(env.plan, cfg) if program == "dualring" else
                DualRingActuated(env.plan, cfg, four_phase=True) if program == "dualring4" else
                MaxPressure(env.plan, cfg) if program == "maxpressure" else
                ActuatedPushButton(env.plan, env.push_button) if program in ("actuated_pb", "actuated_pb_cav") else None)
    if program in ("hrl", "actuated_cav", "actuated_pb_cav"):
        teacher = teacher_factory(paras, env) if teacher_factory is not None else None
        ctrl = HACController(cfg, env.plan, lower, upper, world_model, training=training, episode=episode,
                             model_buffer=model_buffer, teacher=teacher, record_upper=record_upper,
                             drive_cavs=drive_cavs,
                             signal_source=(SumoProgramSignal(env.plan, cfg) if program == "actuated_cav" else
                                            SumoProgramSignal(env.plan, cfg, add_file=os.path.join(env.sim_dir, "actuated.add.xml"),
                                                              pb_info=env.push_button) if program == "actuated_pb_cav" else None))
    if model_buffer is not None:
        model_buffer.start_episode()
    max_steps = int((cfg.simulation_duration + max_extra_seconds) / cfg.dt)
    step = 0
    try:
        while env.is_active() and step < max_steps:
            network_state = env.get_state_cur_intersection(step)
            env.count_moving_conflicts()      # rt_conflicts_moving (evaluation metric; the repo's count is unchanged)
            if ctrl is not None:
                if baseline is not None:          # the push button under the CAV layer ("actuated_pb_cav")
                    baseline.apply(env, network_state)
                ctrl.step(env, network_state)
            else:
                if baseline is not None:
                    baseline.apply(env, network_state)
                if model_buffer is not None:
                    obs = env.observe()
                    model_buffer.add_frame(obs["ids"], obs["lane"], obs["x"], obs["v"], obs["L"],
                                           env.frame_types(obs), obs["code"], obs["delay"], link=obs["link"],
                                           state=obs["state_string"], peds=env.pedestrian_stats(network_state)[0])
            env.calculate_extra_metrics()
            env.simulation_step()
            step += 1
        stats = ctrl.finish(env) if ctrl is not None else {"collisions": env.stats["collisions"],
                                                           "teleports": env.stats["teleports"]}
        if baseline is not None and hasattr(baseline, "summary"):
            stats.update(baseline.summary())
        if ctrl is not None and ctrl.signal_source is not None:
            stats.update(ctrl.signal_source.summary())
    finally:
        env.close()
        if teacher is not None:
            teacher.close()
    if ctrl is not None and record_upper:
        stats["upper_rows"] = ctrl.demo_rows
    if teacher is not None:
        stats.update(teacher.summary())
    results_dir = results_dir or os.path.join(run_dir, "results")
    os.makedirs(results_dir, exist_ok=True)
    path = os.path.join(results_dir, results_name("hrl" if program == "hrl" else program, paras, cfg, demand))
    safety = {k: stats[k] for k in ("red_light_violations", "collisions", "teleports", "cbf_infeasible",
                                    "cbf_infeasible_red", "cbf_infeasible_green", "cbf_infeasible_stop",
                                    "cbf_intervention_rate", "cbf_raise_rate", "min_gap", "gap_below_d0_new_leader",
                                    "gap_below_d0_same_leader") if k in stats}
    extra = {f"HAC {k}": v for k, v in safety.items()}
    extra["HAC signal set-up"] = env.scenario.name
    extra["HAC bike demand"] = paras["poisson_gamma_bike"]
    if demand is not None:
        extra["HAC demand"] = demand.info
        stats.update({f"demand_{k}": v for k, v in demand.info.items()})
    env.write_results(path, extra=extra)
    stats.update(trip_distribution(env.trip_file, env.cav_ids))
    stats.update({
        "seed": seed, "ped_gamma": ped_gamma,
        "bike_gamma": paras["poisson_gamma_bike"], "sim_steps": step,
        "veh_trips_completed": env.trips_completed, "bike_trips_completed": env.bike_trips_completed,
        "veh_waiting_time": env.waiting_time_avg, "veh_time_loss": env.lost_time_avg,
        "ped_time_loss": env.lost_time_avg_ped, "bike_time_loss": env.lost_time_avg_bike,
        "bike_waiting_time": env.waiting_time_avg_bike, "queue_m": env.queue_avg, "bike_queue_m": env.queue_avg_bike,
        "rt_conflicts": env.right_turn_conflicts_measure(), "rt_conflicts_moving": len(env.rt_conflicts_moving),
        "bike_veh_conflicts": env.bike_veh_conflicts,
        "veh_veh_conflicts": env.veh_veh_conflicts,
        "fuel_cav_mg": env.fuel_total_cav_external_model / max(len(paras["veh_id_with_ev"]["cav_ice"]), 1),
        # per vehicle, as the results file's lines (write_results)
        "fuel_hdv_mg": env.fuel_total_hdv_external_model / max(len(paras["veh_id_with_ev"]["hdv_ice"]), 1),
        "power_cav_kws": env.power_total_cav_external_model / max(len(paras["veh_id_with_ev"]["cav_ev"]), 1),
        "results_file": path,
    })
    if veh_scale is not None:       # a training episode from the repo generator (episode_traffic)
        stats.update(demand_cell="repo", demand_veh_pattern=cfg.volume_type, demand_veh_peak=paras["high_volume_veh"],
                     demand_ped_gamma=ped_gamma, demand_bike_gamma=paras["poisson_gamma_bike"])
    return stats


def trip_distribution(trip_file, cav_ids):
    """Spreads behind the repo's trip averages, from an episode's tripinfo file: time-loss tails
    (95th percentile, max) per mode, the longest pedestrian wait, and CAVs vs HDVs (mean time
    loss and stops, a stop being SUMO's waitingCount: a fall below 0.1 m/s).

    As in the repo's get_average_delay_endtime: only finished trips (a capped, jammed episode
    leaves its worst ones out), cyclists told by "bike" in their id, pedestrian time loss from
    the walk stage. Every training episode writes the same tripinfo_train.xml, so these are
    computed per episode here; nan where a group has no finished trip."""
    import xml.etree.ElementTree as ET

    import numpy as np
    try:
        root = ET.parse(trip_file).getroot()
    except (OSError, ET.ParseError):
        return {}
    cav_ids = set(cav_ids)
    tl = {"cav": [], "hdv": [], "bike": [], "ped": []}
    stops = {"cav": [], "hdv": []}
    ped_wait = []
    for e in root:
        if e.tag == "tripinfo":
            vid = e.get("id")
            g = "bike" if "bike" in vid else ("cav" if vid in cav_ids else "hdv")
            tl[g].append(float(e.get("timeLoss")))
            if g != "bike":
                stops[g].append(float(e.get("waitingCount")))
        elif e.tag == "personinfo":
            walk = e.find("walk")
            tl["ped"].append(float((walk if walk is not None else e).get("timeLoss")))
            ped_wait.append(float(e.get("waitingTime", "nan")))

    def stat(fn, values):
        return float(fn(values)) if values else float("nan")

    def p95(values):
        return np.percentile(values, 95)

    veh = tl["cav"] + tl["hdv"]
    out = {"veh_time_loss_p95": stat(p95, veh), "veh_time_loss_max": stat(max, veh),
           "bike_time_loss_p95": stat(p95, tl["bike"]), "bike_time_loss_max": stat(max, tl["bike"]),
           "ped_time_loss_p95": stat(p95, tl["ped"]), "ped_time_loss_max": stat(max, tl["ped"]),
           "ped_wait_max": stat(max, ped_wait)}
    for g in ("cav", "hdv"):
        out[f"{g}_trips"] = len(tl[g])
        out[f"{g}_time_loss"] = stat(np.mean, tl[g])
        out[f"{g}_stops"] = stat(np.mean, stops[g])
    return out


def stage0_program(cfg):
    """The Stage 0 baseline: the repo's actuated program when the network has one, else cyclic."""
    paras = make_paras(cfg, 0, cfg.ped_demand_levels[0])
    return "actuated" if Scenario.from_paras(paras).has_program("actuated") else "cyclic"


def make_plan(cfg):
    from environment.sumo_network_reader import SumoNetworkReader
    from .upper.signal_plan import SignalPlan
    paras = make_paras(cfg, 0, cfg.ped_demand_levels[0])
    return SignalPlan(SumoNetworkReader(paras).read(), Scenario.from_paras(paras), dt=cfg.dt)


def build_agents(cfg):
    import torch
    from .lower.sac import LowerSAC
    from .lower.state import lower_dim
    from .upper.sac import UpperSAC
    from .upper.state import upper_dim
    from .world_model.rollout import LaneWorldModel
    torch.set_num_threads(cfg.torch_threads)
    plan = make_plan(cfg)
    return (plan, LowerSAC(lower_dim(plan.n_phases, cfg.lower_action_range == "residual"), cfg), UpperSAC(upper_dim(cfg, plan), plan.n_phases, cfg),
            LaneWorldModel(cfg))


def save_checkpoint(path, lower, upper, world_model, cfg, episode, scenario=None):
    import torch
    torch.save({"lower": lower.state_dict(), "upper": upper.state_dict(), "world_model": world_model.state_dict(),
                "config": cfg.to_dict(), "episode": episode, "scenario": scenario}, path)


def warm_start(path, lower, upper, world_model, scenario):
    """Start a new run from a trained checkpoint (cfg.init_from, README Departures 29): the lower SAC and the
    world model as saved; the upper networks with zero weights on the S_upper inputs the checkpoint did not
    have, which must be the last ones (the preference weights), so the run starts with the checkpoint's
    policy whatever those inputs hold. Optimisers and replay buffers start fresh. Returns the checkpoint."""
    import torch
    ck = torch.load(path, weights_only=False)
    if ck.get("scenario") != scenario:
        raise SystemExit(f"{path} was trained with signal set-up {ck.get('scenario')}, not {scenario}")
    load_checkpoint(path, lower=lower, world_model=world_model, scenario=scenario)
    old, extra = ck["upper"], 0
    for net in ("actor", "q1", "q2", "q1_t", "q2_t"):
        module = getattr(upper, net)
        sd = module.state_dict()
        for k, v in old[net].items():
            if v.shape == sd[k].shape:
                sd[k] = v.clone()
            elif k == "0.weight" and v.shape[0] == sd[k].shape[0] and v.shape[1] < sd[k].shape[1]:
                extra = sd[k].shape[1] - v.shape[1]
                w = torch.zeros_like(sd[k])
                w[:, :v.shape[1]] = v
                sd[k] = w
            else:
                raise SystemExit(f"{path}: upper {net}.{k} has shape {tuple(v.shape)}, this run {tuple(sd[k].shape)}")
        module.load_state_dict(sd)
    with torch.no_grad():
        upper.log_alpha.copy_(old["log_alpha"])
    if extra and not (upper.relabel or extra == 3):
        raise SystemExit(f"{path}: S_upper has {extra} more inputs than the checkpoint's, not the 3 preference weights")
    ck["upper_new_inputs"] = extra
    return ck


def load_checkpoint(path, lower=None, upper=None, world_model=None, scenario=None):
    """scenario: the current signal set-up's name; a checkpoint trained on another one is refused."""
    import torch
    ck = torch.load(path, weights_only=False)
    saved = ck.get("scenario")
    if scenario is not None and saved != scenario:
        raise ValueError(f"{path} was trained with signal set-up {saved or 'the pedestrian-only network'}, but "
                         f"configs/set_parameters.py now gives {scenario}; it cannot be resumed or evaluated here")
    if lower is not None:
        # Checkpoints saved before the action range was stored with the weights: take it from their config
        # (the default was then "symmetric").
        sd = dict(ck["lower"])
        n_saved, n_now = sd["actor"]["0.weight"].shape[1], lower.actor[0].in_features
        if n_saved != n_now:
            raise ValueError(f"{path}: its lower SAC takes {n_saved} state inputs but S_lower now has {n_now}; "
                             "this checkpoint cannot be resumed or evaluated, start a new run")
        sd.setdefault("action_range", ck.get("config", {}).get("lower_action_range", "symmetric"))
        lower.load_state_dict(sd)
    if upper is not None:
        upper.load_state_dict(ck["upper"])
    if world_model is not None and "world_model" in ck:
        world_model.load_state_dict(ck["world_model"])
    return ck

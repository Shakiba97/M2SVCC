"""Hyperparameters for the Phase I hierarchical (HAC-style) RL agent.

Section numbers refer to "Phase I Methodology v3" (8 Nov 2026).
Values marked TUNE are not fixed by the methodology and need a sweep.

Override any field from the command line with  --set name=value  (repeatable),
or with a JSON file passed as  --config file.json .
"""
import json
from dataclasses import asdict, dataclass

# Fields of the pedestrian-only version (branch main-pedestrian-only) that no longer exist.
_TIMING = "the clearance times now come from configs/set_parameters.py (hrl/common/scenario.py)"
_BIKE = "the cyclist backbone is now the repo's cyclist model (bike_v_max, bike_k, bike_dmin, ...)"
_SEED = ("an episode's seed now sets both SUMO's seed and the vehicle arrivals, and each use has its own "
         "seed block (hrl/runner.py SEED_BASE), so training traffic always differs from evaluation traffic")
REMOVED_FIELDS = {"yellow_time": _TIMING, "all_red_time": _TIMING,
                  "bike_v_des": _BIKE, "bike_T": _BIKE, "bike_s0": _BIKE,
                  "vary_train_vehicles": _SEED, "vehicle_seed_offset": _SEED}


@dataclass
class HACConfig:
    # ---------------------------------------------------------------- run
    run_name: str = "phase1"
    episodes: int = 450     # 300 until 3 Dec; 450 gives the sampled boxes their 300 episodes back next to the mix (README Departures 15)
    # Episode ep's seed is its use's block + base_seed + ep: training 0, Stage 0 10000, MPC
    # recording 20000 (hrl/runner.py). The seed sets SUMO's seed and the route generator's
    # random_seed, so every episode has its own vehicles, pedestrians and cyclists. Evaluation uses
    # 30000-30009 whatever base_seed is.
    base_seed: int = 0
    # Seeds the agents' own random numbers at the start of every script (common_cli.setup):
    # Python's random, NumPy's global generator and torch (network weights, SAC sampling, random
    # phases and warm-up actions). The traffic has its own seeds (base_seed). Same agent_seed and
    # settings: the same run; another agent_seed: another training run on the same traffic.
    agent_seed: int = 0
    # Pedestrian and cyclist Poisson rates cycled over the training episodes (repo labels: pedestrians
    # 0.01 Low, 0.04 Med, 0.07 High; cyclists 0.01 Low, 0.02 Med, 0.03 High). Every pedestrian level
    # is played at each cyclist level in turn. The signal set-up (ped_phasing, ped_subsetting and
    # its clearance times) is the one in configs/set_parameters.py, as for the MPC.
    ped_demand_levels: tuple = (0.01, 0.04, 0.07)
    bike_demand_levels: tuple = (0.01, 0.02, 0.03)
    # Training demand (hrl/env/demand.py). "sampled": every training, Stage 0 and MPC-recording
    # episode draws its own demand: each approach's car volume, turning shares and lane use, each
    # crossing's pedestrians in both directions, each approach's cyclists, and how each changes over
    # the episode. "repo": the repo's generator at the ped_demand_levels x bike_demand_levels grid.
    demand_source: str = "sampled"
    # Peak volume of the busiest approach [veh/h]; 900 keeps the repo's evaluation demand (busiest
    # approach 800) inside the range.
    demand_veh_peak: tuple = (100.0, 900.0)
    # Cap on the sum of the four approaches' peak volumes [veh/h] at medium (or lower) and at the top
    # pedestrian / cyclist load, linear in between (load = mean position of ped and bike gamma in
    # their ranges). Above the cap the other approaches are scaled down. From the saturation check of
    # the repo's actuated program in Concurrent permitted_right (README, Training demand): equal flat
    # demand on every approach is still served at 4 x 800 with medium and 4 x 600 with the top load.
    # A symmetric draw is scaled down alike on every approach.
    demand_veh_total_cap: tuple = (3200.0, 2400.0)
    demand_ped_gamma: tuple = (0.005, 0.085)   # pedestrians as the repo's poisson_gamma_pedestrian (12 x gamma ped/s in all)
    demand_bike_gamma: tuple = (0.005, 0.035)  # cyclists as the repo's poisson_gamma_bike (11.5 x gamma bikes/s in all)
    demand_min_share: float = 0.1              # quietest approach or leg, as a share of the busiest
    demand_turn_share: tuple = (0.05, 0.35)    # range of the left and of the right share of an approach's cars / cyclists
    demand_through_shared_max: float = 0.5     # through cars starting on the shared right/through lane, up to
    demand_diag_share: tuple = (0.0, 0.5)      # pedestrians on the diagonal walks
    demand_profile_floor: tuple = (0.4, 1.0)   # lowest rate within an episode, as a share of its peak
    demand_intervals: int = 6                  # time intervals per episode (the repo's 150 s)
    volume_type: str = "asymmetric"
    simulation_duration: int = 900          # s of vehicle/pedestrian demand (repo default)
    sumo_gui: bool = False                  # needs HAC_SUMO_BACKEND=traci (libsumo has no GUI)
    # SUMO version for every run that is compared (HAC, MPC, actuated); any other version warns.
    sumo_version: str = "1.26.0"
    # SUMO ballistic position update matches the kinematics used by the CBF and the
    # world model (Sec. 4.3, 5.2). Set False to use SUMO's default Euler update.
    ballistic: bool = True
    # SUMO speed mode for RL-controlled CAVs. 31 keeps SUMO's own safety checks as a
    # backstop (they are counted as "sumo_overrides"); 0 leaves safety to the CBF alone.
    cav_speed_mode: int = 31
    # SUMO default (also used by the repo's MPC/actuated runs). A vehicle stuck this long is
    # teleported across the junction, which hides starvation in the delay metrics; use -1 to
    # disable (episodes are then capped by run_episode's max_extra_seconds). Used by evaluation,
    # Stage 0 and the MPC recording, so they match the MPC/actuated results.
    time_to_teleport: int = 300
    # time_to_teleport of training episodes (train.py; README Departures): -1 = never, so a
    # vehicle starved at a red keeps adding delay to r_upper instead of being teleported away.
    train_time_to_teleport: int = -1
    # SUMO's SSM conflict device in training episodes. The repo's route generator puts it on the
    # vTypes, and while a jam stands it keeps every nearby pair's data in memory: a forced 900 s
    # standstill grew SUMO from 0.2 to 19 GB (0.1 GB flat without it; runs/_analysis/
    # ssm_memtest.py), and a jammed early training episode took the trainer past 52 GB (2 Dec
    # pilot; the PC froze twice before a cap was set). Training only logs the conflict counts and
    # learns nothing from them, so False strips the device from training route files (those
    # counts are then nan; right-turn conflicts are counted without it). Vehicle dynamics are
    # unchanged (a re-run without it matched the pilot exactly). Evaluation, Stage 0 and the MPC
    # recording keep it, so their conflict counts stay comparable with the MPC and actuated runs.
    train_ssm: bool = False
    # Training traffic mix (README Departures 13): every train_repo_every-th training episode
    # (episode % n == n - 1) uses the repo's own generator (configs/set_parameters.py, volume_type;
    # asymmetric: W and S carry twice E and N) with low_volume_veh / high_volume_veh scaled by a factor
    # drawn from train_repo_veh_scale, at the ped_demand_levels x bike_demand_levels grid. The sampled
    # patterns made a single-approach phase (through + left of one approach) pay off in only 18% of
    # the 300 training episodes of 2 Dec, while the repo grid the results are compared on always does.
    # Training seeds stay below the evaluation block. 0 = sampled demand only.
    train_repo_every: int = 3
    train_repo_veh_scale: tuple = (0.7, 1.5)
    # Rotate that asymmetric pattern by 0-3 approaches (drawn per episode), so every approach is the
    # busy one in some episodes and every single-approach phase (1, 2, 5, 6) pays off sometimes; the
    # repo's own orientation (W and S busy) only teaches phases 5 and 2. Rotation 0 is the repo
    # generator itself, 1-3 hrl/env/demand.py repo_like_demand with its volumes, ramp and turn ratio.
    train_repo_rotate: bool = True
    # What those mix episodes are (README Departures 15): "skewed" = our own strongly lopsided traffic
    # (hrl/env/demand.py skewed_demand), "repo" = the repo's asymmetric traffic above (Departures 13).
    # The repo's traffic barely rewards the single-approach phases: by the critical lane flows they save
    # 9% of the W-E axis's green and 0% of the S-N axis's over the paired phases (demand.single_approach_gain),
    # so phase 2 never pays there. Skewed: one busy approach, or two busy neighbours (share
    # train_skew_two, volumes x train_skew_two_scale), each with a heavy through AND a heavy left; the
    # quiet approaches carry train_skew_quiet x those rates. Peak veh/h. The single-approach phase of a
    # busy approach then saves about 20-30% of its axis's green. Also keeps the evaluation generator out of training.
    train_mix: str = "skewed"
    train_skew_through: tuple = (450.0, 750.0)
    train_skew_left: tuple = (150.0, 300.0)
    train_skew_quiet: tuple = (0.1, 0.25)
    train_skew_two: float = 0.5
    train_skew_two_scale: float = 0.8
    torch_threads: int = 8
    device: str = "cpu"

    # ---------------------------------------------------------- timescales (Sec. 2)
    dt: float = 0.5                          # lower step = SUMO step [s]
    window: float = 5.0                      # upper window ΔT_s [s]
    # Yellow, all-red, flashing don't-walk and head-start times come from configs/set_parameters.py
    # (hrl/common/scenario.py), so the HAC and the MPC play the same signal program.
    min_green: float = 5.0                   # Eq. 5i: no two transitions in a row -> one window
    # Longest green [s], counted from the start of the phase's green (its walk, with a head start):
    # from then on the current phase is illegal and the upper level must change phase
    # (upper/masking.py; README Departures). The repo's actuated program allows 45 s (maxDur)
    # plus a 5 s extension. 0 = no cap.
    max_green: float = 60.0
    ped_speed: float = 1.0                   # S_p in G_p (repo value) [m/s]

    # ------------------------------------------------------- vehicle limits (Sec. 5)
    a_max: float = 3.0                       # SUMO vType accel
    # Braking limit of the CAVs, as the MPC's faster-scale model (a.lo = -5 in the GAMS) and
    # paras["min_acc"]["Car"] = -5 in configs/set_parameters.py, which is also the cars vType decel.
    a_min: float = -5.0                      # = -b_max
    b_max: float = 5.0
    v_max: float = 13.0                      # speed limit / vType maxSpeed
    control_range: float = 200.0             # repo communication_range [m]
    # Road users stay tracked (leaders, B_model) until this far past the stop line [m]; with
    # cav_release "exit" the lower episode also runs to here.
    L_exit: float = 30.0
    # Where RL control of a CAV ends and SUMO's car following (the human-driven cars' vType) takes
    # over: "stop_line", when its front bumper crosses the stop line (its lower episode ends
    # there), or "exit", L_exit past the line (Sec. 3 as written). README Departures: under "exit"
    # a lower policy that brakes after the line stops CAVs inside the junction.
    cav_release: str = "stop_line"
    # Range of the lower policy's a_raw (y = tanh output):
    #   "asymmetric": [a_min, a_max], y < 0 scaled by b_max and y >= 0 by a_max, so y = 0 is a_raw = 0.
    #                 The policy can request every deceleration the CBF can apply, so it is only
    #                 charged w_s for corrections it could have avoided.
    #   "symmetric":  a_raw = tanh * a_max (Sec. 3.4), [-3, 3]; corrections below -3 are unavoidable
    #                 but still charged.
    #   "full":       tanh mapped linearly to [a_min, a_max]; y = 0 is a_raw = -0.75.
    # The range is saved with the lower weights; loading a checkpoint switches to the range it was trained with.
    lower_action_range: str = "asymmetric"

    # ------------------------------------------------------------- CBF (Sec. 5)
    # TUNE (0 < gamma_c <= 1). tests/test_cbf.py: with leaders braking at up to b_max the headway
    # barrier alone keeps gap >= d_0 at gamma_c = 0.2 and 0.5 but not at 1.0 (collision); with the
    # h_stop backstop 1.0 still ends at 1.95 m (README Decision 2).
    gamma_c: float = 0.5
    # Standstill margin of h_red [m]: where the CBF lets a CAV stop before a red line. 1.0 = SUMO's own
    # stop position (jmStoplineGap, default 1 m): with 0.5 SUMO braked harder than the CBF in 3.8% of the
    # controlled steps, cars standing at 1 m whose CBF-allowed creep SUMO refused (README Departures 14).
    # The world model's backbone uses it too (red-light stop decision, cyclists' stopping speed).
    d_s: float = 1.0
    tau_h: float = 1.0                       # safe time headway [s] (repo tau_cf)
    d_0: float = 2.0                         # bumper-to-bumper jam gap [m] (SUMO minGap)
    red_linear_approx: bool = False          # use a_red ≈ c0/c1 instead of the exact root
    use_stop_backstop: bool = True           # add h_stop (Sec. 5.2); it covers the leader's one-step lag
    a_lead_conservative: bool = False        # use a_lead = -b_max instead of a_lead_prev

    # ---------------------------------------------------- world model (Sec. 4)
    H_w: int = 3                             # windows rolled out
    idm_v0: float = 13.0
    idm_T: float = 1.0
    idm_s0: float = 2.0
    idm_delta: float = 4.0
    idm_b_comf: float = 1.67                 # repo comf_acc
    rollout_brake: float = 5.0               # braking limit inside the rollout (SUMO decel)
    glosa_tau: float = 2.0                   # speed-tracking relaxation time [s]
    # Cyclist backbone: the repo's cyclist model (M2SVCC Eq. 1-2) with the values of
    # configs/set_parameters.py (max_spd, k, dmin, Ai, Bi, mass, max_acc, min_acc for "Bike").
    bike_v_max: float = 5.5
    bike_k: float = 1.09
    bike_dmin: float = 2.2
    bike_A: float = 500.0
    bike_B: float = 0.08
    bike_mass: float = 10.0
    bike_tau: float = 0.5                    # relaxation time of the desired speed (the repo uses 0.5 s)
    bike_a_max: float = 1.2
    bike_b_max: float = 3.0
    bike_b_comf: float = 1.5                 # stopping at a red line / yield point (not in the repo's model), TUNE
    residual_hidden: int = 64
    residual_scale: float = 2.0              # max |residual| [m/s^2]
    wm_K: int = 10                           # K-step unrolled loss (Sec. 4.4)
    wm_lambda_v: float = 1.0
    wm_lr: float = 1e-3
    wm_batch: int = 64
    wm_pretrain_steps: int = 3000
    wm_finetune_every: int = 200             # N_model (env steps)
    wm_finetune_steps: int = 20
    wm_buffer_episodes: int = 20
    # Predicted phases for windows 2..H_w (Sec. 6.2): "policy" applies the upper SAC to the rolled-out
    # state once phase_prediction_warmup_episodes have passed (the current phase is held before
    # that); "hold" always holds the current phase.
    phase_prediction: str = "policy"
    phase_prediction_warmup_episodes: int = 30
    upper_lookahead: bool = False            # Sec. 4.5 optional extension
    lookahead_epsilon: float = 0.1

    # ------------------------------------------------------- rewards (Sec. 7)
    # Upper: r_upper = -scale * [alpha r_veh + beta r_ped + gamma r_bike + switch_cost * changed]
    #                  - lambda_cbf * sum corr^2, with lambda_cbf = 0 by default (README Departures).
    # The weights are shares that sum to 1, as the preference-conditioned weights (drawn from a
    # Dirichlet) do; the overall size of r_upper is set by upper_reward_scale. r_veh, r_ped and
    # r_bike share one unit (seconds of delay), so with upper_delay_charge = "new" equal shares
    # charge every lost second the same whoever loses it. The same weights go into the MPC
    # teacher's paras.
    alpha: float = 1 / 3
    beta: float = 1 / 3
    gamma_bike: float = 1 / 3
    # What each 0.5 s step charges for the road users before the line (README Departures):
    # "new": only the delay they gained in that step (a stopped road user 0.5 s, a waiting
    # pedestrian 0.5 s), so every lost second is charged once and an episode's sum is the total
    # delay, the quantity the results report. "accumulated": all the delay each has built up so
    # far (n_j d_j, N_m D_m; Sec. 7.1 as written), so a second lost is charged again every step
    # until the road user crosses; its sums are far larger, so use it with
    # upper_reward_scale=0.001.
    upper_delay_charge: str = "new"
    # 0.02 puts r_upper at about 1 per option in busy traffic with "new".
    upper_reward_scale: float = 0.02         # TUNE
    upper_reward_mode: str = "integrated"    # "integrated" over the option, or "end_of_window"
    # Delay of each vehicle and cyclist before the line in r_upper and S_upper: "time_loss"
    # (SUMO getTimeLoss: counts slowing down, never resets) or "waiting" (getWaitingTime: time
    # below 0.1 m/s, reset when the road user moves; Sec. 7.1). Pedestrians always use waiting
    # time (README Departures). Each lane's cost is the sum over all its road users before the line.
    upper_delay: str = "time_loss"
    # CBF term of r_upper. 0 drops it: corr^2 measures the lower policy's own errors more than the
    # braking a phase switch demands (README Departures). 0.01 = Sec. 7.1 as written.
    lambda_cbf: float = 0.0
    # Extra cost of one phase change, like f_transit in the MPC's GAMS objective, in seconds of
    # delay ("new"). 0 (default, Sec. 7.1 as written): a change already costs the delay of
    # everyone waiting through its clearance, which grows with demand. Set it (e.g. 25 = 5 road
    # users held one more 5 s option, the GAMS's 5 vehicle-steps) only if the upper level flips
    # phases back and forth. Outside the shares alpha, beta, gamma (README Departures).
    switch_cost: float = 0.0                 # TUNE
    # Starvation charge (README Departures 10). Per car lane, the longest current wait w_j (SUMO
    # getWaitingTime of its road users before the line within control_range) costs
    # min(wait_slope * max(0, w_j - wait_grace), wait_cap) waiting road users' worth per second,
    # on top of the delay, inside the vehicle share alpha. wait_grace = 200 s: the longest red a
    # movement gets without being skipped (the other three phases of a cycle that covers every
    # movement, 0/3/4/7 here, each at max_green 60 s plus its 5-10 s clearance); below it
    # nothing changes, so normal traffic is charged its delay only. wait_cap = 30, about one full
    # 200 m lane of cars, reached at 300 s (time_to_teleport in evaluation): one starved lane then
    # adds about as much per option as the whole usual r_upper, and a total gridlock at most
    # about doubles the delay cost. wait_slope = 0: off (Sec. 7.1 as written).
    wait_grace: float = 200.0
    wait_slope: float = 0.3
    wait_cap: float = 30.0
    # Each car lane's longest current wait in S_upper (min(w_j / 300, 3)), so the policy sees a lane
    # nearing wait_grace; the lane's mean delay d_j hides one long wait among fresh arrivals.
    # False = the S_upper of before 2 Dec 2026 (the MPC warm-start recordings made then).
    upper_state_lane_wait: bool = True
    preference_conditioned: bool = False     # append (alpha, beta, gamma) to S_upper and sample them per episode
    # Lower (Guo et al. 2021 units: metres)
    w_f: float = 4.5                         # ICE fuel weight (Guo et al.)
    w_e: float = 0.15                        # EV energy weight, TUNE
    w_s: float = 1.0                         # intervention weight (Guo et al.)
    lambda_safe: float = 0.1                 # TUNE
    w_g: float = 0.05                        # window-end target weight, TUNE
    # Sec. 7.3 optional dense guide: each lower transition gets gamma_lo * Phi(s') - Phi(s), with
    # Phi = -w_g max(0, ds_ref - v tau_win)^2 (lower/reward.py goal_potential) and Phi = 0 when the
    # CAV's run ends. Potential-based, so the best policy is unchanged; False = no shaping.
    potential_shaping: bool = True
    # Pay meters driven without right-of-way at the window end, up to the reference controller's
    # own (hrl/lower/reward.py red_distance_credit). False = Sec. 7.2 as written: such meters earn
    # nothing, which pays a CAV to stop short of the reference under red (README Departures).
    red_distance_credit: bool = True
    # Standstill charge: a CAV standing still (below v_stand) without right-of-way (red, or
    # yellow it is not committed to) with more room ahead than a stopped queue needs pays
    # w_stand * dt * excess per step. Room = the bumper gap past d_0 behind its leader, or its
    # distance to the stop line past stand_line_gap (where SUMO stops a vehicle at a red, its
    # jmStoplineGap) for the first in line, whichever is smaller; excess = room - stand_tol, at
    # most stand_cap [m]. Moving CAVs pay nothing, so the eco-driving trade-off is untouched:
    # stopping in the right place on the approach costs no fuel, only stopping short costs.
    # 0 = Sec. 7.2 as written: moving up under red earns nothing and costs fuel, and the policy
    # left 3-11 m gaps behind the first car of a queue (README Departures).
    w_stand: float = 0.2                     # per m of excess room per s, TUNE
    stand_tol: float = 0.5
    stand_line_gap: float = 1.0
    stand_cap: float = 10.0
    v_stand: float = 0.1
    # Closing pay (README Departures 11): without right-of-way and slower than v_close at the start of
    # the step, the metres a CAV drives towards the packed position (d_0 behind its leader, or
    # stand_line_gap before the line, whichever is nearer) earn w_close each, at once, as a metre with
    # right-of-way does; metres past it earn nothing. The RL counterpart of the MPC's f_dist with its
    # stop-line and spacing limits: a CAV that stopped short of the queue or is creeping up is paid to
    # close it. Only below v_close, so the approach at speed stays a fuel / reference trade-off (paying
    # every metre towards a red would reward rushing to the queue). Metres paid here leave the
    # window-end red credit. 0 = off.
    w_close: float = 1.0
    v_close: float = 2.0

    # ---------------------------------------------------------- SAC (Sec. 6.3)
    gamma_lo: float = 0.975                  # per 0.5 s step
    gamma_up: float = 0.95                   # per 5 s window (SMDP: gamma_up ** (duration / window))
    lr_lower: float = 3e-4
    lr_upper: float = 3e-4
    hidden: int = 256
    tau_target: float = 0.005
    batch_lower: int = 256
    batch_upper: int = 128
    buffer_lower: int = 1_000_000
    buffer_upper: int = 100_000
    lower_update_every: int = 1              # N_lower (env steps)
    lower_updates_per: int = 1
    upper_update_every: int = 4              # N_upper (upper decisions)
    upper_updates_per: int = 2
    lower_warmup_transitions: int = 5_000
    upper_warmup_transitions: int = 500
    upper_random_episodes: int = 5           # uniform legal phases while B_upper fills
    # Entropy of the lower policy, in acceleration units (after the tanh map to [a_min, a_max]). SAC's
    # usual -dim(A) = -1 assumes actions in [-1, 1]; in m/s^2 it leaves a spread of about +-0.09 m/s^2,
    # reached within 5 episodes on 2 Dec (alpha 0.20 -> 0.01), after which a stopped CAV never tried
    # moving up. 0.5 = about +-0.4 m/s^2 (README Departures 11). Training only: evaluation acts on the mean.
    lower_target_entropy: float = 0.5
    upper_target_entropy_ratio: float = 0.5  # target = ratio * log(number of legal phases)
    checkpoint_every: int = 10

    # ------------------------------------- MPC warm start, upper level only
    # record_mpc_upper.py -> pretrain_upper_from_mpc.py -> train.py --init-upper <file>.
    # upper_init is set by --init-upper. With it: no random-phase episodes, critic-only upper
    # updates (actor frozen) for the first upper_actor_freeze_episodes, and the recorded MPC
    # transitions are put in B_upper at the start (upper_init_preload). The lower level is unchanged.
    upper_init: str = ""
    upper_init_alpha: float = 0.05           # starting alpha written by pretrain_upper_from_mpc.py
    upper_actor_freeze_episodes: int = 3
    upper_init_preload: bool = True

    def update(self, overrides: dict):
        for key, value in overrides.items():
            if key in REMOVED_FIELDS:
                raise KeyError(f"Config field {key} was removed: {REMOVED_FIELDS[key]}")
            if not hasattr(self, key):
                raise KeyError(f"Unknown config field: {key}")
            current = getattr(self, key)
            if isinstance(current, bool) and isinstance(value, str):
                value = value.lower() in ("1", "true", "yes")
            elif isinstance(current, tuple) and isinstance(value, str):
                value = tuple(float(v) for v in value.split(","))
            elif isinstance(current, (int, float)) and not isinstance(current, bool) and isinstance(value, str):
                value = type(current)(value)
            setattr(self, key, value)
        return self

    def to_dict(self):
        return asdict(self)

    def save(self, path):
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=2)


def load_config(json_path=None, set_args=()):
    cfg = HACConfig()
    if json_path:
        with open(json_path) as f:
            cfg.update(json.load(f))
    overrides = {}
    for item in set_args or ():
        key, _, value = item.partition("=")
        overrides[key.strip()] = value.strip()
    return cfg.update(overrides)

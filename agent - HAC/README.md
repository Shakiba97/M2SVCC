# agent - HAC: Phase I hierarchical RL agent

Implementation of *Phase I Methodology v3* (8 Nov 2026): an upper SAC that picks a
signal phase every 5 s and a lower SAC that commands each CAV's acceleration every
0.5 s through a phase-dependent CBF-QP filter, coupled by a world-model lane rollout
that gives each CAV a window-end target `s_ref`.

It runs on the same SUMO network (cars, pedestrians and cyclists, with two bike lanes per
approach), routes, pedestrian and cyclist models, signal program and metric code as the MPC
(`agent/mpc_agent.py`) and actuated runs, and writes results files in the same format.
The pedestrian-only version (no cyclists, one Concurrent program) is on branch
`main-pedestrian-only`.

## Network and signal set-up

The signal set-up is the one in `configs/set_parameters.py` (`ped_phasing`, `ped_subsetting`,
and the yellow, all-red, flashing don't-walk and head-start times it derives), read in
[hrl/common/scenario.py](hrl/common/scenario.py) exactly as the MPC reads it. The HAC plays
the same signal states as the repo's `apply_control_commands` does for the MPC:

| set-up | upper actions | leaving a phase | starting a phase |
|---|---|---|---|
| Exclusive | 9: the 8 vehicle phases and the all-walk phase 8 (every crossing and bike lane) | yellow 3 s; after phase 8, 20 s all-red | — |
| Concurrent permitted_right (current) / protected_right | 8 (the GAMS models fix phase 8 off) | flashing don't-walk 5 s if the phase serves a crossing, yellow 3 s, all-red 2 s | — |
| Concurrent LPI / delayed_turn | 8 | as above | 5 s pedestrian and cyclist head start if the phase serves a crossing |

Hybrid is not supported (the repo's environment cannot start it either). Every state index
is checked against the add.xml when the plan is built (`SignalPlan`), and
`tests/test_bike_setup.py` checks the timelines of all five set-ups. Checkpoints, MPC
demonstrations and warm starts record their set-up and refuse to load under another one.

## Running

Use the `HAC-M2SVCC` conda env (it has torch, traci and sumolib; GAMS is not needed).

```bash
cd "agent - HAC"
PY=~/miniconda3/envs/HAC-M2SVCC/bin/python

$PY tests/test_cbf.py                  # barrier checks, no SUMO
$PY tests/test_world_model.py          # rollout checks, no SUMO
$PY tests/test_bike_setup.py           # signal timelines of every set-up, cyclist model, state sizes
$PY tests/test_demand.py               # sampled training demand and its route file, no SUMO
$PY tests/test_reward.py               # red-meter credit and its cap; time loss, lane delay sums, new-delay charging, no SUMO

$PY stage0_world_model.py --run-name phase1 --episodes 6   # Stage 0: B_model + residuals
$PY train.py --run-name phase1                             # Phase A/B training
$PY evaluate.py --run-name phase1     # the repo's demand grid, evaluation seeds 30000-30009
$PY evaluate.py --run-name phase1 --demand sampled   # a fixed suite of 27 varied demands
$PY evaluate.py --run-name phase1 --set upper_lookahead=True   # same agent with the lookahead, -> eval_lookahead/
```

Any `HACConfig` field ([hac_config.py](hac_config.py)) can be overridden with
`--set name=value` (repeatable) or `--config file.json`. Outputs go to `runs/<run-name>/`:
`config.json`, `train_log.csv`, `wm_validation.jsonl`, `checkpoints/`, `results/` and `eval/` or `eval_lookahead/` (repo-format results
files; `evaluate.py --out` names another folder), `world_model.pt`, `b_model.pt`, `world_model_validation.json`, and `sim/` (each episode's SUMO route file and tripinfo, queue and SSM outputs; evaluations are
named `<eval folder>_<ped>_<bike>_<seed>` or `<eval folder>_sampled_<seed>`, so the files behind
every results file are kept; HAC does not touch
`environment/network_model/single_intersection.rou.xml`, which `main.py` uses).

Smoke-tested on short (120–180 s) simulations; a full 900 s episode takes several minutes
of wall time early in training (an untrained lower policy crawls).

### Training log

`train_log.csv` has one row per episode. `evaluate.py`'s `summary.csv` has the same statistics,
taken with the deterministic policy. They are logging only: nothing below changes what the agents
see, do or learn. Sums are taken in [hrl/hac_loop.py](hrl/hac_loop.py), where each quantity is
computed, and turned into rates in `HACController._episode_rates`.

- **CBF reliance.** `cbf_intervention_rate` counts any barrier correction above 1e-9 m/s², so read
  it together with the correction size. `cbf_corr_per_step` and `cbf_corr_per_intervention` are
  the mean a_raw − a* (also given per barrier: `_red`, `_green`, `_stop`), and `cbf_rate_gt01` /
  `cbf_rate_gt05` count only corrections above 0.1 / 0.5 m/s². `cbf_corr2_sum` is the Σ corr²
  that `lambda_cbf` charges the upper level. Red-barrier interventions also depend on how long the
  upper level holds CAVs at red; the green and stop barriers are the cleaner lower-level signal.
- **Safety margins of the observed state** (measured before the step's action):
  `h_green_neg_rate` is the share of CAV-steps with a leader where gap < τ_h·v + d_0 (cut-ins
  included), and `h_green_neg_depth_mean` is how far below. `red_cannot_stop_rate` is the share of
  red-active CAV-steps with d_stop < v²/2b_max. `dilemma_commits` counts the CAVs that could not
  stop at yellow onset. `hard_brake_rate` is the share of commanded a* ≤ −3 m/s²; `jerk_abs_mean`
  is computed from consecutive commanded a*.
- **Lower level.** `r_lower_per_step` is `r_lower_sum` per CAV-step (the sum grows with demand).
  `r_lower_{energy,distance,intervention,headway,goal}_sum` are the signed terms; they add up to
  `r_lower_sum`, plus `red_credit_sum` when `red_distance_credit` is on (shaping is not part of
  `r_lower_sum`). `r_lower_intervention_share` is |intervention| / Σ|terms|.
  `goal_reached_share` counts CAVs within 2 m of their window-end target with no more than 2 m of
  overshoot, and `mean_goal_overshoot` is the distance past s_ref. Like `mean_goal_shortfall`,
  both cover only CAVs still under RL control at the option's end, so with `cav_release`
  "stop_line" a CAV that crosses during the option is not counted. `a_raw_mean`, `a_raw_std` and
  `a_raw_saturation` (share with |tanh| > 0.99) cover the policy's own actions, not the
  `lower_random_steps` of the warm-up; a policy that has collapsed to full braking shows as
  `a_raw_mean` near a_min with high saturation.
- **SAC diagnostics.** `*_q_loss` and `*_pi_loss` are episode means over the updates (they used to
  be the last minibatch's value), and `*_alpha` is the value after the last update.
  `lower_q_mean` / `upper_q_mean` are the batch mean of min(Q1, Q2) for the stored actions.
  `lower_entropy` is −E[log π] of a_raw. `upper_entropy_ratio` is entropy / log(legal phases),
  the quantity alpha steers toward `upper_target_entropy_ratio`. `lower_updates` and
  `upper_updates` are the update counts.
- **Upper level.** `upper_cost_{veh,ped,bike}` are the unweighted cost integrals behind `r_upper`
  (their units follow `upper_delay_charge`). `upper_switch_penalty` and `upper_cbf_penalty` are
  the amounts subtracted from `r_upper`. `weight_*` are the episode's (α, β, γ), which vary with
  `preference_conditioned`. `decisions_policy` and `decisions_random` count how phases were
  chosen; forced choices are `masked_decisions`.
- **World model, online.** At each option's end, the prediction made at its start
  (`planner.compute_targets`) is compared with SUMO. `wm_online_{hdv,bike}_pos_rmse` and `_bias`
  give the position error (predicted − observed; > 0 means the model expected the road user
  further on) for road users still tracked. "hdv" means every SUMO-driven car, so with
  `cav_release` "stop_line" it includes CAVs past the stop line (up to L_exit), even with
  `penetration` 1. `wm_online_queue_mae` and `_bias` give the error in
  each car lane's halting count; the rollout has no arrivals, so the bias leans negative.
  Options without a CAV before the line have no rollout (`wm_pred_options` counts the scored
  ones). `wm_nonfinite_targets` counts CAVs given no target because the rollout returned a
  non-finite s_ref; a nonzero value, or nan in the `wm_online_*` and `wm_val_*` columns, means
  the world model has broken down.
- **World model, held out.** Before fine-tuning on an episode, `train.py` runs `validate()` on
  that episode's frames (test-then-train), so the check is on traffic the model has not trained
  on, under the current policy. `wm_val_*` are the key numbers, and `wm_validation.jsonl` holds
  every episode's full report. Two caveats: with `penetration` 1 (the repo default) there are no
  HDVs before the line, so the `wm_val_hdv_*` columns are nan; and queues led by CAVs are
  teacher-forced, so the discharge check then reproduces SUMO trivially.
- **Traffic.** These come from the episode's tripinfo file (`runner.trip_distribution`), because
  every training episode overwrites `tripinfo_train.xml`: `*_time_loss_p95` and `_max` per mode,
  `ped_wait_max`, and `cav_` / `hdv_` `trips`, `time_loss` and `stops` (a stop is SUMO's
  `waitingCount`). Only finished trips are counted, as in the repo's averages, so a capped,
  jammed episode leaves its worst trips out. `fuel_hdv_mg` and `power_cav_kws` are per vehicle,
  as in the results file.
- **Compute.** `upper_decision_ms_*` is the time to choose a phase plus compute the world-model
  targets, without transition storage or SAC updates. `lower_act_ms_*` is the time for the
  actor and the CBF over all CAVs in one step.

Training rows mix a different demand level, a stochastic policy, and exploration that shrinks on
its own. Average them over blocks of 27 episodes (each block covers every demand level once).
For clean learning curves, evaluate the saved checkpoints (`evaluate.py --checkpoint
runs/<run>/checkpoints/ep_XXXX.pt --out eval_epXXXX`).

### Training demand

So that the agent can handle any demand (symmetric or asymmetric, from any direction, on any
lane), every training, Stage 0 and MPC-recording episode draws its own demand
([hrl/env/demand.py](hrl/env/demand.py), `demand_source = "sampled"`) and writes it as the
episode's route file, in the repo's format:

| Mode | What is drawn per episode |
|---|---|
| Cars | the busiest approach's peak volume (`demand_veh_peak`, 100–900 veh/h); how the other approaches compare (pattern: symmetric, one axis heavy, one approach heavy, or random, down to `demand_min_share`); each approach's left and right shares (5–35 % each); the share of through cars starting on the shared right/through lane 3 (0–50 %) |
| Pedestrians | the total rate, as the repo's `poisson_gamma_pedestrian` (0.005–0.085; 12 × γ ped/s in all); the split over the four side crossings (same patterns), each crossing's two directions, and the share on the four diagonal walks (0–50 %) |
| Cyclists | the total rate, as `poisson_gamma_bike` (0.005–0.035; 11.5 × γ bikes/s in all); the split over the approaches and each approach's turning shares |
| Time | for each approach, crossing and the diagonals: flat, rising, falling or peaking over the 6 intervals of 150 s, down to 40–100 % of its peak |

The three levels are stratified: each range is split into thirds, and every 27 episodes
cover all 3 × 3 × 3 combinations once, in shuffled order. Draws are reproducible from the
episode seed, and `train_log.csv` and each results file (`_sampled(<cell>)`, `HAC demand`)
record them. `demand_source = "repo"` restores the repo's generator at the
`ped_demand_levels` × `bike_demand_levels` grid.

**Saturation cap.** The sum of the four approaches' peak volumes is capped at 3200 veh/h up to
medium pedestrian and cyclist load, falling linearly to 2400 veh/h at the top of both ranges
(`demand_veh_total_cap`); above it the other approaches are scaled down and the busiest keeps
its level (a symmetric draw is scaled down alike on every approach; 6 % of episodes). The cap comes from running the repo's actuated program in
Concurrent permitted_right under the hardest shape the sampler can produce, equal flat demand
on every approach with 20 % left and 20 % right turns (900 s, SUMO 1.26):

| per approach (total) | ped / bike γ | car delay | insertion wait | cars waiting to enter | served |
|---|---|---|---|---|---|
| 400 (1600) | 0.085 / 0.035 | 102 s | 0.3 s | none | yes |
| 600 (2400) | 0.085 / 0.035 | 134 s | 0.5 s | none | yes |
| 700 (2800) | 0.085 / 0.035 | 184–190 s | 11–14 s | up to 33–41 | no (2 seeds) |
| 800 (3200) | 0.085 / 0.035 | 168 s | 14 s | up to 39 | no |
| 800 (3200) | 0.045 / 0.02 | 129 s | 1.0 s | at most 5 | yes |
| 1000 (4000) | 0.045 / 0.02 | 174 s | 50 s | up to 130 | no |

Pedestrians and cyclists cut what the intersection can serve, because in permitted_right
they hold up the right turns, and every phase serving a crossing ends with 5 s of flashing
don't-walk. The repo's own demand (busiest approach 800 veh/h, 2400 veh/h in all at its
peak) lies inside the training range. The check was made for permitted_right only; repeat it
before training another set-up.

Evaluation uses the repo's demand at `--ped` × `--bike` × `--seeds` by default (comparable
with the MPC and actuated results); `--demand sampled` plays a fixed suite of 27 sampled
demands (one per level cell, seeds 30000 + i) to test generalisation.

### SUMO version and backend

Every run that is compared (HAC, MPC, actuated) should use **SUMO 1.26.0**, the system
install that `SUMO_HOME=/usr/share/sumo` points to. Earlier MPC/actuated outputs were made
with SUMO 1.24.0, so re-run the baselines on 1.26.0 before comparing. `sumo_version` in
[hac_config.py](hac_config.py) is the expected version; each run prints the version it got
and warns on a mismatch.

The HAC scripts run SUMO through **libsumo** by default: SUMO runs inside the Python process
instead of behind a TraCI socket, which made a training episode 3.1× faster with identical
results. libsumo has no GUI, so GUI runs use TraCI:

```bash
HAC_SUMO_BACKEND=traci $PY evaluate.py --run-name phase1 --set sumo_gui=true
```

The HAC env has `libsumo`, `traci`, `sumolib` and `sumo-data`, all 1.26.0. When upgrading these
with pip, check `$PY -c "import sumolib.net"` afterwards: replacing sumolib 1.24 deleted the new
version's files here, and `pip install --force-reinstall --no-deps <the four packages>==1.26.0` fixed it.

### MPC warm start (upper level only)

The upper SAC can start from the repo's MPC-MINLP signal policy instead of random phases.
The lower level is unchanged: random warm-up, then normal training.

```bash
# 1. Record: the MPC (slower-scale problem only) picks every phase; HAC writes the transitions.
#    SUMO drives the CAVs like the human-driven cars (--cav-driving random: the random lower level).
#    Needs GAMS: install gamsapi (matching /opt/gams) into this env first.
#    54 episodes: every (car, pedestrian, cyclist) level combination twice (27 cover each once).
$PY record_mpc_upper.py --run-name phase1 --episodes 54
# 2. Pre-train: clone the MPC's phases (actor), then fit the critic with the actor frozen.
$PY pretrain_upper_from_mpc.py --run-name phase1
# 3. Train on top of it.
$PY train.py --run-name phase1 --init-upper runs/phase1/upper_mpc_init.pt
$PY tests/test_upper_warm_start.py     # warm-start checks, no SUMO / GAMS
```

With `--init-upper`, the 5 random-phase episodes are skipped, α starts at `upper_init_alpha`
(0.05), the upper actor is frozen (critic-only updates) for the first
`upper_actor_freeze_episodes` (3), and the recorded MPC transitions are put in `B_upper` at
the start (`upper_init_preload`). Step 2 prints how often the cloned policy picks the MPC's
phase on a held-out episode, next to how often simply holding the current phase would.

The teacher also asks the MPC when the intersection has no vehicles (the start and end of an
episode). The slower-scale models used to divide `f_dist` and `f_delay` by
`sum(i, sum(j, vehicle_indi(i,j)))`, which GAMS evaluates as 1 when there is any vehicle and 0
when there is none (not the number of vehicles): a division by 1, or by 0 for an empty
intersection. The division is removed, so an empty intersection solves (by the pedestrian and
cyclist terms and the phase-change cost) and, with vehicles, the plan and objective are the same
as before (checked on 111 re-solves, Concurrent and Exclusive). The repo's MPC (`main.py`) still skips those moments and keeps the current
phase. A teacher decision falls back to holding the current phase only when a solve fails or
the MPC picks a phase the mask does not allow.

**CAVs during recording** (`--cav-driving`, saved in the demonstrations file). By default
(`sumo`) no CAV is controlled: SUMO drives them with the car following of the human-driven cars
(they share the vType `cars`), so the recorded traffic, delays and rewards are those of ordinary
driving rather than of random accelerations, and the lower level and world model are not used.
`random` lets the untrained lower level drive them through the CBF filter, as at the start of
training; files recorded before this option were made that way. A file is only appended to with
the same options.

**Pedestrian minimum green during recording.** HAC's mask holds a phase for G_p counted from
the start of its walk (item 12 below), and the teacher is only asked once the mask allows a
change. The MPC has its own rule, which starts counting at the solve where it plans "hold one
more step, then change", however long the phase has already run, so on top of HAC's mask it
would hold the phase again (5 s for one pedestrian on a 20 m Concurrent crossing). The teacher
resets the MPC's `extension_steps` before every solve, so the MPC chooses under HAC's rule only,
the rule the agent itself always has. `--mpc-ped-extension` keeps the MPC's rule; files
recorded before this option had it. The episode line reports how many holding extensions the
MPC set. In practice it rarely matters: once the mask lets the teacher be asked, the MPC mostly
plans to change at once, which sets no extension. In a 900 s Concurrent permitted-right test
(SUMO-driven CAVs) the MPC set one in 67 solves, and the recording was identical with and
without its rule; the MPC driving alone set 25 in 900 s.

## Where each part of the methodology lives

```
agent - HAC/
├── hac_config.py              all hyperparameters, grouped by section of the methodology
├── stage0_world_model.py      Stage 0 (Sec. 6.1)
├── train.py                   Phase A + B training loop (Sec. 6.2-6.3)
├── evaluate.py                deterministic evaluation, repo-format results
├── record_mpc_upper.py        MPC warm start 1/3: MPC phase decisions as upper transitions (GAMS)
├── pretrain_upper_from_mpc.py MPC warm start 2/3: behaviour cloning + critic pre-training
├── common_cli.py              command-line options shared by the scripts
├── tests/                     test_cbf.py, test_world_model.py, test_upper_warm_start.py,
│                              test_bike_setup.py, test_demand.py, test_reward.py (no SUMO)
└── hrl/
    ├── upper/                 UPPER LEVEL - signal controller
    │   ├── signal_plan.py     phase plan, A/B/C lookups (Eq. 5e-5f), clearance schedules, G_p (Eq. 6)
    │   ├── masking.py         PhaseTracker: G_p and min-green action mask (Sec. 5.3)
    │   ├── option.py          Option: one upper decision = [clearance] + [head start] + 5 s window
    │   ├── state.py           S_upper (Sec. 3.1)
    │   ├── reward.py          r_veh / r_ped / r_bike sums (Sec. 7.1)
    │   ├── sac.py             UpperSAC: discrete, masked, SMDP-discounted (Sec. 6.3)
    │   ├── decision.py        phase selection and the upper transition at each option end
    │   └── mpc_teacher.py     MPC-MINLP phase teacher for the warm start
    ├── lower/                 LOWER LEVEL - CAV controller
    │   ├── state.py           S_lower (Sec. 3.3)
    │   ├── reward.py          energy models, r_lower, red-meter credit, window-end target, potential shaping (Sec. 7.2-7.3)
    │   └── sac.py             LowerSAC: continuous, shared by all CAVs (Sec. 3.4, 6.3)
    ├── safety/
    │   └── cbf.py             CBF-QP filter: h_red + activation rule, h_green, h_stop, bounds (Sec. 5.1-5.2)
    ├── world_model/           COUPLING between the levels
    │   ├── rollout.py         LaneWorldModel: IDM, HDV residual, cyclist, CAV reference (Sec. 4.2-4.3)
    │   ├── planner.py         s_ref targets, predicted phases, upper lookahead (Sec. 4.1, 4.3, 4.5, 7.3)
    │   ├── data.py            ModelBuffer = B_model (Sec. 4.6)
    │   ├── yields.py          pedestrian yield points, one rule for the planner and residual training
    │   └── training.py        K-step unrolled loss, validation, discharge check (Sec. 4.4)
    ├── env/
    │   ├── sumo_env.py        SUMO interface (subclass of the repo's SingleIntersection)
    │   └── baseline.py        fixed-time Stage 0 baseline (networks without an actuated program)
    ├── common/                scenario.py (signal set-up from set_parameters), paths, networks (mlp),
    │                          ReplayBuffer (B_upper, B_lower), one-hot encoding
    ├── hac_loop.py            HACController.step: one SUMO step for both levels (Phase A, Sec. 6.2)
    └── runner.py              one episode, agent construction, checkpoints
```

`HACController` (hac_loop.py) combines `UpperDecisionMixin` (upper/decision.py) and
`WorldModelPlanner` (world_model/planner.py); each mixin's docstring lists the controller
attributes it uses.

## Decisions not fixed by the methodology

These are implementation choices; each is a config flag or a single place in the code.

1. **Phase changes and the 5 s window.** A change of phase needs a clearance (3–20 s, see
   [Network and signal set-up](#network-and-signal-set-up)), while Sec. 6.2 requires
   phase-pure windows. One upper action is therefore an *option* = clearance (only when
   the phase changes) + head start (LPI / delayed_turn, only when the new phase serves a
   crossing) + a 5 s phase-pure window. The upper bootstrap is discounted by
   `gamma_up ** (duration / 5 s)` (SMDP), and the window-end target is set for the end of
   the option. Because the lower level also acts during the clearance, `S_lower` gets one
   extra feature: `g_next` (ego link green in the selected phase). The clearance time left
   is not a separate feature: every option ends with the 5 s window, so it equals
   max(0, τ_win − 5 s) and `tau_win` (divided by the longest option of the set-up) already
   carries it. `g_lane` is the ego link's actual right-of-way now, which is what gates `m_t`.
   `S_lower` has 11 + (number of phases) entries: 20 for Exclusive, 19 for Concurrent.
2. **CBF γ_c, the h_stop backstop and b_max.** The methodology does not give γ_c.
   `tests/test_cbf.py` (leaders braking at up to b_max from 13 m/s): the headway barrier alone
   keeps gap ≥ d_0 at γ_c = 0.2 and 0.5 but not at 1.0 (collision), and with the h_stop backstop
   γ_c = 1.0 still ends at 1.95 m. Defaults: `gamma_c = 0.5` with the backstop on
   (`use_stop_backstop`); with the earlier b_max = 4.5 the headway barrier alone fell to 1.81 m at
   0.5. b_max = 5 m/s² (`a_min = -5`, since 1 Dec 2026) for the CAV and for the leader in h_stop,
   as the MPC's faster-scale model (a ≥ −5), `paras["min_acc"]["Car"]` and the cars vType decel.
   The red barrier reproduces Sec. 5.2: d_s = 0 overshoots by 0.156 m (= b_max dt²/8, from the
   step in which a car slower than b_max dt = 2.5 m/s stops), d_s = 0.5 stops 0.34 m short.
   Lower checkpoints trained with b_max = 4.5 now map their brake side to [−5, 0); evaluate them
   with `--set b_max=4.5 --set a_min=-4.5`.
3. **Gaps are bumper-to-bumper** everywhere (CBF, IDM, S_lower Δs); d_0 = 2 m (SUMO minGap).
   The target cap `s_lead − L_lead − d_0 − τ_h v` is the same quantity.
4. **A CAV's leader is the nearest vehicle ahead on its own path** (its lane, then the internal
   and exit lanes of its signal link). TraCI's `getLeader` can instead return a *junction foe*:
   a vehicle inside the intersection whose path crosses the CAV's. SUMO's car following treats
   such a vehicle as a leader so that the CAV yields, and stops searching there, so a real
   leader further along the path is not reported. The foe's gap is not a distance along the
   CAV's lane: TraCI clamps it to 0. One case escapes the clamp: a left-turner leaving the
   junction whose front is on the exit edge while its back is still on the first of its two
   internal lanes (the second is 3.5 m, the car 5 m). For it SUMO returns its internal code
   −1.8 × 10³⁰⁸ ("stop at the crossing point", in `MSLink.cpp` and TraCI's
   `Vehicle::getLeader`, the same in SUMO 1.16 and 1.26). The headway penalty squared that value
   into an infinite reward, and the next update turned the lower SAC into NaN for good.
   `HRLIntersection.leaders` replaces a foe, or a gap that is not a distance, by the nearest
   vehicle ahead on the CAV's path. It counts them in `train_log.csv` as `leader_junction_foes`
   and `leader_bad_gaps`. In a 120 s smoke run, 16% of lookups returned a foe. Yielding to
   crossing traffic is left to SUMO (`cav_speed_mode = 31`). As a backstop, a lower transition
   with a non-finite reward or state is dropped and counted (`nonfinite_transitions`).
   `min_gap`, `gap_below_d0_*`, the headway terms and the CBF no longer react to crossing
   vehicles, so these numbers from runs before 25 Nov 2026 are not comparable.
5. **r_ped** is read as Σ_m N_m · D_m (pedestrians waiting for crossing m × their mean wait).
   In Sec. 3.2 `q_m^p` denotes the binary crossing permission; reading it that way would make
   r_upper penalise serving pedestrians.
6. **r_upper integration.** `upper_reward_mode = "integrated"` (default) adds each step's
   cost × Δt over the option (the delay gained in the step, Departure 7); `"end_of_window"`
   uses the window-end values × duration, the literal formula.
7. **S_upper:** every road-user group enters as a count and a mean delay, the two factors
   r_upper charges for it: per car lane n_j (road users before the line) and d_j (their mean
   delay), plus q_j (halting) and v_j (mean speed); N_m, D_m per crossing served by some phase
   (all 6 for Exclusive, 4 for Concurrent); q_n, n_n, d_n per bike lane (8). Cyclists riding in
   a car lane are counted in that lane's numbers, as SUMO reports them. `t_cycle` is left out:
   phases are chosen acyclically, so no phase starts a cycle. The lookahead predicts D_m at
   option end as 0 for a crossing the phase serves and D_m + option length elsewhere, and the
   lane numbers from the world model's rows (time loss as SUMO counts it, Departure 6).
   S_upper has 95 entries for Exclusive and 90 for Concurrent; checkpoints and recorded MPC
   demonstrations made before Departure 6 do not load.
8. **CAV reference controller.** While GLOSA is active it handles the stop line, so its IDM
   term follows real leaders only (otherwise IDM's virtual stopped vehicle makes the reference
   brake to a stop, and GLOSA has no effect). A hard stop-line hold stays as a backstop: in
   red_regime a road user is held 1 cm short of the line (`STOP_HOLD`) and stands there until
   green. Every yellow is decided once, as `safety/cbf.py` `red_activation` decides it for the
   CAVs (Sec. 5.2): a road user that can stop when its yellow starts stays in red_regime until
   green, even if it comes too close to stop later (GLOSA brakes gently); one that cannot is
   let through, also into the red. Without this, a reference 20 m out at 13 m/s at a yellow
   onset crept too close, was let through, and drove on through the red: its s_ref came out
   69 m past the line.
9. **Signals are applied before control each step**, so the CBF sees the signal in force
   during the step it controls.
10. **Episode bookkeeping.** Lower transitions open at the end of the simulation are dropped
   (truncations without an observed next state). CAVs leaving the control zone are terminal.
11. **Ballistic SUMO update** (`ballistic = True`) so SUMO uses the CBF's kinematics.
    MPC/actuated comparisons should use the same setting.
12. **Pedestrian hold.** As in the repo's MPC agent, the clearance that follows a phase counts
    towards G_p: the phase is held, from the start of its walk (the head start, if any), for
    G_p − (flashing don't-walk + yellow + all-red), or G_p − 20 s for the all-walk phase, with
    G_p from the pedestrians waiting when the walk starts (Sec. 5.3's mask). Walk plus clearance
    is therefore always at least G_p. The repo's MPC gives less:
    - `extension_steps` counts the 5 s step already showing. The GAMS models fix step 1 to the
      current phase (`p.fx(l,'1') = p_init(l)`), so `signal_rule_4` forbids nothing there, and
      the phase is held one step less than computed. It rounds down (Exclusive) or to the
      nearest step (Concurrent, which also subtracts the head start).
    - For Concurrent, it measures G_p only at the solve where it first plans to end the phase,
      from the pedestrians waiting then, and holds from that solve however long the phase has run.
    Example, 1 pedestrian at c1 in Exclusive (G_p = 34.4 s): HAC 15 s walk + 20 s all-red =
    35 s, MPC 5 s + 20 s = 25 s. With 4 pedestrians at c2 in Concurrent (G_p = 24.6 s): HAC
    15 + 10 = 25 s, MPC 10 + 10 = 20 s. On this network one pedestrian at a Concurrent side
    crossing already gives an extension of 3 (permitted- and protected-right; one step held
    beyond the MPC's plan), and 17 to 21 at one crossing (depending on its length) give 4. With
    a 5 s head start (LPI, delayed-turn) it takes 17 to 21 to reach 3. Checked in GAMS:
    re-solving the same states with an extension of 3 turned 17 of 17 "change now" plans into
    holds, with 2 none.
13. **Cyclists.** r_bike = Σ_n q_n w_n over the bike lanes, weighted by γ (`gamma_bike`). In
    the world model cyclists are their own road-user type (`TYPE_BIKE`) on the bike-lane rows
    and in car lanes, with the repo's cyclist model (M2SVCC Eq. 1–2, the
    `environment/single_intersection.py` prediction) as backbone, the cyclists' acceleration,
    braking and speed limits, and their own residual (`res_bike`), trained with the HDV one.
    The repo's model has no signal response, so a red stop line or yield point also caps the
    desired speed at √(2 b_comf (gap − d_s)) (`bike_b_comf = 1.5`, TUNE); without it a cyclist
    starts braking only about 7 m before the line. Stage 0 validation reports HDV and cyclist
    errors separately.
14. **Reward weights** default to equal shares, α = β = γ = 1/3. They sum to 1, like the
    preference-conditioned weights (drawn from a Dirichlet), and `upper_reward_scale` sets the
    overall size of r_upper. The three terms are not normalised per group; they share a unit
    (seconds of delay), and with `upper_delay_charge = "new"` (Departure 7) each lost second is
    charged once, so equal weights charge every lost second the same, whether a vehicle, a
    pedestrian or a cyclist loses it (a vehicle counts once, whatever its occupancy). With
    `"accumulated"` that does not hold: a second lost is charged again every step until the
    road user crosses. The repo's MPC default
    `weight(Vehicles/Pedestrians/Bikes)` is (0.5, 0.1, 0.3), and its equal-weight runs in
    `Results/Bike-Pedestrian/` use (0.33, 0.33, 0.33). The MPC's GAMS objective scales its
    terms differently, so the same weights do not mean the same trade-off in both. With
    `preference_conditioned` all three are drawn per episode.
15. **Exclusive cyclist lane changes.** The repo's `apply_control_commands` forbids cyclists to
    change lanes on the approach and allows it inside the junction only during the all-walk
    phase. The HAC does not call `apply_control_commands`, so `bike_lane_change_control`
    applies the same rule every step.
16. **Stage 0 baseline.** The Exclusive network has no actuated program, so Stage 0 runs a
    fixed-time cycle there (phases 0, 1, …, 8 with the add.xml green durations and the
    set-up's clearances). Concurrent set-ups use the repo's actuated program, as before.
17. **h_red activation is decided once per yellow** (`red_activation` in `safety/cbf.py`, Sec. 5.2).
    A CAV that cannot stop at a yellow step (h_red < 0) is committed and let through, unless the
    red barrier already holds it. The barrier keeps d_stop ≥ 0, not h_red ≥ 0 (d_s absorbs the
    discretisation), so a CAV it brings to rest can stand within d_s of the line with h_red < 0;
    re-testing it every yellow step, as before 1 Dec 2026, committed such a CAV and released it
    into the red, uncounted by `red_light_violations`. `committed` and the held set are cleared
    once the CAV crosses or its light is green. `tests/test_cbf.py` checks both cases.
18. **CBF counters separate safety events from other clips** (since 1 Dec 2026).
    `cbf_intervention_rate` counts only steps where a barrier (h_red, h_green, h_stop) slowed the
    CAV below a_raw; `cbf_interventions_{red,green,stop}` split them by barrier. Clips by the speed
    limit (`cbf_speed_clips`) and raises by the no-reversing bound (`cbf_raise_rate`: mostly a
    stopped CAV asked to brake) are counted apart. Before, all three were one rate, about 70% in
    smoke runs. `cbf_infeasible_{red,green,stop}` count the steps where that barrier alone has no
    acceleration ≥ the lower bound; h_green after a close cut-in, and a CAV standing within d_s of a
    red line, are infeasible without any collision risk, so `cbf_infeasible_stop` is the one that
    marks a near-miss. Only the logging changed: a* and the rewards are as before. A run resumed
    from an older `train_log.csv` keeps its old columns.
19. **Residual training uses the planner's yield points** (since 1 Dec 2026). B_model frames log
    each road user's signal link, the signal state and the pedestrians waiting per crossing, and
    every training window rebuilds the yield points with the planner's rule
    (`world_model/yields.py`, shared by both). Before, training ran without yield points: an HDV
    or cyclist that stopped for pedestrians in SUMO was braking the backbone could not explain,
    and the residual (no pedestrian or turn input) learned it as an average slowdown that the
    rollout then added on top of its explicit yield stop. Now an active yield point is a virtual
    leader under green (`virt` = 1, red flag 0), so the residual corrects the rule rather than
    replacing it, and what it still absorbs is what the rule cannot see at a decision either
    (pedestrians who arrive later or finish crossing, turners already past the line). Inference
    is unchanged. A `b_model.pt` logged before has no yield data; its windows still train without
    yield points (`train.py` warns), so re-run Stage 0. Older `world_model.pt` files load, but
    their residuals were fitted without yield points.

## Departures from the methodology

1. **One HDV residual instead of T_red / T_green (Sec. 4.2).** `LaneWorldModel.res_hdv` corrects
   IDM in both signal regimes, with the `red_regime` flag as a 7th input feature. The residual's
   other inputs carry no signal state, so the flag is what lets it tell a queue under red from one
   under green. One net shares the car-following correction common to both regimes (e.g. the
   mean effect of Krauss `sigma = 1` dawdling) instead of learning it twice from half the data.
   The cyclist residual gets the same flag. World models saved with `res_red`/`res_green` no
   longer load.
2. **Lower action range [a_min, a_max] instead of [−a_max, a_max] (Sec. 3.4).** With
   `a_raw = tanh(·) · a_max` the policy cannot ask for braking harder than −3 m/s², while the
   CBF brakes to −b_max = −5. Every correction below −3 (e.g. a yellow onset 14.9–19.4 m from the
   line at 12 m/s, or a hard-braking leader) was then charged to the policy through w_s and to
   the upper level through λ_cbf Σ corr² (when λ_cbf > 0, Departure 4), although no action could
   have avoided it. The default
   `lower_action_range = "asymmetric"` scales the tanh output by b_max below 0 and by a_max
   above it, so a zero output is still zero acceleration. `"symmetric"` restores Sec. 3.4.
   The range is stored with the lower weights, so older checkpoints keep the range they were
   trained with.
3. **Meters driven without right-of-way are paid at the window end, up to the reference's
   (Sec. 7.2).** The methodology's m_t pays only meters driven with right-of-way. Every CAV
   drives the same distance in the zone, so a meter not driven under red is driven, and paid,
   after green: m_t alone pays a CAV to stop short under red, and only the quadratic window-end
   target bounds it (best lag about 10 × the discount until green, 3–9 m). With
   `red_distance_credit` (default on), the meters a CAV drives without right-of-way during an
   option are paid at the option's end, up to the meters the reference controller (IDM + GLOSA
   in the world-model rollout, `LaneWorldModel.red_distance`) drives without right-of-way in the
   same option. Holding back then pays the same meters later, and less after discounting;
   rushing past the reference loses them for good. The best place under red is the reference's,
   and GLOSA's approach is a slow one. The cap counts only the red part of an option whose light
   turns green partway, and the credit is one lump at the option's end, so driving the meters
   early in the option and waiting gains nothing. Meters driven with right-of-way are paid each
   step as before, without a cap. A CAV that enters the zone during an option has no target and
   no cap until the next one; its meters under red stay unpaid. `train_log.csv` records
   `red_credit_sum` and `red_uncredited_sum` (meters past the cap); both are counted with the
   flag off too, which reproduces Sec. 7.2.
4. **No CBF term in r_upper (Sec. 7.1): `lambda_cbf = 0`.** The term −λ_cbf Σ (a_raw − a*)² was
   meant to charge the upper level for the braking its phase switches force on the CAVs. But the
   lower policy sees the new signal in the same step and pays w_s for every correction, so a
   trained lower brakes on its own and Σ corr² goes to 0 whatever the upper level chose. What
   remains mostly measures the lower policy's errors and exploration noise, which the upper
   level cannot control, and it adds noise to r_upper. The cost of a switch is already in the
   delay terms: during the clearance nobody is served, and the integrated Σ n_j d_j Δt charges
   for it. Safety does not depend on the term; the CBF filter enforces it either way. The MPC's
   signal-level objective has no such term either (its safety is in constraints), so without it
   both controllers' signal levels trade off delay only. `--set lambda_cbf=0.01` restores
   Sec. 7.1. `corr2` is still accumulated per option.
5. **An optional cost per phase change, like the MPC's `f_transit`; off by default
   (`switch_cost = 0`, Sec. 7.1 as written).** The MPC's signal level charges
   `Wv · 5 · f_transit`, f_transit being the number of 5 s change steps in its 30 s plan: a
   fixed price per change, whatever the demand, on top of its throughput term (whose comment
   says it was added to stabilise the solve). r_upper can add `switch_cost` inside the scale
   bracket for an option that changes phase (`n_clear > 0`), and the lookahead adds it too:
   `r_upper = −scale · [α r_veh + β r_ped + γ r_bike + switch_cost · 1(change)]`. It is 0 by
   default because a change already costs the delay of everyone waiting through its clearance,
   and that cost grows with demand; a fixed fee would weigh most in light traffic, where
   switching is cheap, and least in heavy traffic. Set it only if the upper level flips phases
   back and forth. In seconds of delay, 25 is 5 road users held one more 5 s option, the
   GAMS's 5 vehicle-steps per change; it sits outside the shares α, β, γ (unlike the GAMS,
   where it is inside `Wv`), so at equal shares 25 weighs as much as about 15 road users held
   one more option. The switch part of `r_upper_sum` is
   `upper_reward_scale · switch_cost · phase_changes`.
6. **Delay is time loss, over every road user before the line (Sec. 7.1).** Sec. 7.1 charges
   q_j w_j: halting road users × their waiting time. SUMO's waiting time counts only seconds
   below 0.1 m/s and goes back to 0 whenever the road user moves, so it misses (a) delay
   without stopping: a CAV 100 m out at 13 m/s under 15 s of red creeps in at about 6.5 m/s,
   loses 7.5 s and waits 0 s, so CAV approaches looked free to hold on red, the more so the
   better the lower level learned to creep (`tests/test_reward.py`); (b) braking and speeding
   up around a stop; (c) a queue's waits, which reset each time it moves up. Also, w_j was the
   mean over every road user before the line while q_j counted only the halting ones, so
   q_j w_j was below the total wait by the share still moving. With `upper_delay = "time_loss"`
   (default) each vehicle and cyclist's delay is SUMO's time loss (`getTimeLoss`:
   Σ Δt (1 − v / v_ideal), the same number as the tripinfo `timeLoss` behind `veh_time_loss`
   and `bike_time_loss`), and each lane's cost is n_j d_j, the total over all its road users
   before the line. S_upper gets n_j per car lane and n_n per bike lane, so the critic can tell
   a platoon approaching on red from an empty lane (both had q = 0, w = 0, v = v_max). The
   world model accumulates time loss the same way, with v_ideal = `v_max` or `bike_v_max`.
   Time loss also counts slowdowns the signal does not cause (car following, Krauss
   `sigma = 1` dawdling, the start from rest at insertion); they happen under any phase and add
   noise rather than bias. Pedestrians keep their waiting time: they stand still while they
   wait. `upper_delay = "waiting"` uses SUMO's waiting time in the same sums (still over every
   road user before the line, so the count fix stays).
7. **Each step charges only the delay gained in it (Sec. 7.1): `upper_delay_charge = "new"`.**
   Sec. 7.1's q_j w_j (and n_j d_j, N_m D_m) is the delay road users have built up so far.
   Charged every step, a second lost stays in the sum, and is charged again, every step until
   the road user crosses: a car stopped 10 s at the line costs 0.5 × (0.5 + 1 + … + 10) = 52.5,
   not 10, and a second lost far upstream costs more than one lost at the line. An episode's
   r_upper is then the time integral of the delay in the system, not the total delay the
   results report, and equal weights do not charge every lost second the same. With
   `upper_delay_charge = "new"` (default) each 0.5 s step charges the delay gained in that
   step by the road users before the line: SUMO's time loss (or waiting time) now minus at the
   previous step for each vehicle and cyclist (`SUMOEnv.new_delay_rates`), and 0.5 s for each
   standing pedestrian waiting for a crossing. A stopped road user adds 0.5 s per step, one at
   half its ideal speed 0.25 s. Over an episode r_upper sums each lost second once, which is
   the time loss behind `veh_time_loss` and `bike_time_loss` (before the line) and the
   pedestrians' waiting time; the MPC's main vehicle term `f_throughput` (vehicle-steps not yet
   served) also charges every step the same. The step's delay is charged to the option in
   force during the step. The lookahead charges the delay gained along its rollout
   (`LaneWorldModel.new_delay`) and, for each crossing, its waiting pedestrians × the seconds
   before it gets the walk. The sums are much smaller (10 instead of 52.5 for that car, and
   the gap grows with the wait), so `upper_reward_scale` is 0.02 instead of 0.001. S_upper
   keeps n_j and d_j: the built-up delay tells the critic who has waited long. `"accumulated"`
   with `upper_reward_scale=0.001` restores the previous charging (add `switch_cost=500` for
   the previous phase-change cost).
8. **CAVs go back to SUMO at the stop line (Sec. 3): `cav_release = "stop_line"`.** Sec. 3
   controls a CAV until it is `L_exit` = 30 m past the line. In a 3-episode run from scratch
   (1 Dec 2026, before this change) the lower policy learned to brake to a standstill on a green
   light: at the line with an empty road, and inside the junction, where it asked for −5 m/s²
   10 m past the line. CAVs standing in the junction block the cross traffic and the
   pedestrians on the crosswalks. Every episode then ran to the 2700 s cap with 118–140
   teleports. The lower entropy temperature fell from 0.2 to 0.018 within those 3 episodes, so
   the policy had stopped exploring. Past the line the lower reward only weighs fuel against
   the last 30 m of distance: driving out scores −4 to −19, standing until a teleport about
   −25, too thin a margin for an early critic. With `"stop_line"` a CAV's lower episode ends
   when its front bumper crosses the line: its last transition is terminal, with its observed
   position and speed. SUMO then drives it with the human-driven cars' car following (same
   vType), and the world model treats it as an HDV. `L_exit` still sets how long crossed road
   users stay tracked (leaders, B_model). `"exit"` restores Sec. 3.
9. **A maximum green, and no teleports in training: `max_green = 60`, `train_time_to_teleport = -1`.**
   Sec. 5.3 masks only for the pedestrian minimum green and the minimum green. In a 15-episode
   pilot (1 Dec 2026, with item 8) the upper SAC took over from the random-phase episodes at
   episode 5 and then held the current phase in about 97% of its decisions: 6–29 phase changes
   per episode instead of 54–150, 108–134 teleports, and every episode at the 2700 s cap.
   SUMO teleports a vehicle that has waited 300 s, which removes it, and the delay it would
   still add, from r_upper, so starving an approach looked cheap. Now:
   - once the current phase has been green for `max_green` seconds (from the start of its
     green, i.e. its walk), it is masked out and the upper level must change phase
     (`PhaseTracker.maxed_out`; counted as `max_green_outs`). The repo's actuated program
     allows 45 s plus a 5 s extension; the MPC has no such cap. 0 = no cap;
   - training episodes run with `train_time_to_teleport = -1` (never), so a starved vehicle
     keeps adding delay until it is served; jammed episodes then end at run_episode's cap
     (900 + 1800 s). Evaluation, Stage 0 and the MPC recording keep `time_to_teleport = 300`,
     like the MPC and actuated results they are compared with.

   The same pilot crashed at episode 10 on a NaN r_upper (finite states) that had entered
   B_upper. A non-finite upper transition is now dropped and counted (`upper_nonfinite_rows`),
   as B_lower's are, and the first one's terms are printed.
10. **A starvation charge in r_upper, and each lane's longest wait in S_upper: `wait_grace = 200`,
    `wait_slope = 0.3`, `wait_cap = 30`, `upper_state_lane_wait = True`.** Sec. 7.1 charges every
    lost second the same, however long the road user has already waited. The 300-episode run of
    1–2 Dec 2026 (`runs/phase1`), played greedily as `evaluate.py` does, left the protected-left
    phases unserved: on the medium-pedestrian test traffic (seed 30000) left links 13 and 27
    stayed red for the first 940–965 s with 25 cars queued on link 27, and every test episode had
    teleports (1–28). Sampling the phases instead of the argmax did not fix it (link 27 still red
    for 787 s): the policy itself undervalued those phases. The MPC avoids this with `f_delay` in
    its slower-scale objective (`Wv [f_throughput + f_dist/100 + 5 f_transit + f_delay/50] + ...`),
    each vehicle's current waiting time while it is not through.

    A first version copied that ratio: every road user's waiting time / 50 per second on top of
    its delay. In a 15-episode pilot (2 Dec, `runs/pilot4_nossm`) it charged 4–5 times the delay
    cost in jammed episodes and about twice in normal ones (a 60 s red already cost 2.2 times its
    delay). An optimiser only needs the ratios between terms; the upper SAC was tuned for the old
    size of r_upper. Its exploration collapsed (entropy ratio 0.15–0.21 against 0.39–0.43 the
    night before), it held phases until `max_green` forced a change (6–21 forced changes per
    episode against 0–1), its Q-values kept falling (−142 at episode 14 against −45, level), 3 of
    episodes 11–14 still ran to the cap (0 the night before), and greedy replays of its
    checkpoints left left links red for 1900–2700 s with 30–36 teleports per test episode.

    The charge now targets starvation of a movement, not the number of waiting road users. Per
    car lane j, the longest current wait w_j (SUMO `getWaitingTime` of its road users before the
    line within `control_range`) costs `min(wait_slope · max(0, w_j − wait_grace), wait_cap)`
    waiting road users' worth per second, on top of the delay, inside the vehicle share α
    (`upper/reward.py wait_cost_rate`; `upper_cost_wait` in the log). `wait_grace` = 200 s is the
    longest red a movement gets without being skipped: phases 0, 3, 4 and 7 cover every
    movement, and the other three of them at `max_green` (60 s) plus their 5–10 s clearance add up
    to 200–210 s. Below it nothing is added, so normal traffic is charged exactly its delay, the
    reward the night run trained stably with. `wait_cap` = 30 (about one full 200 m lane of cars)
    is reached at 300 s, `time_to_teleport` in evaluation: one starved lane then adds about as
    much per option as the whole usual r_upper, and a total gridlock (all 12 lanes capped) at most
    about doubles the delay cost. S_upper had each lane's mean delay only, which hides one long
    wait among fresh arrivals, so each car lane's longest wait (min(w_j / 300, 3)) is appended; the
    world model's predicted states advance it as the waiting pedestrians: 0 for a lane the
    predicted phase serves, the option's length longer otherwise. `veh_wait_max`, the longest wait
    in the episode, shows starvation directly. `upper_lookahead` predicts the charge of each
    candidate option from those predicted lane waits. The S_upper size changes, so MPC warm-start recordings made
    before 2 Dec need `upper_state_lane_wait = False`. `wait_slope = 0` and
    `upper_state_lane_wait = False` restore Sec. 7.1.
11. **A standstill charge in the lower reward: `w_stand = 0.2`.** In the same run, the second
    car of a queue waiting at a red stood a median 3.5 m (petrol) and 2.6 m (EV) behind the
    first, against SUMO's 2.0 m, and 3–11 m in the cases seen in the GUI. Cars further back
    closed up to 2.0 m. The policy stopped short on the approach and, standing, kept asking to
    brake although the window-end target was 3–4 m ahead. Under red, moving up earns nothing
    (the red-meter credit pays the same metres the green would) and costs fuel (about 0.5 mL,
    ≈2 reward units for a petrol car, 3 m), while the window-end charge for 3 m short is only
    w_g · 3² = 0.45. Teleports of the queue head on the starved lefts added some of these gaps:
    the next car became first 8 m back and crept up alone. Now a CAV standing (below `v_stand`)
    without right-of-way pays `w_stand · dt · excess` each step, where excess is the room
    beyond what a stopped queue needs: past `d_0` behind its leader, or past `stand_line_gap`
    = 1 m (SUMO's stop position at a red) before the line, whichever is smaller, minus
    `stand_tol`, at most `stand_cap` (`lower/reward.py standstill_excess`). Moving CAVs pay
    nothing, so the trade-off between fuel and the reference while driving is untouched, and
    stopping in the right place on the approach costs no extra fuel. Raising w_g instead would
    have pulled all driving towards the reference. Logged: `r_lower_standstill_sum`, and with
    any `w_stand` the share of standing-at-red steps with room to spare (`stand_gap_share`) and
    the mean room (`mean_stand_excess`). 0 = Sec. 7.2.

    The 300-episode run with this charge (2 Dec, `runs/phase2`) still left the gaps: 90–93% of
    them were there the moment the car stopped, and standing with room the policy asked to brake in
    77–85% of the steps. Two reasons. Under red no metre is paid, so stopping short costs nearly
    nothing; the MPC instead rewards every car's progress (`f_dist`) up to the stop line and the
    spacing limit, and sends forward speeds that SUMO stops at minGap / 1 m before the line. And the
    lower policy stopped exploring: with `lower_target_entropy = −1` in acceleration units its spread
    was about ±0.09 m/s² after 5 episodes (α 0.20 → 0.01), so a stopped car never tried moving up.
    Now (2 Dec, for the next run):
    - **closing pay** `w_close = 1`: without right-of-way and below `v_close` = 2 m/s at the start of
      the step, the metres towards the packed position (d_0 behind the leader, or `stand_line_gap`
      before the line, whichever is nearer) earn 1 each at once, like a metre with right-of-way;
      metres past it earn nothing (`lower/reward.py packed_room`, `closing_metres`;
      `r_lower_closing_sum`). Only at low speed, so the approach at speed stays a fuel / reference
      trade-off (paying every metre towards a red would reward rushing to the queue). Those metres
      leave the window-end red credit, so nothing is paid twice. 0 = off;
    - **`lower_target_entropy = 0.5`** (about ±0.4 m/s²), training only.
12. **No SSM conflict device in training episodes: `train_ssm = False`.** The repo's route
    generator puts SUMO's SSM device (TTC, DRAC, PET, BR, SGAP, TGAP, PPET, MDRAC) on every
    vType, and while a jam stands it keeps every nearby pair's data in memory, inside the HAC's
    process with libsumo. Episode 9's traffic with all signals red grew SUMO from 0.2 to 19 GB in
    900 s, and stayed at 0.1 GB without the device (`runs/_analysis/ssm_memtest.py`). On 2 Dec
    2026 a jammed early training episode (episode 9 of a pilot with items 10 and 11) took the
    trainer past 52 GB: the PC froze twice, then a memory cap stopped the run. Last night's run
    had the same growth (32 GB in its first jammed episode, 49.6 GB at its peak) without
    reaching the limit. Training logs the conflict counts but learns nothing from them, so
    training route files now have the device stripped (`sumo_env.strip_ssm`), and
    `bike_veh_conflicts` / `veh_veh_conflicts` are nan in `train_log.csv` (right-turn conflicts
    are counted without the device). The vehicles drive the same either way: a re-run without
    the device matched the pilot's episodes exactly. Evaluation, Stage 0 and the MPC recording
    keep the device, so their conflict counts stay comparable with the MPC and actuated results.
    `train_ssm = True` restores it.
13. **The repo's own traffic in a third of the training episodes: `train_repo_every = 3`,
    `train_repo_veh_scale = (0.7, 1.5)`.** The phase that serves one approach's through and left
    together (phase 5 for the west approach, 2 for the south one) is right when that approach is
    busy and the opposite through is light: the repo grid's asymmetric traffic (W and S carry twice
    E and N) always is. In the 300 sampled training episodes of 2 Dec that held in only 18% (7%
    clearly): the "axis" pattern makes opposite approaches heavy together and "symmetric" favours
    the paired-through phases. The policy settled on phases 0 and 4 (about 30% of the green each)
    and gave the single-approach phases 4–5% each, and on the repo traffic left phase 5 at about
    zero probability while the west left queue held 6–13 cars and the east through was nearly
    empty. Now every third training episode (episode % 3 == 2) comes from the repo generator
    (`configs/set_parameters.py`, `volume_type`), its `low_volume_veh` / `high_volume_veh` scaled by a
    factor drawn from `train_repo_veh_scale`, at the `ped_demand_levels` × `bike_demand_levels` grid
    (`runner.episode_traffic`; such episodes log `demand_cell` "repo"). With `train_repo_rotate`
    (default) the pattern is also rotated by 0–3 approaches, drawn per episode: the repo's own
    orientation (W and S busy) only makes phases 5 and 2 pay off, never 1 and 6. In the repo
    generator the through rate is heavy on W and S and light on E and N, while the turns of W and N
    are ratio × the heavy rate and those of S and E ratio × the light one; rotation k gives each
    approach the role of the one k places before it (W → S → E → N), so every approach is the busy
    through-plus-turns one in a quarter of these episodes. Rotation 0 is the repo generator itself;
    1–3 are `demand.repo_like_demand` with the same volumes, linear ramp and turn ratio (rotation 0
    of it reproduces the generator's car rates exactly, `tests/test_demand.py`), pedestrians and
    cyclists even at the repo-equivalent totals. Training seeds stay below the evaluation block, so
    no test traffic is seen. Stage 0 and the MPC recording keep the sampled demand. 0 = sampled only.
    Replaced as the default by item 15 (`train_mix = "repo"` restores this mix).
14. **The CBF's red-light standstill margin matches SUMO's: `d_s = 1.0` (was 0.5).** With speed mode
    31 SUMO stops every car `jmStoplineGap` (1 m by default) before a red line and will not let it
    closer. With `d_s = 0.5` the CBF allowed CAVs to roll on to 0.5 m, so for cars standing at 1 m
    SUMO braked harder than the CBF's command in 3.8% of the controlled steps (`sumo_overrides_stopline`),
    which made the stop line SUMO's call, not the CBF's. With 1.0 those overrides fell to about zero in
    the first 20 episodes of the 3 Dec run. The world model's backbone uses `d_s` too, so Stage 0 is
    re-run with it. Unchanged on purpose (3 Dec): the headway barrier keeps the leader's last measured
    acceleration (`a_lead_conservative = False`; SUMO's car-following assumes a leader braking hard, so
    SUMO still has the last word in some queue discharges), and a leader stopped inside the junction on a
    diverging lane is not seen by the CBF. Each training episode logs who set the final acceleration:
    `last_word_cbf_rate` (the CBF changed the policy's acceleration and SUMO did not override it) and
    `last_word_sumo_rate` (SUMO braked more than 0.3 m/s² harder than the command).
15. **A strongly lopsided training mix of our own, and 450 training episodes: `train_mix = "skewed"`,
    `episodes = 450`.** Item 13 trained on the repo's asymmetric traffic, yet the single-approach
    phases stayed unused (3 Dec: phase 2 never, 1 and 5 under 10% of the green). By the critical lane
    flows that traffic barely rewards them: running one approach's through and left together, then the
    opposite approach's (a dual ring), needs max(L_a + T_b, T_a + L_b) of green against
    max(T_a, T_b) + max(L_a, L_b) for both throughs then both lefts (`demand.single_approach_gain`).
    That saves only 9% on the repo's W-E axis and 0% on its S-N axis, because its turns are 1/6 of
    the through rate. The saving is large only when the busy approach has a heavy left AND the
    opposite approach is quiet. `demand.skewed_demand` builds exactly that in every third training
    episode (`train_repo_every` still sets how often): one busy approach (half the episodes) or two busy
    neighbours, one per axis (W+S, S+E, E+N or N+W; volumes × `train_skew_two_scale` = 0.8 to stay
    below capacity). A busy approach has a peak through drawn from `train_skew_through` (450–750 veh/h),
    a left from `train_skew_left` (150–300 veh/h) and rights at 0.15 × the through. The other approaches
    carry `train_skew_quiet` (0.1–0.25) × a busy approach's movements. One time profile for all
    approaches keeps the skew all episode. Pedestrians and cyclists stay even over legs at the
    `ped_demand_levels` × `bike_demand_levels` grid. The single-approach phase of a busy approach then
    saves 19–40% of its axis's green; over the 150 mix episodes every approach is busy in 51–63 of them.
    The repo generator, which the results are evaluated on, is no longer in training. A check before
    training (4 such episodes): no teleports, vehicle delay 49–77 s under the actuated program. With the
    mix the 27 sampled boxes got 200 of 300 episodes (4–11 per box); 450 episodes give them 300 again
    (6–15 per box, median 11).
16. **Pedestrian demand ends at 700 s: `ped_demand_end = 700` (cars and cyclists keep 900 s).**
    Every pedestrian flow in the route file stops then (`sumo_env.cut_ped_demand`: a `personFlow` that
    ends later ends at 700 s, one that starts later is dropped), in training, Stage 0 and evaluation, for
    the HAC and the actuated program alike. Pedestrians who start before 700 s are the same as without
    the cut. Why: with pedestrians until 900 s the last of them were still crossing after the last car
    had left. On the 30 test traffics (seeds 30000–30009, Low/Med/HighPed), phase6 left a crossing red
    for the last 13 minutes of an episode while only pedestrians were waiting: 11 of its 30 runs had a
    pedestrian wait over 300 s, against 1 for actuated. Under the actuated program, the last pedestrian
    finished no later than the last car in 30/30 runs with 700 s (27/30 with 750, 21/30 with 800, 1/30
    with 900). 700 s keeps 78% of the pedestrians. Not covered by this change: in 30001 and 30008 HighPed
    the starved pedestrians started walking from 419–609 s on, while cars were still around (item 17
    covers those). The MPC's `main.py` does not apply the cut; MPC results must be re-run with the same
    pedestrian end before they are compared with HAC runs that use it. 0 = pedestrians until
    `simulation_duration` (every run before 5 Dec 2026).
17. **Pedestrian starvation charge and longest pedestrian waits in S_upper: `ped_wait_slope = 0.3`,
    `ped_wait_grace = 200`, `ped_wait_cap = 30`, `upper_state_ped_wait = True`.** This is item 10's
    charge, applied to the crossings. For each served crossing, the longest current wait W_m of the
    pedestrians waiting for it costs min(0.3 · max(0, W_m − 200), 30) waiting pedestrians' worth per
    second, on top of their delay, inside the pedestrian share β. The 200 s grace is the car lanes'
    (a crossing is served by one phase of the covering cycle 0/3/4/7 and waits through the other three),
    so normal traffic pays only its delay. Why: the delay term charges a pedestrian's 500th second like
    their 5th, so a few pedestrians can be skipped again and again. In phase6's greedy evaluation the
    tail states (no cars, pedestrians waiting since 900–1000 s) were also out of training's range:
    training's random phase choices served the crossing within about a minute (longest pedestrian wait
    in the last 150 training episodes: median 158 s, max 392 s), so the greedy policy, which gave
    phase 4 a 1–12% probability there, was never corrected. Each crossing's longest wait,
    min(W_m / 300, 3), is appended to S_upper as the car lanes' is. The mean wait D_m (unbounded)
    stays. The lookahead and the phase prediction advance and charge W_m like the car lanes' waits.
    New log columns: `upper_cost_ped_wait`, `ped_wait_max_now`. No mask rule: the user wants the policy
    to learn to serve the crossings itself (5 Dec 2026). Off (`ped_wait_slope = 0`,
    `upper_state_ped_wait = False`) for every run before 5 Dec 2026.
18. **Leader type in the world model: `wm_leader_type = True`.** Both residuals get an eighth input:
    whether the real leader is a cyclist. Before this, a car behind a cyclist and a cyclist behind a car
    looked like any other pair; the residuals saw only gap, speeds, position and signal regime. The
    cyclist backbone (the repo's cyclist model) now uses the real leader's length in its centre distance,
    gap + (L + L_lead)/2. Before, it used gap + L, a leader as long as the cyclist (the repo's model was
    written for cyclists following cyclists). So behind a 5 m car it put the cyclist 1.7 m closer than
    it is and asked for up to `bike_k` × 1.7 ≈ 1.9 m/s too little speed (test: a cyclist 3 m behind a car,
    −4.8 → −1.1 m/s² with the real length). Behind another cyclist nothing changes. Needs a new Stage 0;
    checkpoints made before 5 Dec 2026 load with `wm_leader_type = False` (7 inputs).

19. **Pedestrian arrivals in the phase prediction: `wm_ped_forecast = True`.** The phase prediction
    (windows 2..H_w, `planner._plan_sequence`) and the lookahead move the waiting pedestrians on by a
    rule (served if the option's phase gives their crossing a walk, otherwise waiting the option
    longer). Before this, only the pedestrians already at the corner counted. Now the repo's
    constant-speed forecast, which the environment makes for the MPC (`network_state["pedestrian_demand"]`:
    who reaches each crossing in each coming `delta_T` = 5 s step, from remaining sidewalk length ÷
    walking speed; `SUMOEnv.pedestrian_forecast`), adds the pedestrians expected during each predicted
    option (`planner._ped_arrivals`, each 5 s step in proportion to its overlap with the option). They
    join a crossing's count, with half the option's length as their wait, unless the option's phase
    serves the crossing. The longest wait of a crossing nobody waited at becomes half the option. The
    S_upper of the current decision is unchanged: it counts the pedestrians at the corner, as
    before. Predicted pedestrians also set the rollout's yield points in windows 2..H_w.
20. **Cyclist residual for shared lanes only: `wm_bike_residual_shared_only = True`.** Cyclists in bike
    lanes follow the physics model (the repo's cyclist model) alone, and the cyclist residual is
    trained only on cyclists in car lanes. Those are 3.7% of the cyclist steps before the line in
    the 5 Dec Stage 0 data, the cyclists a CAV can follow. Bike-lane rows never reach a CAV's target,
    because each lane is rolled out on its own. They feed only the predicted bike numbers of the phase
    prediction and the lookahead, which the physics model still provides. Check of 5 Dec (held-out
    Stage 0 episodes, position RMSE 5/10/15 s, `runs/_analysis/wm_check.py`): cyclists in car lanes
    1.6/2.8/3.5 m with the physics model alone and 1.5/2.8/3.5 m with the residual; in bike lanes
    3.6/9.9/16.3 and 3.3/8.2/13.3 m. The world model's validation and online scores now report
    `bike_shared` and `bike_lane` next to `bike` (all cyclists).

21. **Longer training: `episodes = 600`, `lower_updates_per = 2`.** In phase6 the CAV policy's queue
    behaviour was still improving late in training. Its spare room while standing without
    right-of-way fell steadily, from about 1.0 m at episode 100 to 0.22 m at episode 400 (25-episode
    median, `runs/phase6/plots/lower_training.png`). The tested delays had levelled off by about
    episode 200. So training gets 150 more episodes, with both levels learning throughout. The
    option `upper_freeze_after` (0 = off, the default) can stop the upper SAC from learning from a
    given episode on, so the CAV policy trains on a signal policy that no longer changes. It was set
    to 450 at first; on 6 Dec the user chose to keep the signal policy learning for all 600 episodes.
    The lower SAC also takes 2 gradient steps per environment step instead of 1. Each step adds one transition per controlled
    CAV (52k–135k per episode in phase6 against about 2,500 updates). Exploration stays as it was
    (`lower_target_entropy = 0.5`): in phase6 the entropy held at its target for the whole run,
    with alpha auto-tuned between about 0.09 and 0.16, so exploration never collapsed.

22. **The CAV policy as a correction on top of a reference driver: `lower_action_range = "residual"`,
    `residual_delta_max = 2.0`, `ref_restart_gap = 1.0`, `w_close = 0`, `w_stand = 0`** (defaults from
    6 Dec 2026, phase7; pilot of 5–6 Dec). a_raw = a_ref + δ, with δ = 2 · tanh(·) m/s² from the
    lower SAC. The CBF filters a_raw as before. B_lower stores δ. a_ref (`hrl/lower/reference.py`) is
    the world model's CAV reference controller applied to the measured state, as the minimum of the
    terms that apply:
    - IDM behind the real leader (free road without one; s0 = 2 m = d_0);
    - GLOSA while the CAV's link is predicted to turn green later in the plan. `planner.compute_targets`
      stores each CAV's predicted green start in `Option.green_at`;
    - otherwise, while the red barrier is active, IDM behind the stop line, placed so that the CAV
      comes to rest `d_s` before the line. As in the world model, this "wall" is off while GLOSA
      handles the line (fixed 6 Dec; the pilot's B had it on together with GLOSA);
    - start-up rule (`ref_restart_gap`): a stopped CAV does not move off for less than 1 m of room
      behind its leader or to its red stop position. Without it IDM creeps the last centimetres and
      follows every small move of the car ahead.

    Open (to decide after phase7): GLOSA plans to reach the line at speed just as it turns green,
    while the CBF's red barrier (d_stop − v²/2b_max − d_s ≥ 0) keeps a red-active CAV able to stop.
    So the CBF trims the last metres of a GLOSA approach (it must stay 3.5 m from the line at
    5 m/s, 11 m at 10 m/s). SUMO's own red-light check does the same. Options: cap GLOSA by that
    braking curve (in the world model and the reference driver), or make the red barrier aware of
    the green time already fixed in the current option.

    S_lower gets a_ref / a_max as one more input. Why: in phase6 the extra stops were sub-metre nudges
    (1.2 per car against 0.01 under actuated). 72% of them started while the standstill charge was
    running, and each closed only about 0.2 m (median gap 2.84 → 2.62 m). The gap terms (item 11:
    standstill charge, closing pay) reward how much gap is closed, never in how many moves. The
    reference driver closes a queue to the packed gap in one smooth move from the first episode, so
    it runs without those terms (`w_close = 0`, `w_stand = 0`). Pilot (`runs/_analysis/pilot7.sh`,
    `runs/pilot7_A_current` against `runs/pilot7_B_residual`, 50 episodes each from the same Stage 0
    `runs/pilot7_wm`; episode-50 models on MedPed seeds 30000–30009, `cmp/pilot7/`). Spare room while
    standing 0.10 m (A 1.18 m), CBF corrections 6.7% (12.1%), hard braking 0.2% (1.0%), fuel 64.5 (72.6).
    But stops per CAV were 2.72 (A 2.03; actuated 1.10), from IDM's creeping (1.6 sub-metre halts per
    car, median 0.19 m at 0.18 m/s). With the start-up rule switched on at test time: 2.10 stops,
    0.82 sub-metre halts per car.

23. **Cyclist demand ends at 700 s, and cyclists waiting inside the junction count:
    `bike_demand_end = 700`, `count_junction_cyclists = True`** (defaults from 7 Dec 2026, after phase7).
    - **Cyclist demand ends at 700 s.** Every cyclist flow in the route file stops then
      (`sumo_env.cut_bike_demand`), as item 16 does for pedestrians. Cars keep 900 s.
    - **Junction cyclists count.** A cyclist on the first part of a two-stage left turn is inside the
      junction, on the connection's via lane before its waiting point (`contPos`). There it waits for
      the second stage, which another link (`linkIndex2`) releases. Such a cyclist now counts in S_upper
      (q, n, d) and in r_upper's cyclist delay as a cyclist of the bike lane that owns that link
      (`SignalPlan.second_stage`, `SUMOEnv.junction_cyclists`). For example, the west approach's left
      turners wait for link 15, the south bike lane's through link, so they count in the south bike
      lane, whose phases (0 and 2) release them. The world model's rows are unchanged.

    Why: from about episode 340, phase7 had episodes that ran to the step cap, 33 of 600 against 15 of
    450 in phase6, and many were not car gridlocks. Replays of four of them (`runs/_analysis/stuck_replay.py`,
    greedy and sampled) showed 1–14 cyclists still waiting 15+ minutes after the last car had gone,
    while the signal kept cycling.
    - Some waited at bike-lane stop lines. They were in S_upper and r_upper (1/3 per standing
      cyclist per second), but at every decision the policy gave phase 0, which would have released all
      of them, 0.1–0.3% probability (`tail_probe.py`). With traffic, phase 0 is 27% of decisions; the
      empty junction with a few cyclists waiting minutes was simply never learnt.
    - The others waited inside the junction for their second stage. Before this change, nothing in
      S_upper or r_upper counted them.

    With pedestrians until the end (phase6), late pedestrians probably kept pulling the policy back to
    phases that also release these cyclists. Under the actuated program (45 runs: validation seeds
    40100–40104 and the 30 test traffics) the last cyclist finished before the last car in 45/45 runs
    for any end up to 775 s (43/45 at 800, 32/45 at 900). 700 s, as for pedestrians, leaves room for a
    slower signal: the slowest cyclist trip (a two-stage left, 252 s) still ends before the earliest
    last car (978 s).

    Smoke test with the phase7 models, which were trained without either change (`smoke23.py`). Of three
    stuck training episodes, two now end normally (at 956 s and 1072 s instead of the 2700 s cap). The
    third still keeps one south left-turner waiting inside the junction. The cyclist now counts in the
    east bike lane, but a policy trained without the count cannot use it; that needs retraining. Not
    added (the user's call): a long-wait charge for cyclists like item 17's for pedestrians. Off
    (`bike_demand_end = 0`, `count_junction_cyclists = False`) for every run before 7 Dec 2026.

24. **Per-phase demand in S_upper: `upper_state_phase_demand = True`** (7 Dec 2026, phase8). For each
    phase, five sums are appended (`hrl/upper/state.py` `phase_demand`, `phase_green_links`):
    - over the signal links the phase gives green, the cars halting before the line, the cars
      moving before the line, and the cyclists halting (with item 23's junction cyclists);
    - the pedestrians waiting at its crossings;
    - the longest current wait of its car lanes and crossings.

    Scaling: /20, /20, /10, /10, and min(W/300, 3). Links that are green in every phase (the
    cyclists' right turns) are left out. The lane-by-lane entries stay, so this adds 40 inputs for
    Concurrent. The planner's phase prediction and lookahead compute the same sums from the
    rolled-out state.

    Why: in phase7's test the signal held a phase for a trickle while long queues waited (green for
    ≤ 2 road users while ≥ 10 waited at red: 107 s per episode, against 55 s for phase6), and some
    movements waited far longer than under actuated (car lefts up to 273 s, against 132 s).
    `runs/_analysis/phaseserve2.py` and `phasetrace.py` measure this. Replaying traffic 30000 MedPed
    at 95–150 s (`qprobe.py`): the critic rated "hold east-west" only 0.3–1.9 above "switch to
    north-south", with 10 cars and 23 pedestrians waiting for north-south, while its TD error is
    about 4 (RMS). With lane-by-lane inputs, it must learn by itself which lanes and crossings each
    phase serves. The per-phase sums ("pressure"-style inputs) give it that directly. Off for every
    run before 7 Dec 2026.

25. **Stop charge for the CAV policy: `w_halt = 5`, `halt_room = 1.0`** (7 Dec 2026, phase8). A CAV
    pays w_halt once, in the step it comes to a halt, when three things hold:
    - the halt is on its own command (max(0, v + a* dt) < 0.1 m/s; a halt SUMO forced on a faster
      command is not charged);
    - it is not at the packed position: more than 1 m of room is left behind its leader (past d_0);
    - and, without right-of-way, more than 1 m is left to its red stop position (past
      `stand_line_gap`).

    A halt at the packed position is free. 5 is the pay of 5 m driven. Logged as `r_lower_halt_sum`
    and `halts_short`.

    Why: in phase7 the correction stopped cars where the reference driver would have kept rolling.
    For example, WE_16 on 30000 MedPed: at 247–249 s GLOSA asked for −0.3 m/s² to reach the line at
    green 8.5 s later. The correction added up to −1.9, and the car stopped 11.4 m short. A halt cost
    nothing. In the fuel model, braking is the cheapest action (at 1.3 m/s, braking costs 0.35 per
    step, standing 0.62, rolling 0.77). The metres driven at red are paid only at the window end, and
    stopping 2.8 m short of the target cost 0.05 · 2.8² ≈ 0.4. On the 30 test traffics, phase7 had
    1.45 stops per CAV, and 1.04 with the correction off. The user chose this option over a
    correction-size penalty, per-step red-metre pay, a time term, a lower fuel weight or a smaller
    correction range (7 Dec 2026). Off (`w_halt = 0`) for every run before 7 Dec 2026.
26. **Gap-out: `gap_out = 3`, `gap_out_dist = 40`** (8 Dec 2026, phase9). Holding the current phase is
    illegal (masked) when both of these hold:
    - its green has served no one for 3 s in a row. Served means one of: a car or cyclist within 40 m
      before the line on one of its green links; a pedestrian waiting for one of its crossings; a
      two-stage cyclist waiting inside the junction for its second stage. Links green in every phase
      are left out.
    - someone is waiting at red for a link another phase serves: a car or cyclist standing
      (v < 0.1 m/s), a pedestrian, or a junction cyclist.

    The minimum green and the pedestrian hold come first. This is the actuated controller's gap-out.
    The empty-green timer is `PhaseTracker.empty_s`, updated every step from `gap_out_state`
    (upper/masking.py). The world-model planner applies the same rule to its predicted phase
    sequence, from the rolled-out state at the option's end. Logged as `gap_outs`.

    Why: phase8, played greedily, held phases after their users had gone.
    - On test traffic 30000 MedPed, phase 1 stayed green with no car from 915 s until the 60 s max
      green (965 s), while 15 cars stood at red for phase 4. Every phase was legal at each of those
      decisions, and no pedestrian or cyclist input was non-zero.
    - The critic ranked holding first (1.61 vs 0.83 for phase 4) although holding costs about 4
      more reward units under r_upper. In the car-only end of the episode the stakes per decision
      (about 0.5) are below the critic's error (TD RMS about 3) and the entropy term (α ≈ 0.62).
    - Over the 28 test traffics, 50% of its decisions in that period held a phase serving none of
      the waiting cars. That is 126 s per episode of cars at red under a useless green, against 48 s
      for actuated.

    Off (`gap_out = 0`) for every run before 8 Dec 2026.
27. **Waiting-time priority in r_upper: `wait_priority = 60`, `upper_state_wait_sum = True`** (9 Dec 2026,
    phase10). Each second, every road user before the line on a car lane adds its built-up delay T_i
    (time loss), divided by 60, to the vehicle share, on top of the delay it gains. A standing car then
    costs 1 + T_i/60 per second: 2 at 60 s, 3 at 120 s. Summed, that is Σ_j n_j d_j / 60 (n_j road
    users before the line on lane j, d_j their mean delay, as in S_upper). S_upper gets each car
    lane's n_j d_j (min(n_j d_j / 600, 5)), the quantity charged. The lookahead's predicted r_upper
    charges the same, averaged over the option's start and end. Logged as `upper_cost_wait_prio`.

    This is the MPC's `f_delay`: the GAMS objective adds `wt_init · Σγ / 50` for each car its plan
    leaves unserved over the 35 s horizon, next to `f_throughput`'s 7, so a car that has waited 61 s
    counts double. Time loss is used instead of SUMO's waiting time, which resets each time a queue
    moves up or a CAV creeps forward.

    Why: until the 200 s starvation charge (Departure 10), r_upper charged a second of waiting the
    same for a fresh car and for one that had waited 150 s. Small queues lost to large ones however
    long they had waited.
    - On the 28 test traffics the worst left-turn red with a car waiting was 229–305 s in phase7–9,
      against 128 s for actuated.
    - In phase9, cars stood on the west left (link 27) 2.5 at a time on average (actuated 1.1).

    The user chose this over lowering `wait_grace` or the "accumulated" charge (9 Dec 2026). Off
    (`wait_priority = 0`, `upper_state_wait_sum = False`) for every run before 9 Dec 2026.

28. **A second actuated baseline: fully actuated dual-ring control of the 8 HAC phases** (11 Dec 2026,
    `hrl/env/baseline.py` `DualRingActuated`, `run_episode(program="dualring")`,
    `runs/_analysis/eval_check.py dualring ...`; tests in `tests/test_baseline.py`). An evaluation
    baseline only: training and the HAC are unchanged.

    Why: the repo's actuated program (`add_actuated_(permitted_right).xml`) runs the 4 phases 0, 3, 4, 7
    in a fixed order and never skips one. Its left phases run their 10 s minimum even when no car turns
    left, and the walk runs with every through green (20 s minimum). On light traffic it is close to a
    fixed 90 s cycle. A real fully actuated controller (NEMA dual-ring) serves only the movements that
    call, and can run all 8 HAC phases.

    Logic:
    - **Rings.** The 8 HAC phases are the 8 combinations of a dual-ring controller. The ring groups
      (NEMA phases) are read off the phases' links and checked: ring 1 = [S left, N through + W-leg
      walk] and [E left, W through + S-leg walk]; ring 2 = [N left, S through + E-leg walk] and
      [W left, E through + N-leg walk]. The left turns lead, and the two sides are split by a barrier.
    - **Calls.** A group is called by:
      - any car or cyclist in a 20 m stop-line zone of its lanes;
      - pedestrians waiting for its crossing (push button);
      - cyclists waiting inside the junction for the second stage of a left turn.

      Uncalled groups are skipped. With no call waiting elsewhere, the controller rests in green.
    - **Timing.**
      - A group ends after 3 s with no moving road user (≥ 1 m/s) in its zone, or at its 45 s maximum
        once a call waits elsewhere. A road user standing in the zone calls but does not extend.
      - Minimum green is 5 s for a left and 10 s for a through.
      - Pedestrian minimum: the HAC's and the MPC's G_p rule, per crossing.
    - **Changes.**
      - Crossing the barrier uses the HAC's own clearance: flashing don't-walk 5 s, yellow 3 s,
        all-red 2 s.
      - Within a side, a ring moving from its left to its through clears only that left (yellow 3 s,
        red 2 s). The other ring's movement and its walk stay green, as in a real dual-ring
        controller. These overlap states are not among the HAC's, so the signal is set as a state
        string.
      - `overlap=False` uses the HAC's full clearance for every change. It is used automatically for
        LPI. protected_right and delayed_turn are refused: their phases are not ring combinations.
      - `four_phase=True` (`program="dualring4"`) uses only the actuated program's 4 phases (0, 3, 4, 7):
        both lefts of a side end together, then both throughs. The logic, detection and timings are
        unchanged, so it isolates what the single-approach phases (1, 2, 5, 6) add. The left turns
        still lead (the actuated program lets them lag).

    Checks (11 Dec 2026), on 10 sampled traffics from LLL to HHH:
    - every state shown has green links compatible with one HAC phase;
    - no conflicting link turns green within 5 s of a link it conflicts with leaving green;
    - every change is either the HAC clearance or an overlap;
    - re-running the actuated and phase10 evaluations gave identical results.

    Two parts of the design were changed after these checks:
    - **Overlap.** With the HAC's full clearance for every change, the controller was no better than
      the old program.
    - **Extension by moving road users only.** At first, standing road users also extended the green.
      Right-turners waiting for pedestrians then held greens to the maximum, and heavy traffic was
      up to 2.5 times worse.

    SUMO's own NEMA controller was tried first and not used: it has no pedestrian calls and no flashing
    don't-walk, so its pedestrian clearance is 5 s against the 10 s of the HAC, the MPC and the
    actuated program.

    27 sampled cells × 10 traffics (`runs/_analysis/cells_compare.txt`; 3 outliers, see below):
    against the old program, car time loss −6%, pedestrian −7%, cyclist −4%. Most of the gain is at
    low car demand (car −19%, pedestrian −29%, cyclist −22%); at high car demand the two are about
    equal. Caveat: in heavy pedestrian and cyclist traffic it gridlocked on 1 of 270 traffics (22
    teleports, MHH) and reached 5–6 teleports on 2 HLH traffics; the actuated program had none. In
    the gridlock, left-turning cars and up to 12 cyclists waiting inside the junction for their
    second stage blocked each other, the network behaviour noted under Decisions.

29. **Preference-conditioned signal policy: `preference_conditioned = True`, `pref_sampling = "range"`,
    `pref_relabel = True`, `upper_charges_outside = True`** (11 Dec 2026, phase11). One signal policy for
    a range of weightings. The weights (α, β, γ) are S_upper's last 3 entries. Training draws them per
    episode; evaluation uses the config's `alpha`, `beta`, `gamma_bike`, so the trade-off between cars,
    pedestrians and cyclists is chosen at test time without retraining. The code for this existed
    (weights in S_upper, drawn from a Dirichlet) but no run had used it. Three changes:
    - **Useful range.** α ~ U(1/3, 0.8) (`pref_alpha_range`). The rest is split between pedestrians (u)
      and cyclists (1 − u), with u ~ U(0.2, 0.8) (`pref_split_range`). Equal shares are inside. A
      Dirichlet(1, 1, 1) spends most episodes on weightings nobody would use, such as α = 0.05.
    - **Relabelling.** Each B_upper row keeps its three weighted cost terms c and the unweighted rest
      r_fixed (`upper/reward.py upper_reward_parts`): r = −scale (w·c) + r_fixed. Every update gives
      each sampled row fresh weights from the same distribution, in s, s2 and r (`UpperSAC.update`).
      Without it each episode teaches one weighting; with it every transition teaches all of them
      (Abels et al. 2019, dynamic weights; Yang et al. 2019, envelope Q-learning). Off-policy SAC
      allows it, since the stored actions need not come from the relabelled weighting's policy.
    - **Safety charges outside the shares.** The car-lane and pedestrian starvation charges
      (Departures 10, 17) are charged at the fixed weight `upper_charge_weight = 1/3` (their weight at
      equal shares, as in phase10), not scaled by α and β, so a small share cannot switch a safety net
      off. The waiting-time priority (Departure 27) stays in the vehicle share: it is part of the car
      cost, as f_delay is in the MPC's Wv term.

    At equal shares, r_upper is the same as phase10's. phase11 = phase10 + this, trained for 900
    episodes instead of 600 (user, 11 Dec 2026). phase11w is the same run, started instead from
    phase10's selected checkpoint (`train.py --init-from`, `init_from`). The lower SAC and the world
    model load as saved. The upper networks get zero weights on the 3 new preference inputs, so the run
    starts with phase10's policy exactly (checked: identical outputs for any weights). There are no
    random-phase episodes, no random CAV actions while B_lower fills, and the policy predicts phases
    from episode 0. The replay buffers and optimisers start empty: checkpoints hold only network
    weights. Checkpoint selection and the tests use equal shares.
    Weight sweeps (`HAC_SET=alpha=…,beta=…,gamma_bike=…`) give the trade-off curve. The MPC teacher
    and recording refuse preference conditioning (set `preference_conditioned=False` for them), and
    relabelling refuses a preloaded MPC buffer (those rows have no cost terms).

30. **A third baseline: multimodal max-pressure on the HAC's phases** (12 Dec 2026, user;
    `hrl/env/baseline.py` `MaxPressure`, `run_episode(program="maxpressure")`,
    `runs/_analysis/eval_check.py maxpressure ...`; tests in `tests/test_baseline.py`). An evaluation
    baseline only: training and the HAC are unchanged.

    Why: max-pressure is the most common non-learning adaptive baseline in signal-control RL benchmarks
    (RESCO, LibSignal) and the one RL most often fails to beat (`reports/Baselines for multimodal signal
    CAV control.md`). Given the upper SAC's phases, decision points, constraints and weights, it is the
    greedy, non-learned version of the upper level, so the gap between the two is what learning adds.
    No open-source version handles pedestrians or cyclists (RESCO, LibSignal and sumoITScontrol are
    car-only; PQ-MP and Ped-MP have no public code), and each brings its own phases and timings, so it
    is written here, on the HAC's own machinery.

    Logic:
    - **Pressure, per movement (signal link).** At an isolated intersection the exits are sinks, so the
      downstream term of max-pressure (Varaiya 2013) is zero. A phase's pressure is the weighted queue
      of the movements it gives green: P_k = Σ_l G[k,l] w_l, with
      w_l = α q_car,l + γ λ_bike q_bike,l + β λ_ped N_l.
      - q_car,l, q_bike,l: halting cars and cyclists (v < 0.1 m/s) before the line whose next signal
        link is l, plus the cyclists waiting inside the junction for the second stage of a left turn,
        at their second-stage link.
      - N_l: pedestrians waiting for the crossing whose link is l.
      - G: the links each phase gives green (`phase_green_links`), without the cyclists' right turns,
        which are green in every phase and so tell the phases nothing apart. The SAC's per-phase demand
        inputs count the same way.
      - (α, β, γ): the config's `alpha`, `beta`, `gamma_bike`, the SAC's preference weights.
        `mp_lam_ped = mp_lam_bike = 1` counts a waiting person of each mode as the SAC's cost does
        (delay summed per person). λ is PQ-MP's scaling of the pedestrian queue (Liu, Gayah, Levin 2024);
        the cyclist term is our extension. No saturation-flow factor.
      - Fixed 12 Dec ~20:00: the first version counted queues per lane with SignalPlan's lane matrices.
        A bike lane holding the always-green right turn was then "served" by all 8 phases, so its
        cyclists, and the junction cyclists counted with it, never changed the choice. Its results are
        kept as `mp_*_v1` and superseded.
    - **Decisions, as the upper SAC's.** At each option boundary (after the clearance and a 5 s green
      window) the phase with the largest pressure among the legal ones of `PhaseTracker.mask` is chosen:
      minimum green, the G_p pedestrian hold, the 60 s maximum green and the gap-out. A change runs
      `plan.option_schedule` (flashing don't-walk, yellow, all-red). Ties go to the current phase, so with
      nobody waiting it rests.
    - **Guard** (Ped-MP style; Xu, Bika, Levin 2024). If a car lane, bike lane or served crossing has
      someone who has waited `mp_guard` seconds or more (SUMO waiting time), the choice is restricted to
      the legal phases serving the longest such wait. Pure queue max-pressure can leave a lone pedestrian
      or a light movement waiting while heavier queues alternate. 0 = off. Default 120 s, chosen on the
      broad validation set (54 cell + 15 repo traffics, as the checkpoints) by the checkpoint-selection
      rule (at most 1 gridlocked traffic, then the best score against the old actuated program;
      `runs/_analysis/mp_valpick.py`):

      | guard | 0 | 40 s | 80 s | 120 s | 200 s |
      |---|---|---|---|---|---|
      | gridlocked traffics (of 69) | 13 | 0 | 2 | 1 | 2 |
      | score vs old actuated, all | 0.781 | 0.921 | 0.886 | **0.840** | 0.821 |
      | … 54 cell traffics | 0.769 | 0.889 | 0.850 | 0.817 | 0.806 |
      | … 15 repo traffics | 0.826 | 1.038 | 1.015 | 0.922 | 0.872 |

      (scores on the 51 traffics no controller gridlocked; 1 = same). Without a guard max-pressure
      gridlocks. A longer guard lets light movements wait longer, which helps pedestrians and
      cyclists here but costs cars and risks gridlock. The result is sensitive to the guard (below).
      Ped-MP's best tolerance was 80 s.
    - **Config.** `eval_check.py maxpressure` loads phase11w's config (`HAC_MP_RUN` to change), so the
      gap-out, junction-cyclist counting and weights are the evaluated SAC's. Weight sweeps:
      `HAC_SET=alpha=…,beta=…,gamma_bike=…`. CAVs are driven by SUMO, as under the other baselines.

    Results (per-movement version, guard 120 s; phase11w ep_0649 as the HAC; outliers dropped for all):
    - 30 test traffics (29: max-pressure gridlocked 30003 at ped 0.04, 11 teleports), score vs the old
      actuated: dual-ring 0.982, max-pressure 0.993, HAC 0.804.
    - 262 cell traffics, score vs dual-ring: old actuated 1.144, max-pressure 1.000, HAC 0.945. Against the
      HAC, max-pressure has car time loss +23% (p95 +27%), pedestrian +2% and cyclist −1% (both not
      significant), fuel +72% (SUMO-driven cars). 3 of its 270 traffics gridlocked (≥ 5 teleports).
    - Guard sensitivity (diagnosis only, not used for any choice): with a 200 s guard the same code
      scores 0.862 on the 30 test traffics, with no gridlock. The guard that the validation rule picks
      decides whether max-pressure is about dual-ring's level or clearly better than it on heavy car
      demand.
    - The first, per-lane version (`mp_v1`, guard 200 s): test 0.879, cells 0.944 vs dual-ring
      (pedestrians −13% against the HAC). With its cyclists ignored it served crossings more.

31. **Two signal × vehicle combinations** (12 Dec 2026, user; `eval_check.py` switches,
    `runs/_analysis/factorial.sh <run> <label>`; tests in `tests/test_baseline.py`). Evaluation only.
    They separate what the signal policy and the CAV layer each contribute:
    - **Signal agent with SUMO-driven cars** (`HAC_SUMO_CAVS=1`, `run_episode(drive_cavs=False)`). The
      trained upper SAC times the signal; the CAVs are driven by SUMO with the human-driven cars' vType,
      as under the baselines. This is the switch the MPC recordings used.
    - **The old actuated program with the CAV agent** (`HAC_SIGNAL=actuated`, program `"actuated_cav"`,
      `hrl/env/baseline.py` `SumoProgramSignal`). SUMO's own actuated program times the signal, exactly as
      in the actuated baseline. `HACController` (`signal_source`) never sets it and follows its
      committed plan:
      - in a green, the green is assumed to hold for one 5 s window. The program may end it sooner
        (gap-out); the option is then replaced as soon as the change shows;
      - once a change starts, the CAVs get the rest of its clearance (fixed lengths) and the next green
        of the fixed order 0 → 3 → 4 → 7, then a window of it;
      - beyond that, the planner predicts the phase holds (`phase_prediction` "hold"). GLOSA thus gets a
        green time only once a change has started.

      This is the information the upper SAC gives its own CAVs: it commits one option ahead. The CBF
      and the CAV states see SUMO's own state string, read before each step, so a change made during a
      step reaches the CAVs 0.5 s late, as a SPaT message would; CAVs keep SUMO's red-light checks
      (speed mode 31). The program's states map to HAC states by string (two clearance states differ on
      bike links and take the nearest). The learned CAV layer was trained under the SAC's timing, so
      this runs it outside its training conditions; that is part of what it measures.

    Smoke test (phase11w ep_0649, seed 30000, 3 pedestrian levels): no red-light violations, collisions
    or teleports. Old actuated with the CAV agent: fuel 52–55 against 89–90 with SUMO cars, delays within
    a few seconds. Signal agent with SUMO cars: fuel 89–91, as the baselines.
    `factorial_watch.sh` runs both on the 30 test and 270 cell traffics for phase11wr and phase11r once
    each is selected (`factorial_<label>_test.txt`, `factorial_<label>_cells.txt`).
    Since 12 Dec ~21:45 (user: the main baselines are actuated with push button and max-pressure) the second
    combination runs on the push-button program (`HAC_SIGNAL=actuated_pb`, program `"actuated_pb_cav"`: the
    push button acts each step and `SumoProgramSignal` follows the program's `next` links and counts each
    variant as its green). Smoke test (phase11w ep_0649, seed 30000): no red-light violations, collisions or
    teleports; fuel 50–53. Checkpoint selection (`valb_pick.py`) now scores against `act_pb` and prints the
    score against max-pressure; the heatmaps and learning curves use these two baselines.

32. **The old actuated program with a pedestrian push button** (12 Dec 2026, user; program `"actuated_pb"`,
    `hrl/env/baseline.py` `push_button_program` / `ActuatedPushButton`, `runs/_analysis/eval_check.py
    actuated_pb ...`, `base_test.sh act_pb actuated_pb`; test in `tests/test_baseline.py`). An evaluation
    baseline; the original program (`"actuated"`, used in the MPC's published comparison) is unchanged.

    Why: the original program shows the walk with every through green (pedestrian recall), so a green that
    starts with nobody waiting still shows it. Measured at the start of each through green, nobody was
    waiting at either of its crosswalks in 19% of greens at ped 0.01, 6–9% at medium and high demand, and
    62% on the lowest-demand cell traffics.

    Logic. SUMO still runs the program: same detectors, gap-out, 45 s maximum, fixed order 0 → 3 → 4 → 7
    and clearances. Each run's copy of the program (`environment/` untouched) gets, per through green,
    variants with some or all of its crosswalks at don't-walk (`r`; SUMO pedestrians do not step onto a red
    crosswalk, those already on it finish):
    - every through green starts in its no-walk variant (the all-red before it has `next` = that variant);
    - at that moment, if pedestrians are waiting at its crosswalks (the repo's `pedestrian_demand_current`,
      the same calls the dual-ring uses), the controller switches to the variant with the walk on exactly
      those crosswalks. That restarts the green with the original 20 s minimum and its flashing don't-walk;
    - with nobody waiting, the green runs without a walk, from a 10 s car minimum (the program's left-turn
      minimum), straight to its yellow (no flashing don't-walk to show);
    - a pedestrian who arrives after the green started waits for the next green serving their crosswalk
      (the next cycle, by the fixed order).

    A pedestrian's walk therefore starts at most 0.5 s after the green, never for nobody. Pedestrians who
    step off late in a called walk are unchanged (all controllers have that; not addressed, user's choice).
    The signal agent, max-pressure, dual-ring and the MPC are unchanged (user, 12 Dec 2026).

33. **Validation and test sets** (13 Dec 2026, user). From the phase11wr / phase11r runs on, every
    controller is judged on two sets of sampled traffics, drawn like the training traffics
    (`sample_demand`, the 27 demand cells: car × pedestrian × cyclist, each low / medium / high):
    - **Validation:** the 54 traffics of `valb.sh` (2 per cell, seeds 60000 + 100·c + j). These
      choose the checkpoint (`valb_pick.py`: the best score against the actuated program with push
      button, at most 1 gridlocked traffic) and the max-pressure guard (`mp_valpick.py`; on these 54
      it is still 120 s).
    - **Test:** the 270 traffics of `cells_model.sh` (10 per cell, seeds 50000 + 100·c + j). These
      give the reported results and the heatmaps.

    Neither set overlaps the training seeds (0–29999). No longer used: the 15 repo validation traffics
    (seeds 40100–40104 × pedestrian rate 0.01 / 0.04 / 0.07) and the 30 repo test traffics (seeds
    30000–30009 × the same rates). Both had the repo's fixed car and cyclist volumes, with only the
    pedestrian rate changing. The CAV-correction-off check, which ran on the 30 repo test traffics,
    goes with them. `VALB_REPO=1` restores the earlier 69-traffic validation set, to reproduce picks
    made before 13 Dec. The pipeline is `runs/_analysis/run1500b.sh`, which replaced `run1500.sh`
    after phase11wr's training.

34. **Focus cells in training: `train_focus_share`, `train_focus_cells`** (13 Dec 2026, the user's
    experiment A; default 0 = off). In light, low-pedestrian traffic, phase11wr ep_0699 loses clearly
    to max-pressure. In the all-low cell (low cars, pedestrians and cyclists) pedestrian time loss is
    +42% and cyclist time loss +34%. In total person-seconds it is worse by 14% at light cars and 3% at
    medium cars.
    - **Cause found:** the policy keeps one rhythm in every cell (about 23–24 green starts per 10 min,
      walk-phase greens of 18–20 s). Max-pressure cycles faster when pedestrian demand is low.
    - **Suspected causes:**
      - light, low-pedestrian traffic is rare in training (44 of 1,500 episodes);
      - such episodes give a weak learning signal, because few people are waiting;
      - the training preference weights favour cars (α from 1/3 to 0.8).
    - **Experiment A** tests the first. With `train_focus_share = 0.5`, half of the training episodes
      are drawn per episode as sampled demand from one of the `train_focus_cells` (`"LLL,LLM,LLH"`).
      They replace that episode's usual traffic; the other episodes are unchanged.
    - **Runs:** 300 episodes from phase11wr ep_0699, with the usual mix as the control (`ft_ctrl`,
      share 0) against `ft_light`. Both are then judged on the 54 validation traffics
      (`runs/_analysis/ft_run.sh`).
35. **Safety-proof variants of the CBF: `stop_lead_worst_case`, `commit_rule`** (26 Dec 2026, user;
    default off = the behaviour of every trained model). A review of the draft safety proof
    (`docs/safety_section_fixed.tex`) found two places where the code is not covered by it.
    - **`stop_lead_worst_case = True`**: `a_stop` assumes the leader brakes at `b_max` during the
      step. Its stopping point then stays put, and the condition is `T(v, a) <= gamma_c h_stop`
      (proof Def. 3). Off, `a_stop` uses the leader's last measured acceleration. A leader that brakes
      hard right after accelerating can then push `h_stop` below 0: 0.16% of random safe states, by up
      to 0.87 m. `a_green` keeps the measured acceleration either way. The older `a_lead_conservative`
      switch is different: it also changes `a_green`, and a stopped leader is predicted to roll
      back 0.6 m.
    - **`commit_rule = "stop_point"`**: at yellow a CAV is committed only if it cannot stop before the
      line at all. That is decided by its actuated stopping point: braking at `max(-b_max, -v/dt)`,
      because CAVs are commanded by speed (`floor_stop_distance`). The default `"h_red"` commits a CAV
      that cannot stop `d_s` before the line. Such a CAV is not guaranteed to cross before red (proof
      Remark 5). A 0 m margin would not do either: a held CAV could still roll up to 0.156 m past
      the line.
    - **New episode stats** (`PROOF_COUNTS`, stats only):
      - `dilemma_commits_marginal`: commits whose actuated stopping point was before the line.
      - `committed_red_crossings`: committed CAVs crossing during red. `red_light_violations` does not
        count committed CAVs.
      - `h_stop_below_eps_same_leader` / `_new_leader`: observed `h_stop < -b_max dt^2/8`.
      - `held_h0_below_bound`: held CAVs with `d_stop - v^2/2b_max < d_s - b_max dt^2/8` (the bound under
        `"h_red"`; `"stop_point"` holds such CAVs on purpose).
      - `held_cannot_stop`: held CAVs whose actuated stopping point is past the line (either rule).
    - **Tests:** `tests/test_cbf.py` (floor stopping distance, commit rule, worst-case leader).

Episodes log the phase prediction's accuracy (`phase_pred2_acc`, `phase_pred3_acc`: the phase
predicted for the next window and the one after it, against the phase then chosen, with
`phase_hold*_acc` for simply holding the current phase), and `ped_pred_mae` / `ped_pred_bias` (the
pedestrians predicted to wait at each served crossing at the next decision, against those then waiting).

Items 16–27 and 29 are new fields or new defaults. A saved run config without them (every run before 5 Dec 2026; for items 23–25, before 7 Dec; for item 26, before 8 Dec; for item 27, before 9 Dec; for item 29, before 11 Dec) loads with
the values that reproduce it (`hac_config.LEGACY_DEFAULTS`: all off), so old checkpoints
evaluate as trained. A phase6 test episode replayed with the new code matched its stored results
exactly. Partial override files (`--config`, fewer than half the fields) get the current defaults.

## Known limitations

- **Conflict counts in results files written before 30 Nov 2026** (MPC, actuated and HAC) counted each car–bike pair about twice and put most of the others in the car–car count (a precedence slip in `get_number_of_conflicts`, fixed on 30 Nov 2026). Each pair of road users now counts once, in its group (bike–bike and car–bike: minimum TTC ≤ 1.5 s; car–car: ≤ 1 s). Old MPC files cannot be recounted: every run overwrote the same SSM file. Old HAC evaluations kept one SSM file per seed (`eval_<seed>`), the last pedestrian and cyclist level's.
- **Stored MPC results made before the last-link fix.** `MpcAgent.extract_signal_info` used to
  read `signal_state[:-1]`, so `ped_phase_map` missed link 33 (crossing c5) in the Exclusive,
  permitted_right and LPI networks. Phase 1 (whose only crossing is c5) was treated as serving
  no crossing: no flashing don't-walk when it ended and no head start when it started. c5 was
  also left out of the G_p of phase 0 and of the all-walk phase. It now reads every link, as
  the HAC does. The `multi_scale` files of those three set-ups in `Results/Bike-Pedestrian/`
  (13 Exclusive, 45 permitted_right, 49 LPI) were made before the fix; re-run them before
  comparing them with the HAC. The actuated files, delayed_turn and protected_right are not
  affected.
- **Cyclist signals have no yellow.** In every bike add.xml the bike links go straight from
  green to red (and the right-turn bike links are a permanent permitted `g`).
  `SignalPlan.links_without_yellow` lists them. In protected_right, link 21 shows yellow after
  phase 5 although it is red in phase 5 (`SignalPlan.yellow_after_red`, warned at start-up). The
  HAC plays these states as given, like the MPC.
- **All-red label in results files.** The HAC plays the first all-red state (index 17). The
  repo's environment uses `paras["all_red_index"]`, the last all-red state of the add.xml (26 or 35
  in some Concurrent set-ups). The signal shown is the same, but the "average phase lengths" lines
  of HAC and MPC results files may list the all-red under different indices.
- **Turning cars do not yield to cyclists in the rollout.** Only pedestrian yield points are
  modelled; SUMO's right-of-way handles the car–cyclist conflicts.
- **No HDVs at the default penetration (1.0).** Stage 0 trains the HDV residuals on SUMO-driven
  vehicles from the baseline (all vehicles are SUMO-driven there). Phase A fine-tuning only
  adds HDV data when `penetration < 1` in `configs/set_parameters.py`; cyclist data comes from
  every episode.
- **SUMO safety stays on** (`cav_speed_mode = 31`). In smoke runs SUMO decelerated harder than
  the command on about 1–5% of lower steps. About half of those are at a red stop line,
  because SUMO stops 1.0 m short of the line and the CBF allows d_s = 0.5 m. The rest are
  junction yielding (not modelled by the CBF) and car following. Use `cav_speed_mode = 0` to
  test the CBF alone. Nothing then yields to crossing traffic, because the CBF has no
  junction-conflict barrier and crossing vehicles are not leaders (Decision 4).
- **Teleports** (SUMO default `time-to-teleport` 300 s) move starving vehicles across the
  junction and hide starvation in the delay metrics. They are counted (`teleports`) and
  excluded from `red_light_violations`. Use `--set time_to_teleport=-1` to disable.
- **Pedestrian yield in the rollout** is approximate: a virtual stop at the first internal
  segment of a permitted turn while the conflicting crossing is green and had waiting
  pedestrians at the decision. Residual training applies the same rule (Decision 19).
- **Weights and scales marked TUNE** in `hac_config.py` (w_e, λ_safe, w_g, `switch_cost`, the upper
  reward scale, γ_c) need the sweeps described in Sec. 7.2.
- **Throughput.** Every vehicle is queried through individual TraCI calls; TraCI
  subscriptions would speed training up if wall time becomes a constraint.

## Comparing with the MPC and actuated results

Results files are named like the repo's bike-network results,
`hrl_penetration(1)_EVratio(0.5)_<ped_phasing>_<ped_subsetting>_<symmetry>_(α, β, γ)_<Ped>_seed(N).txt`
(a cyclist rate other than set_parameters' adds `_<Bike>` before the seed), and contain the
same lines as the repo's results (cyclist waiting time, time loss and queue, cyclist–vehicle
and vehicle–vehicle conflicts from SUMO's SSM output), plus `HAC …` lines with the safety
counts, the signal set-up and the cyclist rate. The bike-network MPC / actuated results are
in `Results/Bike-Pedestrian/`.

**Car–pedestrian conflicts: two counts (12 Dec 2026).** `rt_conflicts` is the repo's own count
(`SingleIntersection.get_state_cur_intersection`, called every step as `main.py` does): a
right-turning car inside the junction and a pedestrian on a crossing closer than 5 m with
distance / max(1, v_car + v_ped) < 2 s, each pair once. A car standing at the crossing while
pedestrians pass therefore counts one conflict per pedestrian walking by within about 2.6 m. In
18 heavy-car scenario traffics, 51–58% of the repo's pairs had the car below 0.5 m/s for every
controller (HAC, dual-ring, actuated). `rt_conflicts_moving` (stats and `train_log.csv`) applies
the same rule but counts a pair only while the car moves at ≥ `conflict_min_car_speed` (2 m/s),
in `HRLIntersection.count_moving_conflicts` (`environment/` is unchanged; the repo's count is
identical with and without it, checked on a full episode). It is an evaluation metric only. The
HAC's own baseline runs (`run_episode` with program `actuated` / `dualring`) have it; results
from the repo's `main.py` (MPC, actuated) do not: comparing with them needs the same counter
attached to those runs.

A seed sets both the SUMO seed (pedestrian and cyclist arrivals, which are SUMO flows) and
the route generator's `random_seed` (vehicle arrivals), as the repo's `main.py --seed` does, so
`seed(N)` means the same vehicles, cyclists and pedestrians as the MPC or actuated run with
`--seed N`. Each use has its own block of seeds ([hrl/runner.py](hrl/runner.py)):

| Use | Seeds |
|---|---|
| training (`train.py`) | base_seed + episode |
| Stage 0 (`stage0_world_model.py`) | 10000 + base_seed + episode |
| MPC recording (`record_mpc_upper.py`) | 20000 + base_seed + episode |
| evaluation (`evaluate.py`) | 30000–30009, whatever base_seed is |

So the agent is never evaluated on traffic it was trained on, and every run is evaluated on
the same traffic. The agents' own random numbers (network weights, SAC sampling, the random
phases and warm-up actions) come from `agent_seed` (default 0), which every script applies at
start-up (`common_cli.seed_agents`): the same `agent_seed` and settings repeat a run, and
another `agent_seed` gives another training run on the same traffic. The repo's route
generator reseeds Python's `random` with the traffic seed every episode, so the HAC code draws
only from NumPy and torch (the lookahead's ε draw and the world-model minibatches included). Small differences can
remain from torch's multi-threaded arithmetic. Run the MPC and actuated baselines with the evaluation seeds
(`main.py --seed 30000` … `30009`). The seeds of the files now in `Results/Bike-Pedestrian/`
(600 … 4000) are not among them. Each run writes its own route file under `runs/<run>/sim/`,
generated the same way `main.py` generates `environment/network_model/single_intersection.rou.xml`.

Outside this folder the HAC needs three small additions to the repo's environment, all
backward compatible: `SingleIntersection(paras, route_file=None)`,
`generate_routes_for_single_intersection(file_name=None)`, and a `close_sumo_simulation` that
stops only its own SUMO process.

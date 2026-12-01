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
`config.json`, `train_log.csv`, `checkpoints/`, `results/` and `eval/` or `eval_lookahead/` (repo-format results
files; `evaluate.py --out` names another folder), `world_model.pt`, `b_model.pt`, `world_model_validation.json`, and `sim/` (each episode's SUMO route file and tripinfo, queue and SSM outputs; evaluations are
named `<eval folder>_<ped>_<bike>_<seed>` or `<eval folder>_sampled_<seed>`, so the files behind
every results file are kept; HAC does not touch
`environment/network_model/single_intersection.rou.xml`, which `main.py` uses).

Smoke-tested on short (120–180 s) simulations; a full 900 s episode takes several minutes
of wall time early in training (an untrained lower policy crawls).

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
  pedestrians at the decision.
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

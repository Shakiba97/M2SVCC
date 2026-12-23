# Add multimodal max-pressure, then close the factorial

Your three baselines already go beyond what almost every multimodal RL paper or joint signal–CAV paper reports. The job is therefore to close three specific holes, not to add more named methods.

1. **Multimodal max-pressure.** This is the most important addition. It uses the same 8 phases, clearances and car/pedestrian/cyclist weights as the upper SAC. Max-pressure is the most common non-learning adaptive baseline in the SUMO benchmarks, and it is the one RL most often fails to beat. At an isolated intersection it reduces to a weighted longest-queue rule that needs no training. That makes it the cleanest test of whether learning adds anything over a principled greedy rule.
2. **The signal-by-vehicle factorial.** Every learned joint controller reports it (CoTV, Busch et al., the 2025 hierarchical SAC). You are missing three of its cells:
   - signal-only RL with SUMO-driven CAVs;
   - the learned residual layer under the dual-ring signal;
   - your reference driver (IDM + stop line + GLOSA, CBF-filtered, no residual) under the dual-ring signal. This is the classical GLOSA-plus-actuated reference.
3. **Fixed-weight specialists.** The contribution is preference-conditioned, so it needs fixed-weight specialists (phase10 is already one) and a car-only-reward variant. Compare trade-off curves with trade-off curves, using hypervolume and dominance counts, and give every tunable baseline its own curve.

Beyond these three:

- **Cheap anchor:** a per-cell tuned fixed-time plan. Nearly every multimodal paper includes one.
- **Worth adding as budget allows:** a re-implemented IDQN, CBF and world-model ablations, and delay-based, recall and LPI variants of the actuated controllers.
- **Not worth the effort:** emulating SCOOT, SCATS or SURTRAC; porting CityFlow-only or network RL methods (CoLight, FMA2C, Advanced-MPLight); LLM controllers; published pedestrian-RL agents; CoTV.

The protocol matters as much as the baseline list:

- paired traffic seeds;
- at least three training seeds per learned arm;
- final-policy results, not best-episode results;
- paired non-parametric tests with multiple-comparison correction;
- a separately reported gridlock count, so the symmetric outlier rule cannot hide one controller's failures.

## Your three baselines already beat the field's norm, but leave three holes

The baseline sets reviewers expect differ by venue. Machine-learning benchmarks use a short non-learning list:

- RESCO ships fixed-time, max-pressure and a greedy queue rule, alongside IDQN, IPPO, MPLight and FMA2C ([RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf)).
- LibSignal ships FixedTime, SOTL and MaxPressure ([LibSignal](https://arxiv.org/abs/2211.10649)).

Transportation venues expect four controllers: fixed-time (often Webster), actuated, max-pressure, and an optimisation-based adaptive method. CAVLight (TR-C 2024) used exactly that set ([CAVLight](https://www.sciencedirect.com/science/article/abs/pii/S0968090X24003814)).

The recurring complaint is weak comparators:

- Meess et al. note that deep RL is rarely compared against actuated control "carefully designed and calibrated by traffic engineers" ([Meess et al. 2024](https://www.tandfonline.com/doi/full/10.1080/17477778.2024.2364715)).
- A systematic review found that **17% of studies compared only against fixed-time or random policies** ([systematic review](https://pdfs.semanticscholar.org/5b4d/29684b11fce687fcaab13cf976bf502f837c.pdf)).
- A 2026 robustness study says RL is benchmarked "primarily against fixed-time signal control, rather than ASC" ([arXiv 2603.15283](https://arxiv.org/pdf/2603.15283)).

Your niche sets an even lower bar. Only **2 of 44** reviewed multi-agent signal-control papers put pedestrians in the reward ([Zhang et al. 2026](https://arxiv.org/html/2602.02959)). The pedestrian-aware single-intersection papers mostly compare against fixed-time or Webster plus generic DQN variants:

- Han et al. used no actuated baseline ([Han et al. 2022](https://www.mdpi.com/2079-9292/11/21/3519)).
- Cederle et al. used only a Webster plan ([Cederle et al. 2026](https://arxiv.org/html/2605.10170v1)).
- Cao et al. used Webster, DQN and DDQN ([Cao et al. 2025](https://pmc.ncbi.nlm.nih.gov/articles/PMC12143511/)).

The one SUMO paper that faced SUMO's actuated controller, PedSLight, cut a conflict cost but **lost about 18% in car travel time** at low-to-medium demand: 98.51 s against 83.80 s ([PedSLight](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)).

Joint signal–vehicle work is similar. A review notes that "most studies compare only against basic models", partly because reproducing others' work is hard ([Wu & Qu 2022](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)). Liu et al. note that ignoring pedestrians and cyclists "challenges the realistic applications" of cooperative controllers ([Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)).

This research found no paper that combines pedestrians, cyclists with two-stage lefts, 100% CAVs with vehicle-level control, and preference-conditioned RL. There is no published baseline set to copy, so a defensible one has to be assembled.

Each existing baseline already has a clear role:

- **(b) Dual-ring 8-phase controller.** With phase skipping, gap-out, max-out and pedestrian and cyclist calls, it is exactly the engineered actuated baseline that Meess et al. say is missing.
  - It also fixes an asymmetry in your group's 2025 USDOT report, where the actuated comparator ran 4 main phases while the optimiser ran 8 ([Ban, Kitali, Naderian 2025](https://rosap.ntl.bts.gov/view/dot/86515/dot_86515_DS1.pdf)).
  - Present it as the main state-of-practice comparator, and report every parameter: 5 s left and 10 s through minimum greens, the 3 s gap, the 45 s maximum, the 20 m call zones, the G_p pedestrian rule and the overlap clearances.
- **(a) SUMO's fixed-order 4-phase program.** This is the weaker, secondary reference.
- **(c) MILP MPC.** It belongs to two families:
  - the rolling-horizon optimisation family, represented in practice by SURTRAC, which replans a delay-minimising schedule every few seconds ([Xie et al. 2012](https://www.cmu.edu/traffic21/pdfs/schedule-driven-intersection-control.pdf));
  - the joint signal–trajectory MILP family of Yu et al. 2018 and Liu et al. 2022 ([Yu et al. 2018](https://econpapers.repec.org/RePEc:eee:transb:v:112:y:2018:i:c:p:89-112); [Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)).

  Describing it this way answers the "no adaptive baseline" objection without emulating any proprietary system.

The set lacks three things:

- a max-pressure controller;
- the empty cells of the signal-by-vehicle decomposition;
- any baseline for the preference conditioning itself.

A tuned fixed-time anchor is a fourth, smaller gap.

## Classical baselines: one rule to add, one anchor to tune

### Max-pressure reduces to a weighted queue rule here, and RL often fails to beat it

Max-pressure gets first priority because it is both standard and hard to beat. It appears in the baseline lists of RESCO, LibSignal, LLMLight and Advanced-XLight. LibSignal's authors conclude that it "can achieve consistent satisfactory performance though it is not the best" ([LibSignal](https://arxiv.org/html/2211.10649v2)). On LibSignal's single SUMO intersection (Cologne1x1), it reached **56.9 s average travel time, against 50.0 s for IDQN and 54.5 s for PressLight**, within 14% of the best RL ([LibSignal](https://arxiv.org/abs/2211.10649)).

Under distribution shift, max-pressure does better than RL:

- Across a family of intersection MDPs built on RESCO, fixed-time and max-pressure reportedly "perform significantly better than all the four DRL controllers" ([Jayawardana et al. 2022](https://arxiv.org/pdf/2210.08607); quoted from a search snippet of the PDF).
- An incident study found IDQN 5.62% better than max-pressure under matched conditions, but **57.41% and 23.2% worse** once incidents appeared ([arXiv 2506.13836](https://arxiv.org/pdf/2506.13836)).
- One RL methodology study matched the best static and actuated controllers but could not beat max-pressure ([arXiv 2101.09614](https://arxiv.org/pdf/2101.09614)).

At an isolated intersection the exits are sinks. The downstream term drops out, and max-pressure becomes "serve the phase with the largest weighted queue" ([Liu & Gayah, TD-MP](https://par.nsf.gov/servlets/purl/10403492)). RESCO's Greedy controller (maximal queue plus approaching count) is the same rule, so one well-specified max-pressure covers both.

With 100% CAVs you observe every vehicle's delay exactly. A delay-based pressure, in the D-MP or TD-MP style, therefore matches the information the upper SAC sees. It also reduces the starvation that plain queue pressure shows under unbalanced flows ([Liu & Gayah](https://par.nsf.gov/servlets/purl/10403492)).

This is where its scientific value lies. Give it the same phases, constraints, sensing and weights as the RL, and max-pressure is the greedy, non-learned version of your upper level. The gap between the two is what learning buys.

A vehicle-only max-pressure would make pedestrian and cyclist delay look artificially bad, and reviewers would dismiss it as unfair. Peer-reviewed multimodal versions exist to build on:

- **Ped-MP** keeps the vehicle objective and forces a crosswalk on after a tolerance time, with a maximum-stability proof ([Xu, Bika, Levin 2024](https://ascelibrary.com/doi/10.1061/JTEPBS.TEENG-7956)). The 2026 max-pressure review notes that it cannot represent permissive right turns ([MP review](https://arxiv.org/html/2611.04029)).
- **PQ-MP** adds a λ-scaled pedestrian-queue term (0 < λ < 1). It also **reduces right-turn saturation flow while conflicting crosswalk queues clear**, which is the structure of your permitted right turns across concurrent crosswalks. In a 10-seed SUMO grid it saved 114 h of person delay at 400 veh/h per entry, and 20 h at 700, compared with Ped-MP. The rule-based version kept lower vehicle delay above 600 veh/h ([Liu, Gayah, Levin 2024](https://arxiv.org/html/2406.19305v1)).
- **Cyclists.** The review describes a non-motorised-vehicle max-pressure that weights bicycles by a conversion factor of 0.22. It drops the bicycle term when the motor-vehicle queuing ratio exceeds 0.85. The review calls a unified person-based multimodal pressure an open question ([MP review](https://arxiv.org/html/2611.04029)).

No published max-pressure handles bike lanes with two-stage left turns. Your bicycle term is therefore your own extension and should be labelled as one. Done carefully, it is a small methodological contribution in its own right.

The design should mirror the upper SAC in every respect except learning:

- **Action set and constraints.** The 8 phases, re-evaluated at the SAC's decision interval once minimum green has expired. Use the same flashing don't-walk, yellow, all-red, G_p pedestrian minimum and 60 s maximum green as the HAC mask.
- **Phase pressure.** The sum of three terms:
  - α × the summed accumulated delay of cars on the movements the phase serves;
  - β·λ_ped × the pedestrians waiting at the crossings it serves;
  - γ·λ_bike × the cyclists queued on its bike lanes, counting two-stage-left cyclists waiting inside the junction.
- **Guards.** Ped-MP-style maximum-wait guards force service of any crossing, bike movement or car lane that has waited past a threshold. They play the role of your starvation charges.
- **Weights.** (α, β, γ) is the same preference vector the upper SAC takes. Evaluating the controller on your weight grid gives it its own trade-off front with no training.

In code, `DualRingActuated` in `hrl/env/baseline.py` already provides the call zones, ring–barrier compatibility, clearance sequencing and state-string signalling. The new controller is mostly a pressure function and a selection rule, roughly 150–250 lines of TraCI. sumoITScontrol's flexible max-pressure state machine is a reference implementation: minimum green, re-check interval, maximum green and random tie-breaks ([sumoITScontrol](https://arxiv.org/html/2604.23240v1)).

A cyclic variant, which keeps the ring order and only skips phases, is optional. Levin et al. found it "slightly worse" than acyclic max-pressure but "more palatable for implementation" ([Levin et al. 2020](https://experts.umn.edu/en/publications/max-pressure-signal-control-with-cyclical-phase-structure/)).

How this controller will do is open. This research found no published head-to-head of max-pressure against a tuned NEMA controller at an isolated intersection with pedestrians. A greedy rule could also reproduce the blocking between left-turning cars and two-stage cyclists that gridlocked the dual-ring controller on 1 of 270 traffics.

Either outcome helps the paper:

- If multimodal max-pressure falls well short of the HAC's signal level, learning is justified.
- If it comes close, the paper's weight shifts to the vehicle layer and the preference conditioning. It is far better to learn that before a reviewer does.

### A tuned fixed-time anchor and cheap actuated variants round out the set

Fixed-time control is the most common baseline in RL signal papers, and it is usually a strawman:

- RESCO uses each scenario's shipped plan ([RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf)).
- LibSignal defaults to 30 s phases. On the CityFlow1x1 network run in SUMO, that plan gave **270.70 s average travel time, against 137.93 s for max-pressure and 91.72 s for IDQN** ([LibSignal](https://arxiv.org/html/2211.10649v2)).

Tuning changes the rankings. PedSLight swept its fixed split, and the best splits beat the RL controller on combined cost at low-to-medium demand ([PedSLight](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)). This is why Genders and Razavi tune every classical controller before comparing ([Genders & Razavi](https://arxiv.org/abs/1909.00395)). The sumoITScontrol authors take the opposite view and drop fixed-time entirely, because it has no feedback ([sumoITScontrol](https://arxiv.org/html/2604.23240v1)).

The resolution is to include fixed-time as an anchor, not as a competitor. It costs little, and nearly every multimodal RL paper reports it (Han, Cederle, Cao and Zhang et al. all do). Readers use it to compare magnitudes across papers.

Tuning it fairly in SUMO takes a small detour:

- SUMO's `tlsCycleAdaptation.py` applies Webster's formula, but it reads only `<vehicle>` routes, not `<flow>` definitions ([SUMO tls tools](https://sumo.dlr.de/docs/Tools/tls.html)). Your pedestrians and cyclists arrive as SUMO flows.
- A simpler route is a per-cell grid search over cycle length and splits on validation traffic, evaluated on test seeds 30000–30009. This removes the strawman objection outright. IntersectionZoo selects its fixed-time plans by exhaustive search in the same way ([IntersectionZoo](https://arxiv.org/html/2410.15221v1)).
- Each phase's minimum green should be at least the walk plus clearance of the crossing it serves, and at least the bike minimum. Use the same clearance intervals as (b).

The existing `CyclicBaseline` in `hrl/env/baseline.py` already runs a fixed cycle. It needs two additions:

- per-cell cycle and split parameters;
- the option of the 4-phase sequence 0, 3, 4, 7, because running protected lefts every cycle wastes green when left demand is light.

Budget half a day of code. The search is the main cost: 5 cycle lengths × 3 split rules × 27 cells × 3 validation traffics is about 1,200 runs. Tuning per car-demand level instead of per cell cuts this ninefold.

Three variants of the actuated controllers are nearly free, and each answers a specific objection:

- **`delay_based` actuation.** SUMO's `delay_based` program extends green on accumulated time loss measured by lane-area detectors, not on loop gaps ([SUMO traffic lights](https://sumo.dlr.de/docs/Simulation/Traffic_Lights.html)). Its originators designed it for probe-vehicle and vehicle-infrastructure data ([Oertel & Wagner 2011](https://trid.trb.org/View/1092084)). A copy of (a)'s additional file with `type="delay_based"` is the connected-vehicle-era analogue of your information set.
- **Pedestrian recall.** Recall is recommended once the pedestrian call probability per cycle exceeds 0.6 ([TRR 2021 guidelines](https://www.sciencegate.app/document/10.1177/03611981211002846)). It is a standing pedestrian call in `DualRingActuated`.
- **Leading pedestrian interval (LPI).** An LPI trades conflicts against vehicle delay: conflicts rose when it was cut from 5 s to 3 s ([Hasanpour & Persaud 2022](https://doaj.org/article/47a211ed2a034bdfb11c60299054d68a)). `DualRingActuated` already runs LPI, with full clearance on every change.

Because you report car–pedestrian conflicts, a safety reviewer will ask whether recall or an LPI on (b) matches your conflict reduction at lower delay cost. Together with a maximum-green sweep, these variants also give (b) a small trade-off curve of its own, which the multi-objective comparison needs.

SUMO's built-in NEMA controller is not an alternative. Its documentation covers rings, barriers and recalls but not pedestrian phases ([SUMO NEMA](https://sumo.dlr.de/docs/Simulation/NEMA.html)). That matches your finding that it gives 5 s of pedestrian clearance, against the 10 s used everywhere else.

An exclusive pedestrian phase is an optional safety reference. It removes pedestrian–vehicle conflicts at a delay cost. A National Academies report puts the point where it may beat concurrent phasing on safety at about 1,200 crossings per day across all legs ([NAP](https://www.nap.edu/read/25905/chapter/9)). Your repository already has an Exclusive network with MPC results, so this point is cheap on the MPC side. However, `DualRingActuated` cannot run it, because the all-walk phase is not a ring combination, and the Exclusive network has no actuated program.

The rest of the classical catalogue is not worth implementing:

- **SOTL** is threshold actuation by another name ([Wei et al. survey](https://arxiv.org/abs/1904.08117)). It broke down on LibSignal's SUMO single intersection, at 278.0 s against 56.9 s for max-pressure ([LibSignal](https://arxiv.org/abs/2211.10649)). Include it only if an ML venue's reviewers expect LibSignal's list.
- **SCATS** selects among predefined plans by degree of saturation ([Wei et al. survey](https://arxiv.org/abs/1904.08117)).
- **SCOOT/SCATS-inspired SUMO controllers** (open source) adapt cycle and splits at cycle boundaries, and offsets between intersections ([sumoITScontrol](https://arxiv.org/html/2604.23240v1)).
- **SURTRAC:** this research found no open SUMO re-implementation.

At one intersection these systems reduce either to slow split adaptation or to rolling-horizon optimisation, which (b) and (c) already represent. Any in-house "SCATS" also invites the objection that it is not the real product.

## Re-implement one standard RL controller instead of porting a benchmark

Named RL baselines come from two lineages:

- the SUMO benchmark lineage: IDQN, IPPO, MPLight, FMA2C;
- the CityFlow/KDD lineage: PressLight, MPLight, CoLight, AttendLight, Advanced-MPLight.

At one isolated intersection, the coordination parts of CoLight and FMA2C, and MPLight's parameter sharing, do nothing. That leaves four meaningful cores:

- IDQN;
- a pressure-reward DQN (PressLight, or MPLight on a FRAP network);
- FRAP's phase-competition network;
- a generic actor-critic.

Algorithm-family counts also shape what reviewers expect. Of 44 multi-agent signal papers, **15 used DQN variants, 6 PPO, 5 DDPG, 4 A2C and only 3 SAC** ([Zhang et al. 2026](https://arxiv.org/html/2602.02959)). A discrete-SAC upper level therefore invites the question of whether a plain DQN would do as well.

IDQN answers that question. In RESCO's comparison of the final 10 training episodes, it beat every other RL method on every task except one regional network ([RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf)):

- Its single-signal delays were 21.48 s (Ingolstadt) and 26.05 s (Cologne).
- IPPO swung from 19.85 s to an unstable 55.07 s.
- IDQN and MPLight converged in about **100 episodes, against about 1,400 for FMA2C and IPPO**.

IDQN also led on LibSignal's SUMO single intersection ([LibSignal](https://arxiv.org/abs/2211.10649)). It is the strongest cheap "standard RL" baseline available.

None of the frameworks can host your intersection as-is:

- **sumo-rl** rebuilds the signal program from green/yellow pairs, and its docstring states that **all-red phases are not supported**. It counts whatever occupies the controlled lanes without filtering by vehicle class, so cyclists would enter the queue features and pedestrians would not ([sumo-rl traffic_signal.py](https://raw.githubusercontent.com/LucasAlegre/sumo-rl/main/sumo_rl/environment/traffic_signal.py)).
- **RESCO** is built on sumo-rl and models vehicles only ([RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf)).
- **LibSignal** mentions no pedestrian or bicycle support ([LibSignal GitHub](https://github.com/DaRL-LibSignal/LibSignal)).
- **Advanced-XLight and LLMLight** run only on CityFlow, with 4-phase layouts ([Advanced_XLight](https://github.com/LiangZhang1996/Advanced_XLight); [LLMLight](https://arxiv.org/html/2312.16044v5)). RESCO warns that CityFlow "is not rigorously calibrated" ([RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf)).

Even porting within SUMO loses fidelity: Busch et al. could reproduce RESCO's results only "approximately, but not fully" ([Busch et al. 2023](https://arxiv.org/pdf/2309.09881)).

The faithful route is to re-implement IDQN inside your own environment:

- Use the same 8-phase action set, masks, clearances and G_p rule.
- Use RESCO's lane features (queue, approaching count, waiting time and approaching speed within 200 m) and its negative-waiting-time reward.
- Describe it as "IDQN as in RESCO, adapted to our phase set".

Run it twice:

- **With its native vehicle-only reward.** It then also serves as the "conventional car-centric RL" reference, showing what ignoring pedestrians and cyclists costs.
- **With your pedestrian and cyclist features and multimodal reward.** This separates what your architecture contributes from what your reward and sensing contribute.

Budget two to three days of coding and a few hundred episodes per seed.

A further flat actor-critic is mostly redundant. The signal-only upper SAC that the factorial requires (next section) already is the flat discrete SAC on your state and reward. That is the ablation reviewers mean when they ask for "generic DRL".

A FRAP- or MPLight-style pressure DQN is optional. Paired with multimodal max-pressure, it isolates learned versus rule-based pressure. However, mapping FRAP's phase-pair competition onto a ring–barrier structure would be your own design decision.

Everything else is out of scope:

- CoLight, MA2C/FMA2C and UniLight are network methods.
- MetaLight and AttendLight are transfer methods.
- DynamicLight changes the action design to phase durations.
- LLMLight says it "does not consider the impact of other dynamic factors at the intersection, such as pedestrians and bicycles". It runs on CityFlow with 4 phases and needs **2.52–8.60 s per decision** ([LLMLight](https://arxiv.org/html/2312.16044v5)).

Published pedestrian- and cyclist-aware agents are also poor targets:

- PedSLight's code is available only on request ([PedSLight](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)).
- Han et al. released no code ([Han et al. 2022](https://www.mdpi.com/2079-9292/11/21/3519)).
- Magnana et al. removed left turns, because SUMO could not reproduce left-turners waiting inside the junction ([Magnana et al.](https://arxiv.org/html/2311.13905)).

Each of these agents is tied to its own phase design and was evaluated against weak baselines. Beating them adds little beyond what multimodal max-pressure and your own ablations already show.

## Joint controllers are judged on a signal-by-vehicle factorial

Every learned joint controller examined breaks its gain down along two axes, signal control and vehicle control:

- **CoTV** compared four baselines: fixed signals with IDM drivers, PressLight as signal-only RL, FlowCAV as vehicle-only RL under static signals, and GLOSA with actuated signals at 100% CAVs. It then ablated cooperative against independent training ([CoTV](https://arxiv.org/html/2201.13143v2)).
- **Busch et al.** built a chain: signal-only, then signal-only with vehicle-level state, then joint control with speed advice. On their single intersection at moderate demand, delay fell from **5.48 s to 3.66 s from the richer state alone, and only to 3.47 s with speed advice** ([Busch et al.](https://arxiv.org/pdf/2309.09881)).
- **Ma et al.'s hierarchical SAC**, structurally closest to yours, reports fuel reductions of 24.24%, 5.39% and 22.23% against mathematical programming, signal-only and trajectory-only baselines respectively ([Ma et al. 2025](https://www.sciopen.com/article/10.12141/j.issn.1000-565X.240549)).
- **Liu et al.** compared their single-layer MILP against Webster with IDM, three sequential signal-then-trajectory optimisers, and a prior joint method ([Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)).

Busch's numbers carry a warning for you. Much of a joint controller's edge over loop-detector actuation can come from CAV-exact sensing on the signal side. That is exactly what the signal-only cell and the delay-based max-pressure isolate.

| Signal controller (rows) by vehicle control (columns) | SUMO car-following | Reference driver (IDM + stop line + GLOSA) + CBF, no residual | Reference + residual SAC + CBF |
|---|---|---|---|
| (a) SUMO actuated, 4 phases | Existing | Optional | Optional |
| (b) Dual-ring 8-phase actuated | Existing | **Must add** (GLOSA + actuated; evaluation only) | **Must add** (vehicle-only learned cell) |
| Multimodal max-pressure (new) | **Must add** | Optional | Optional |
| Upper SAC (learned) | **Must add** (signal-only RL, retrained) | Switch exists; run and report | Full HAC |
| (c) MILP MPC | Optional (MPC-teacher path) | n/a | n/a (the MPC sets speeds itself) |

The GLOSA-plus-actuated cell matters more than its cost suggests. In the MIT eco-driving study, the learned policy cut fuel by 17.76% and emissions by 25.38% against a deterministic IDM driver. Against the model-based Eco-CACC, it cut them by **only 4.70% and 2.98%** ([Jayawardana et al.](https://arxiv.org/pdf/2204.12561)). A competent model-based driver had already captured most of the learned gain. Reporting the residual SAC only against SUMO-driven CAVs would therefore overstate it.

Your reference driver behind the CBF, with the residual off, has the same structure as Yang et al.'s "nominal controller + CBF, no RL" baseline ([Yang et al.](https://arxiv.org/html/2509.12378)). Run under (b), it reproduces CoTV's GLOSA-with-actuated baseline. It is also the in-house analogue of eco-approach and departure for actuated signals (Hao et al., IEEE T-ITS 20(1), cited in [Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)).

One design choice remains, and you should report it: what switch time GLOSA sees under (b), whose greens can extend anywhere from minimum to maximum. Switch-time uncertainty under actuation is the known weakness of GLOSA and EAD, and it is fair to show it rather than hide it. SUMO has its own GLOSA device ([SUMO GLOSA](https://sumo.dlr.de/docs/Simulation/GLOSA.html)), but this research did not verify how it predicts actuated switch times. Your reference driver is the better choice for this cell.

The two learned cells need retraining to be fair. CoTV and Busch trained their signal-only agents separately. Swapping a jointly trained upper policy onto SUMO-driven vehicles mixes the value of the vehicle layer with distribution shift.

- **Signal-only arm.** `HACController` already has `drive_cavs=False`, which leaves CAVs to SUMO's car-following. The signal-only arm is the upper SAC retrained with that flag passed through `train.py`. If the budget rules out retraining, also report the swapped policy, clearly labelled.
- **Vehicle-only arm.** This is the residual SAC fine-tuned under `DualRingActuated`. The dual-ring controller must then feed the lower level a phase-prediction input in the same format the upper SAC provides.

Each arm costs one training run per seed. Phase2's 300 episodes took about 3 h on this machine; later configurations may be slower.

The MPC needs framing, not re-implementation:

- **Why not re-implement others.** As far as this research found, Yu et al. 2018, Xu et al. 2018 and Liu et al. 2022 model cars only and have no public code. Liu et al. is open access with a complete formulation, so it is the one to re-implement if a reviewer insists.
- **Computation time.** Report the MPC's solve time per decision next to the HAC's inference time. Liu et al. name computation time as their main limitation, and the review literature criticises reporting it only in absolute terms ([Wu & Qu](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)).
- **Optional decoupled cell.** MPC signals with SUMO-driven or learned CAVs would be the analogue of Liu et al.'s sequential cases. It is close to what `record_mpc_upper.py` already does, but that path uses only the MPC's slower-scale problem, and it jammed once at equal weights in your warm-start tests. Treat it as exploratory. Under your rule it must not require edits to the MPC code.

Other vehicle-side options:

- **CoTV port: not worth it.** CoTV is the only open SUMO joint DRL controller with per-CAV acceleration, but it is built on the legacy Flow stack for grid networks and controls only the closest CAV per approach ([CoTV](https://arxiv.org/html/2201.13143v2)).
- **SUMO's CACC model: cheap but risky.** It is an "automation without eco-driving" option, but its documentation warns that it "is known to produce collisions at the default 1 s step length" ([SUMO CACC](https://sumo.dlr.de/docs/Car-Following-Models/CACC.html)).
- **Penetration sweep: optional.** Evaluate the 100%-trained policy zero-shot at 0/25/50/75/100% CAVs, as Jayawardana et al. did ([Jayawardana et al.](https://arxiv.org/pdf/2204.12561)); IntersectionZoo sweeps 10–100% ([IntersectionZoo](https://arxiv.org/html/2410.15221v1)). It is optional for a 100%-CAV paper, but transportation reviewers routinely ask for it. Its 0% point collapses to the signal-only cell.

## Ablations should test the safety filter honestly and the conditioning directly

This research found no joint signal–CAV RL paper that ablates a safety filter. CoTV simply discards episodes with collisions ([CoTV](https://arxiv.org/html/2201.13143v2)), so a clean CBF ablation is a visible contribution. Two variants are standard in the safe-RL literature:

- the trained residual policy deployed without the CBF;
- a policy trained with safety only in the reward, Yang et al.'s "RL-SoftSafe" ([Yang et al.](https://arxiv.org/html/2509.12378)).

A Lagrangian alternative such as PPO-Lagrangian is optional ([BAP-SRL](https://arxiv.org/pdf/2601.21679)). In one multi-agent CAV study, a CBF shield cut collisions from about 60–80% of evaluation episodes to about 3% ([arXiv 2309.11057](https://arxiv.org/pdf/2309.11057); figures from a search summary).

The trap is SUMO itself. Your `cav_speed_mode = 31` keeps SUMO's safe-speed and red-light checks on. A "no-CBF" run in that mode measures SUMO's safety net, not the policy. The deploy-without-CBF ablation must lower the speed mode, or at least report SUMO's overrides alongside collisions, red-light violations, minimum TTC and minimum gap.

Also report the CBF's intervention rate and mean correction size for every run, to show that the residual policy is not mostly overridden. No transportation source standardises this metric, but it is the obvious reviewer question.

Three component ablations complete the picture:

- **No GLOSA in the reference driver.** Using IDM plus stop line only separates what the hand-designed advisory contributes from what the learned residual adds.
- **No world-model predictions in the upper state**, with a retrain. Model-based RL reviewers will look for this. No published joint controller ablates its world model, so this fills a gap rather than following a convention. The inference-time lookahead, which your own tests found worse than the policy alone, is worth reporting as a negative result.
- **Optional coordination ablations:** decoupled versus joint training, and the lower level with versus without the upper level's planned phase. These mirror CoTV's independent-training ablation.

On the baseline side, the existing `dualring4` mode restricts the dual-ring controller to phases 0, 3, 4 and 7, so it already isolates the value of the single-approach phases.

The preference conditioning needs its own baseline, and a 2026 preference-conditioned transit-priority study supplies the template ([morl-tsp](https://arxiv.org/html/2607.18286v1)):

- It trained one Envelope-Q-learning policy over a bus weight.
- It compared that policy with **11 MaskablePPO specialists, one per weight, on the same budget**, over 10 seeds and 13 intersections.
- The single conditioned policy matched or slightly beat the specialists on hypervolume: 83.7% against 83.1%, 89.6% against 88.6%, and 96.1% against 95.7%.

The rest of the traffic literature still either retrains one agent per weight, as Cederle et al. did for β ∈ {0.4, 0.5, 0.6} ([Cederle et al. 2026](https://arxiv.org/html/2605.10170v1)), or uses single-objective versions of the same network as baselines, as Chan et al. did with delay-only and jaywalk-only rewards ([Chan et al. 2026](https://minerva-access.unimelb.edu.au/server/api/core/bitstreams/616004e1-5ecb-4eec-9f9c-04138e14c81c/content)).

For your controller:

- **Specialists.** Three to five are a reasonable compromise. Phase10 is already the equal-weight specialist. Add specialists at the corners of the training range to bracket the front: car-heavy (α = 0.8), and α = 1/3 with a pedestrian-heavy and a cyclist-heavy split.
- **Car-only specialist (α = 1).** This lies outside the conditioned range and serves a different purpose: it shows what the multimodal reward buys.
- **Warm start.** The phase11 (from scratch) versus phase11w (warm start from phase10) comparison is itself an ablation worth reporting.
- **External MORL algorithms.** Envelope Q-learning or CAPQL from morl-baselines are optional at best. The library has no traffic environment ([morl-baselines](https://github.com/LucasAlegre/morl-baselines)), and this research found no traffic paper that uses CAPQL or PD-MORL as a baseline.

## Pair the traffic, count the failures, compare curves to curves

Seed practice in this literature is thin, and results are almost always reported as mean ± SD with no tests:

| Study | Seeds |
|---|---|
| RESCO ([RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf)) | 5 training seeds |
| PedSLight ([PedSLight](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)) | 5 |
| IntersectionZoo ([IntersectionZoo](https://arxiv.org/html/2410.15221v1)) | 4 |
| CoTV ([CoTV](https://arxiv.org/html/2201.13143v2)) | 18 episodes averaged; seeds not stated |
| PQ-MP ([PQ-MP](https://arxiv.org/html/2406.19305v1)) | 10 |

sumoITScontrol argues for more ([sumoITScontrol](https://arxiv.org/html/2604.23240v1)):

- 10–20 repetitions on a documented, paired seed list;
- confidence intervals and effect sizes;
- paired t, Wilcoxon or Mann–Whitney tests, with multiple-comparison correction.

It also shows that a single run "could easily lead to a different ranking": p = 0.46 between its two best configurations. Agarwal et al. recommend stratified bootstrap intervals and the interquartile mean for few-seed RL ([Agarwal et al. 2021](https://arxiv.org/abs/2108.13264)).

Your 27 cells × 10 paired traffics already exceed the norm on the traffic axis. The weaker axis is training seeds. You have phase9s1 and phase10s1 as second seeds, and your seed runs showed spread coming from the CAV residual. Aim for at least three agent seeds (five matches RESCO) for the final HAC and for each retrained learned baseline. Report the spread across seeds separately from the spread across traffics.

For each metric:

1. Compute per-traffic paired differences against each baseline.
2. Test them with a Wilcoxon signed-rank test or a paired bootstrap 95% interval.
3. Apply a Holm correction across controllers and modes.
4. Report effect sizes as percentage changes with intervals.

If the stars in the existing figure scripts still mark |%change| thresholds, replace them, because reviewers will read stars as significance.

Report final-policy performance, not the best training episode. RESCO's table shows MPLight at 78 s on one task, although it "diverges during training and eventually results in an average delay that is > 200 seconds" ([RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf)). Select checkpoints on validation traffic only, never on seeds 30000–30009, and use the same selection rule for every learned arm. Keep held-out demand in the test set: evaluating on a narrow task family "often yields a substantially different relative ranking of methods" ([Jayawardana et al.](https://arxiv.org/abs/2210.08607)).

The symmetric outlier rule drops any traffic where some controller has five or more teleports. That is right for comparing means, but on its own it hides exactly the failures that distinguish controllers: a controller that gridlocks more often loses nothing in the remaining averages. For each controller, report how many traffics it caused to be dropped, and report its teleport counts as a robustness metric in their own right. Two dual-ring results belong in that table:

- its one gridlock in 270 traffics;
- its 5–6 teleports on two HLH traffics, where the actuated program had none.

For the multi-objective comparison, evaluate the conditioned policy on a preference grid inside its training range: α from 1/3 to 0.8, and a pedestrian share of the remainder from 0.2 to 0.8. Following the morl-tsp protocol ([morl-tsp](https://arxiv.org/html/2607.18286v1)), report:

- the hypervolume over car, pedestrian and cyclist delay, with one reference point shared by all controllers;
- the number of non-dominated points;
- dominance counts against each baseline;
- expected utility under a uniform prior over that range.

Hypervolume is sensitive to its reference point, so justify the choice or show two.

Compare curves with curves, not with single points:

- multimodal max-pressure on the same weight grid;
- the dual-ring under its maximum-green, recall and LPI settings;
- fixed-time across splits, as PedSLight did ([PedSLight](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full));
- the MPC at matching (α, β, γ), if its existing parameters allow that without code changes.

Hayes et al.'s guide warns that linear scalarisation can oversimplify preferences and recommends utility-based evaluation. That supports reporting expected utility alongside hypervolume ([Hayes et al. 2022](https://link.springer.com/doi/10.1007/s10458-022-09552-y)).

Means alone undersell a multimodal controller. Add these metrics:

- **Tail waits.** The 95th-percentile and maximum pedestrian and cyclist waits, and the share waiting beyond 60, 70 and 80 s. These thresholds match Han et al.'s 70 s pedestrian-red penalty and Ped-MP's best 80 s tolerance in the PQ-MP comparison ([Han et al. 2022](https://www.mdpi.com/2079-9292/11/21/3519); [PQ-MP](https://arxiv.org/html/2406.19305v1)).
- **Person delay**, with a stated occupancy (PQ-MP used 1.3 persons per vehicle). It bridges the modes.
- **Car–pedestrian conflicts.** SUMO's SSM device logs conflicts only with "other traffic participants (currently only vehicles)" ([SUMO SSM](https://sumo.dlr.de/docs/Simulation/Output/SSM_Device.html)). That covers car–bike pairs but not pedestrians, so car–pedestrian conflicts need your own TraCI measure. A post-encroachment time at the crosswalk, with SSM's 2 s default, is a defensible choice.
- **Energy**, reported separately for petrol and electric CAVs.
- **Computation:** the MPC's solve time and the HAC's inference time.
- **CBF intervention statistics**, as described above.

Finally, enforce fairness explicitly:

- the same sensing for every adaptive controller (RESCO standardised a 200 m radius for this reason, [RESCO](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf));
- the same minimum greens and clearances as the RL, as the 2026 robustness study did for its Synchro-tuned actuated baseline ([arXiv 2603.15283](https://arxiv.org/pdf/2603.15283));
- baselines tuned on validation traffic;
- every parameter published.

## A prioritized plan, with effort in SUMO

| Tier | Addition | What it answers | Path in your code | Effort |
|---|---|---|---|---|
| Must add | Multimodal max-pressure: delay-based car pressure, λ-scaled pedestrian and bike terms, max-wait guards; same phases, clearances and weights as the HAC | Does learning beat a principled greedy rule with the same objective? | New class next to `DualRingActuated` in `hrl/env/baseline.py`, reusing its zones and clearances | 1–2 days of code; no training; evaluation runs only |
| Must add | Signal-only RL: upper SAC retrained with SUMO-driven CAVs | Is the vehicle layer worth it? | `drive_cavs=False` exists in `HACController`; pass it through `train.py` | Small code change; 1 run per seed |
| Must add | Vehicle-only RL: residual SAC under the dual-ring signal | Is learned signal control worth it? | Feed a phase prediction from `DualRingActuated` to the lower level; fine-tune | 1–2 days of code; 1 run per seed |
| Must add | GLOSA + actuated: reference driver + CBF, residual off, under (b) | How much of the vehicle gain does a model-based eco-driver already deliver? | Existing switches; fix and report the switch time GLOSA sees | Evaluation only |
| Must add | Fixed-weight specialists (2–4 beyond phase10) plus a car-only specialist | Does conditioning cost performance? What does the multimodal reward buy? | Existing config (`preference_conditioned=False`, fixed weights) | 3–5 training runs |
| Must add | Paired tests, ≥3 agent seeds, final-policy reporting, per-controller failure counts, hypervolume and dominance counts | Are the differences real and robust? | Analysis scripts in `runs/_analysis` | 1–2 days of analysis code; extra seeds are training runs |
| Should add | Per-cell tuned fixed-time (grid search, pedestrian and bike minimums) | Cross-paper anchor; removes the strawman objection | Extend `CyclicBaseline` | Half a day of code; about 1,200 runs (about 135 if tuned per car-demand level) |
| Should add | IDQN re-implemented, with native and multimodal reward | Would a standard DQN do as well? What does car-centric RL do to pedestrians and cyclists? | New agent on the existing environment, masks and clearances | 2–3 days of code; ~100–300 episodes per seed |
| Should add | CBF ablations: deploy without CBF (speed mode lowered), soft-safety training, intervention statistics | What does the filter prevent, and does it change what is learned? | Config plus speed mode | Evaluation plus 1 training run |
| Should add | Dual-ring sweep: maximum green, pedestrian recall, LPI | Gives (b) its own front; answers the LPI/recall safety question | Flags in `DualRingActuated` (LPI already exists) | Hours; evaluation runs |
| Should add | No-world-model and no-GLOSA ablations | What do the predictions and the advisory add? | Config | 1 retrain plus evaluation |
| Optional | `delay_based` copy of (a) | Connected-vehicle-era actuation with comparable information | Copy of the additional file | Minutes |
| Optional | Exclusive-phase reference (MPC and HAC on the Exclusive network) | Conflict-free safety point | Existing network and MPC results | Evaluation runs |
| Optional | Zero-shot penetration sweep | Robustness to mixed traffic | Route generator penetration setting | Evaluation runs |
| Optional | MPC signals with SUMO-driven or learned CAVs | Decoupled versus joint optimisation | `record_mpc_upper.py` path, no MPC edits | Exploratory |
| Optional | FRAP/MPLight pressure DQN, flat PPO, cyclic max-pressure, SOTL (ML venue only), decoupled training, SUMO CACC, Envelope-Q/CAPQL | Completeness for specific venues | Various | Days each |
| Not worth it | SCOOT/SCATS/SURTRAC/RHODES/OPAC/InSync/ACS Lite emulation; CityFlow-line RL (Advanced-MPLight, Efficient-CoLight); network MARL (CoLight, MA2C/FMA2C, UniLight); MetaLight/AttendLight; LLMLight/PromptGAT; ports of PedSLight, Han's or Magnana's agents; a CoTV port; re-implementing the Yu 2018 or Xu 2018 MILPs | Reviewers accept citation and framing instead | n/a | n/a |

The must-add tier is mostly evaluation plus a handful of training runs:

- three agent seeds each for the signal-only and vehicle-only arms;
- three or four specialists and a car-only specialist;
- two extra seeds of the final HAC.

That is roughly 12–15 training runs. Each run uses about 4.5 cores and under 2 GB of memory when SSM is off in training, so three or four can run side by side on this machine. The tier fits in a few days of machine time.

Disk is the binding constraint. The root partition has about 12 GB free, and a run directory takes 0.3–1.8 GB, so archive or prune old pilot runs before starting.

Build the multimodal max-pressure first. It is the cheapest must-add item, and its result decides how the paper's claims should be framed.

## Conclusion

The literature offers no ready-made baseline for a multimodal joint signal–CAV controller, so the strongest defence is internal: each addition isolates one design choice.

- Multimodal max-pressure isolates the value of learning on the signal side.
- The factorial isolates the vehicle layer. Through the GLOSA cell, it also separates learned driving from hand-designed driving.
- The specialists isolate the conditioning.

This structure also shapes the expected results. A modest car gain alongside larger pedestrian and cyclist gains, tunable along a front, is consistent with precedent: PedSLight lost car travel time to plain actuation, and a learned eco-driver's fuel gain shrank from 17.76% to 4.70% once compared against a model-based driver. That pattern holds up only when the baselines are tuned and have their own curves; against untuned single points it will read as cherry-picking.

Two further points:

- **A possible second contribution.** A bicycle-aware, person-weighted max-pressure is flagged as an open problem in the 2026 max-pressure review. Building it carefully as a baseline could turn it into a secondary contribution.
- **Know before reviewers do.** Running it early tells you whether the paper's centre of gravity is the learned signal policy or the learned vehicle layer and its preference conditioning. That is worth knowing before writing a single claim.

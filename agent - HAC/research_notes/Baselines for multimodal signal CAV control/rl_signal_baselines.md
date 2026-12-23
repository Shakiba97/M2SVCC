# RL traffic-signal-control baselines and benchmark frameworks: what to compare a hierarchical multimodal RL controller (single isolated SUMO intersection, 8 NEMA phases, pedestrians and cyclists) against

Scope note: notes compiled 12 Dec 2026 from primary papers, benchmark papers and the GitHub repositories they point to. The controller being evaluated is described only generically. Facts carry inline sources. Items marked "Inference" are my reasoning from those facts.

---

## Q1. Which RL signal-control methods are the de-facto standard baselines, and which are for single intersections vs networks?

### Takeaway
There are two separate baseline lines. The **SUMO / benchmark line** (RESCO, LibSignal, sumo-rl) centres on **IDQN** (independent DQN with lane-aggregating convolutions, Ault et al. 2020), **IPPO**, **MPLight** (FRAP-based shared DQN with pressure state and reward) and **FMA2C/MA2C**, always alongside **Fixed-time** and **Max-Pressure**. The **CityFlow / KDD line** (LLMLight, Advanced-XLight) centres on **PressLight, MPLight, CoLight, AttendLight, Efficient-/Advanced-MPLight and -CoLight**, again with FixedTime and MaxPressure. On a single isolated intersection the coordination mechanisms (CoLight's graph attention, FMA2C's manager hierarchy, MPLight's parameter sharing) do nothing. So only the per-intersection core matters: a DQN on queue/waiting-time features (IDQN), a pressure-reward DQN (PressLight/MPLight), FRAP's phase-competition network, or a generic actor-critic (IPPO).

### Cited Findings
**SUMO benchmark line (RESCO, NeurIPS 2021 Datasets & Benchmarks)**
- RESCO ships three non-RL controllers and five RL controllers. The non-RL ones are (1) Fixed-time, (2) Max-pressure ("the phase combination with the maximal joint pressure is enabled as described in Chen et al.") and (3) Greedy ("maximal joint queue length and approaching vehicle count", from Ma & Wu). The RL ones are IDQN, IPPO, MPLight, "Extended MPLight" (MPLight*) and FMA2C — [RESCO paper, Ault & Sharon 2021](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- **IDQN**: "independent DQN agents, one per intersection, each with convolution-layers for lane aggregation as described by Ault et al. 2020". The convolutional Q-network aggregates "queue length, number of approaching vehicles, total approaching speed, and total waiting time" over lanes of the same road, and the reward is "(minus) total waiting time". The original work "reported up to a 19.4% improvement over an actuated controller" (Ault, Hanna & Sharon, AAMAS 2020) — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- **IPPO**: "the same deep neural network is used as IDQN with the exception of the output layer". Hyperparameters follow the Preferred RL (PFRL) Atari defaults — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- **MPLight** (Chen et al., AAAI 2020, "Toward a thousand lights") "used pressure as both the state and reward for a DQN agent shared over all intersections on top of the FRAP model". The authors "reported up to a 19.2% improvement in travel times over the next best compared method, PressLight". Pressure here is the difference between incoming-lane queues and the downstream receiving-lane queue — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- **FMA2C** (Ma & Wu, AAMAS 2020) extends **MA2C** (Chu et al., IEEE T-ITS 2019), which coordinates independent advantage actor-critic workers through neighbourhood rewards, neighbourhood states and fingerprints. FMA2C adds "a hierarchy of managing agents" and reported "up to a 6% improvement in average delays over the Greedy controller". It is a network-coordination method — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- RESCO lists deep Q-learning signal-control works including IntelliLight (Wei et al., KDD 2018), Genders & Razavi 2016, Liang et al. 2018 and Shabestary & Abdulhai (ITSC 2018), and cites PressLight (Wei et al., KDD 2019) and FRAP (Zheng et al., CIKM 2019, "Learning phase competition for traffic signal control") — [RESCO paper, related work and references](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)

**LibSignal line (SUMO + CityFlow)**
- LibSignal's baselines are Non-RL: FixedTime, SOTL, MaxPressure. Q-learning RL: IDQN, CoLight, PressLight, FRAP, MPLight. Actor-critic RL: IPPO, MAPG — [LibSignal paper, Mei et al., Machine Learning 2023](https://arxiv.org/html/2211.10649v2)
- The repository says MPLight and FRAP are "optimized and adapted for irregular intersections". CoLight was adapted to heterogeneous networks (Nov 2024). There is also RLFX (controls phase and duration) and an optional PFRL-based IPPO — [LibSignal GitHub](https://github.com/DaRL-LibSignal/LibSignal)

**CityFlow / KDD line**
- LLMLight (Lai et al.) compares against Random, FixedTime and Maxpressure plus the RL baselines MPLight, AttendLight, PressLight, CoLight, Efficient-CoLight and Advanced-CoLight, all on CityFlow (Jinan, Hangzhou, New York) — [LLMLight arXiv v5](https://arxiv.org/html/2312.16044v5)
- LLMLight's own baseline descriptions:
  - MPLight: "utilizes pressure as both observation and reward".
  - PressLight: "Leveraging the concept of Maxpressure with DRL, optimizing the pressure of the intersection".
  - AttendLight: "Leveraging an attention mechanism, this model constructs observation features and predicts phase transition probability".
  - CoLight: "employs a graph attention network (GAT) to enable communication among neighboring intersections".
  - Efficient-CoLight "integrates efficient pressure as an observation".
  - Advanced-CoLight "incorporates advanced traffic state features" and "requires communication among adjacent intersections".

  Source: [LLMLight arXiv v5](https://arxiv.org/html/2312.16044v5)
- **Advanced-XLight** (Zhang et al., ICML 2022, "Expression might be enough") argues state representation matters more than algorithm complexity. It defines an "advanced traffic state" (efficient pressure plus effective running vehicles), a rule-based Advanced-MP, and an RL template producing Advanced-MPLight (FRAP-based) and Advanced-CoLight, which the authors report as state of the art — [arXiv 2112.10107](https://arxiv.org/abs/2112.10107v3); [ICML 2022 poster](https://icml.cc/virtual/2022/poster/16173)
- The Advanced-XLight repo (CityFlow, GPL-3.0, built on Efficient_XLight) ships Fixed-Time, Max-Pressure, MPLight, CoLight, PressLight, Efficient-MPLight, Efficient-CoLight, Efficient-PressLight, Advanced-MP, Advanced-MPLight and Advanced-CoLight. It later added an AttendLight variant adapted for DQN and PRGLight — [Advanced_XLight GitHub](https://github.com/LiangZhang1996/Advanced_XLight)
- **AttendLight** (NeurIPS 2020) uses attention so that "a single model" works across intersections with different numbers of roads, lanes and phases. **MetaLight** uses meta-learning for transfer but still needs retraining per new intersection, per the AttendLight paper — [AttendLight NeurIPS 2020 paper](https://papers.neurips.cc/paper_files/paper/2020/file/29e48b79ae6fc68e9b6480b677453586-Paper.pdf)
- **DynamicLight** selects the phase with a Max-Queue-Length rule and then sets that phase's duration with a DQN. Variants are DynamicLight-Lite (19 parameters) and DynamicLight-Cycle (fixed cyclic phase order) — [arXiv 2211.01025](https://arxiv.org/pdf/2211.01025.pdf); [v2 "Two-Stage Dynamic Traffic Signal Timing"](https://arxiv.org/abs/2211.01025v2). The phase-plus-duration idea also appears in DynLight — [arXiv 2204.03471](https://ar5iv.labs.arxiv.org/html/2204.03471)
- **UniLight** is a multi-agent method built on "UniComm", a shared inter-intersection communication format. It is a network method, not a universal single-intersection model — [arXiv 2204.12190](https://arxiv.org/pdf/2204.12190.pdf)

**How often algorithm families are used**
- A review of 44 multi-agent DRL signal-control papers counted DQN-based 15, PPO 6, DDPG 5, A2C 4 and SAC 3. Simulators were SUMO 25 and CityFlow 10 — [MA2B-DDQN preprint, arXiv 2602.02959](https://arxiv.org/html/2602.02959)

### Inferences
- For an isolated intersection the meaningful "named" RL baselines collapse to four: (a) IDQN (DQN on lane features with waiting-time reward); (b) PressLight/MPLight (DQN with pressure state/reward; at one intersection MPLight is essentially FRAP plus pressure); (c) FRAP (phase-competition DQN); (d) IPPO/PPO (generic actor-critic). CoLight, FMA2C/MA2C, UniLight and MetaLight are network or transfer methods. Using them at one intersection would either be meaningless or invite a reviewer's "why this baseline?".
- SAC (3/44) and PPO (6/44) are less common than DQN-family methods (15/44). A DQN-family baseline is therefore the expected "standard RL" comparison. A discrete-SAC upper level still benefits from an on-policy or actor-critic comparison (PPO).
- Advanced-MPLight and Efficient-MPLight are the strongest pressure-based RL baselines in the CityFlow literature, but their code is CityFlow-only (see Q2).

### Gaps
- No systematic count was found of how often each named method (IDQN vs MPLight vs CoLight etc.) appears as a baseline in 2023-2026 T-ITS / TR-C papers. The 44-paper count above is by algorithm family, not by named method.
- The Wei et al. survey ([ar5iv 1904.08117](https://ar5iv.labs.arxiv.org/html/1904.08117)), Haydari & Yilmaz (IEEE T-ITS) and Noaeen et al. (systematic review, [engrXiv](https://engrxiv.org/preprint/download/1611/version/2453/3319/2441)) were located but not read in full. Their baseline statistics are not reported here.
- I did not verify IntelliLight's, PressLight's or FRAP's exact state/action definitions from their original papers. Only the secondary descriptions above (RESCO, LLMLight) are sourced.

---

## Q2. Benchmark frameworks and their built-in baselines: which run on SUMO, what they ship, and how hard it is to plug in a custom intersection with pedestrians and cyclists

### Takeaway
**sumo-rl** (MIT, Gymnasium/PettingZoo, SUMO only) is the lowest-friction route to a SUMO single-intersection RL baseline. However, it builds its own green/yellow program, does not support all-red phases, and does not distinguish vehicle classes (no pedestrian or bicycle handling). **RESCO** (GPL-3, built on sumo-rl, SUMO only) provides the reference implementations and hyperparameters for IDQN, IPPO, MPLight and FMA2C, and has single-signal tasks (Cologne1, Ingolstadt1). **LibSignal** supports SUMO and CityFlow with the widest RL zoo (IDQN, FRAP, PressLight, MPLight, CoLight, IPPO, MAPG). **PyTSC** targets multi-agent CTDE (EPyMARL/MARLLib). **Advanced-/Efficient-XLight** and **LLMLight** code is CityFlow-only. None of these frameworks models pedestrians or cyclists. Any of them would need a custom observation, reward and phase/clearance handling for an 8-phase NEMA intersection with crosswalks.

### Cited Findings
**sumo-rl** (Alegre)
- Provides a "simple interface to instantiate Reinforcement Learning (RL) environments with SUMO". It is MIT-licensed and Gymnasium/PettingZoo-compatible. `single_agent=True` gives a standard Gymnasium env for one traffic light — [sumo-rl GitHub](https://github.com/LucasAlegre/sumo-rl)
- Default observation is phase one-hot, a min-green flag, lane densities and lane queues (vehicles "speed below 0.1 m/s" normalised by capacity). The action is the next green phase every `delta_time` seconds, with an auto-inserted yellow of `yellow_time`. The default reward is the change in cumulative vehicle waiting time. Custom `ObservationFunction` subclasses and `reward_fn` are supported — [sumo-rl GitHub](https://github.com/LucasAlegre/sumo-rl)
- Example agents are Q-learning on a single intersection, stable-baselines3 DQN on a 2-way single intersection, and RLlib PPO on a 4x4 grid. The repo includes the RESCO networks — [sumo-rl GitHub](https://github.com/LucasAlegre/sumo-rl)
- Built-in rewards are `diff-waiting-time`, `average-speed`, `queue`, `pressure` and `co2`, and `register_reward_fn` adds custom ones. Phase handling works as follows:
  - Green phases are the program phases without 'y' that are not all 'r'/'s'.
  - A yellow phase is auto-generated for every ordered pair of green phases.
  - The docstring states phases should alternate green/yellow and **all-red phases are not supported**.
  - `min_green` is enforced by ignoring changes before `yellow_time + min_green`. `max_green` is enforced only if `enforce_max_green`.
  - Lanes come from `getControlledLanes`. **No filtering by vehicle class**, and no special handling of pedestrians, bicycles or crossings.

  Source: [sumo-rl traffic_signal.py](https://raw.githubusercontent.com/LucasAlegre/sumo-rl/main/sumo_rl/environment/traffic_signal.py)

**RESCO** (Ault & Sharon, NeurIPS 2021 D&B; [repo](https://github.com/Pi-Star-Lab/RESCO))
- GPL-3, "built on top of SUMO-RL", OpenAI-Gym interface — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- State dictionary per lane: stopped queue, approaching (non-stopped) count, total waiting time, sum of approaching speeds, max waiting time, arrivals and departures, with a configurable sensing distance. Actions are chosen "for the next 10 seconds of simulation, with the first 3 seconds reserved for yellow". The reward is a user weight vector over travel time, approximated delay, waiting time, queue and pressure — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- Tasks are built from the calibrated TAPAS Cologne and InTAS Ingolstadt scenarios: single main intersection, arterial corridor and downtown region for each city (six tasks). "RESCO can easily be fitted to other SUMO scenarios" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- The current repo README lists static controllers "Fixed Time, Max Pressure, and Max Wave", "StateBuilder and RewardBuilder interfaces", SUMO subscription API, PFRL algorithm integration and continual-learning (COOM) integration. The quick start runs IDQN on `cologne1`. No mention of pedestrians or bicycles — [RESCO GitHub](https://github.com/Pi-Star-Lab/RESCO)

**LibSignal** ([repo](https://github.com/DaRL-LibSignal/LibSignal))
- Supports SUMO and CityFlow, with CBEngine listed as currently unavailable, plus a calibrated SUMO-to-CityFlow converter — [LibSignal GitHub](https://github.com/DaRL-LibSignal/LibSignal)
- Single-intersection datasets are CityFlow1x1 and Cologne1x1. Others include Cologne1x3, Grid4x4, HangZhou4x4 and Manhattan7x28. Settings: 3600 test steps, action interval 10, 200 episodes for the DQN family and 2000 for IPPO/MAPG, with results "truncated at 200 training iterations for a fair comparison" — [LibSignal paper](https://arxiv.org/html/2211.10649v2)
- Accepted by Springer *Machine Learning* (2023). No releases are tagged and no license text was visible on the repo page. Ray RLlib support was "developing" (Jul 2023, unmerged) — [LibSignal GitHub](https://github.com/DaRL-LibSignal/LibSignal)
- No pedestrian or bicycle support mentioned — [LibSignal GitHub](https://github.com/DaRL-LibSignal/LibSignal)

**PyTSC** (Bokade & Jin, Northeastern)
- Unified SUMO + CityFlow API, designed for CTDE MARL with EPyMARL/MARLLib, using TraCI subscriptions for SUMO. It positions itself against LibSignal (no native CTDE) and sumo-rl (SUMO-only). Published as an arXiv preprint (Oct 2024) and in *Sensors* (2025). Code at rbokade/pytsc — [PyTSC arXiv](https://arxiv.org/html/2410.18202v1); [Sensors version (PMC)](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11902778/)

**CityFlow-only codebases**
- Advanced_XLight: CityFlow, GPL-3.0, no mention of more than 4 phases or 8-phase setups — [Advanced_XLight GitHub](https://github.com/LiangZhang1996/Advanced_XLight)
- LLMLight: CityFlow. Experiments use four phases (ETWT, ELWL, NTST, NLSL) with right turns always allowed. Code at github.com/usail-hkust/LLMTSCS — [LLMLight arXiv v5](https://arxiv.org/html/2312.16044v5)
- RESCO's critique of CityFlow: "as opposed to SUMO, CityFlow is not rigorously calibrated and evaluated by the general transportation community". Claims of equivalence to SUMO "are based on results from simplified grid network scenarios" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)

### Inferences
- CityFlow has no pedestrian or bicycle models, and its codebases assume 4-phase layouts. CityFlow-line baselines (Advanced-MPLight, Efficient-CoLight, LLMLight) cannot be run as-is on a SUMO intersection with crosswalks and bike lanes. They would have to be re-implemented, which then becomes "our implementation of X", and reviewers scrutinise those.
- The cheapest faithful path is to **re-implement the baseline agents inside the existing SUMO environment**, reusing its phase set, masking, yellow/all-red and pedestrian clearance logic. Copy the network architecture and hyperparameters from the RESCO reference implementation (IDQN conv net, PFRL defaults, target update every 500 steps). Porting the custom 8-phase NEMA intersection into sumo-rl/RESCO is harder:
  - sumo-rl rewrites the TLS program with only green/yellow pairs and "all-red phases are not supported". That conflicts with NEMA clearance intervals and pedestrian clearance.
  - sumo-rl counts whatever is on controlled lanes without class filtering, so bicycles on bike lanes would likely be counted as "vehicles" in queue/density features. Crossing lanes may or may not appear depending on the network. This should be checked on the actual net.
- If a framework citation is wanted for credibility, phrase it as "IDQN as implemented in RESCO [Ault & Sharon 2021], adapted to our phase set and sensing". This mirrors how RESCO itself handled MPLight and FMA2C (an implementation validated against published trends).

### Gaps
- I did not verify whether the current RESCO repo still ships IPPO, MPLight and FMA2C. The README excerpt only named IDQN and the static controllers.
- I did not check whether LibSignal's SUMO wrapper tolerates pedestrian crossings in the TLS link string, or handles more than 4/8 phases beyond the "irregular intersections" claim.
- PyTSC's built-in algorithm list was not extracted. It relies on EPyMARL/MARLLib algorithms (e.g. QMIX/MAPPO-type) per its paper's framing.

---

## Q3. How do papers handle comparison fairness (state information, training budget, tuning, seeds, statistics)?

### Takeaway
The benchmark papers treat **sensing/state assumptions** and **training budget** as the main fairness levers. RESCO ran each method with its own published state/reward, no per-scenario tuning and 5 seeds. LibSignal truncated all methods at 200 training iterations. Both flag that reporting the **best episode** rather than final performance inflates results. Seeds are typically 5 (RESCO, PedSLight) to 20 (the VISSIM MA2B-DDQN study). Formal significance tests are rare.

### Cited Findings
- RESCO: "Hyper-parameters are constant throughout and not tuned to each scenario". "All sensing capabilities are assumed to be available within a 200 meter radius". "the state and reward functions were set according to the definitions of each algorithm", because changing them "would therefore no longer be representative of the algorithms" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- RESCO reports learning curves "over 5 random seeds" with ±1 SD bands. Table 1 reports "the best performing episode (not necessarily the final performance)". For example, MPLight on Ingolstadt Region shows 78 s in the table but "diverges during training and eventually results in an average delay that is > 200 seconds" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- RESCO on budget: "FMA2C and IPPO require much more training episodes to converge (about 1,400 as opposed to 100 by IDQN and MPLight)". Looking at the final 10 episodes, "IDQN outperforms all other algorithms in all tasks except the 'Cologne Regional'" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- RESCO on state richness: "Expanding the state to include more measurements generally decreased performance on coordination tasks". For MPLight*, added sensing was mostly "not beneficial", except on Ingolstadt Single Signal where it "allows for convergence where standard MPLight failed" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- RESCO on metrics: "in all but one case any one metric is sufficient to indicate superior performance in the others" (delay, trip time, wait, queue) — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- LibSignal: results "truncated at 200 training iterations for a fair comparison". It notes that "datasets, simulators, and even evaluation metrics vary the performance for the same algorithm" and that queue-length definitions "could largely influence the performance of the same method". It reports "approximated delay", which "is not the actual delay" — [LibSignal paper](https://arxiv.org/html/2211.10649v2)
- LibSignal abstract: "This is the first time that these methods have been compared fairly under the same datasets with different simulators" — [LibSignal arXiv abstract](https://arxiv.org/abs/2211.10649)
- LLMLight addressed an information asymmetry. Advanced-CoLight uses neighbour communication while LLMLight sees only the local intersection, so they also ran Advanced-CoLight without its cooperation mechanism ("fair setting"). "All RL methods are trained with uniform hyperparameters" — [LLMLight arXiv v5](https://arxiv.org/html/2312.16044v5); [search summary of LLMLight](https://arxiv.org/html/2312.16044v4)
- MA2B-DDQN (VISSIM corridor): 500 training episodes, 5 random-action warm-up episodes, per-baseline hyperparameters listed, and each test scenario run 20 times with different seeds (mean ± SD) — [arXiv 2602.02959](https://arxiv.org/html/2602.02959)
- PedSLight (SUMO): five seeds per controller-test pair, 100 cycles each. "No statistical significance tests or confidence intervals are reported" — [Frontiers 2026](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)
- Jayawardana et al. (NeurIPS 2022) argue that evaluating on "a few instances of MDPs" causes overfitting. Evaluating parameterised MDP families (intersection geometries, flow levels) "often yields a substantially different relative ranking of methods" — [arXiv 2210.08607](https://arxiv.org/abs/2210.08607)

### Inferences
A defensible protocol for an isolated-intersection SUMO study, drawn from the practices above:
1. Give each RL baseline (a) its **native published state/reward** (RESCO convention) and (b) a **"same information" variant** with the proposed controller's observation, including pedestrian/cyclist counts, and its multimodal reward. Variant (b) isolates the contribution of the hierarchy and CAV layer from the contribution of richer sensing.
2. Use **equal environment-step budgets**, or train each to convergence and report the budget. Report the **final-policy test performance on held-out demand/seeds**, not the best training episode.
3. Use ≥5 training seeds (RESCO norm). Report mean ± SD or CI, and use a paired test across common traffic seeds.
4. Use a tuned fixed-time plus Max-Pressure as non-RL anchors (see Q6). Tune at least a small grid (learning rate, target update, epsilon schedule) per baseline, or explicitly state RESCO-style "defaults, untuned" for all methods.

### Gaps
- I found no TR-C or T-ITS paper laying out a formal fairness protocol for RL-vs-RL signal comparisons beyond the benchmark papers above.
- I did not find standardised statistical-testing conventions (e.g. Wilcoxon vs t-test) in this literature. Most sources report mean ± SD only.

---

## Q4. RL signal-control papers that report pedestrian or cyclist delay, and which RL baselines they use

### Takeaway
Multimodal RL signal control is thin. A 2026 review found only **2 of 44** MARL-TSC papers put pedestrians in the reward. Papers that do report pedestrian or cyclist metrics almost always compare against **fixed-time and/or actuated** control only. The exception is a VISSIM corridor study that compares against generic deep-RL families (MADQN, MADDQN, MADDPG, MASAC, MAA2C) rather than named TSC methods (IDQN, MPLight, PressLight). No study was found that reports separate cyclist delay against an RL baseline. A multimodal paper with even one well-implemented RL baseline would therefore already exceed the norm in this niche.

### Cited Findings
- "Only 2 of 44" reviewed MARL-TSC studies "considered multimodal users such as pedestrians in the reward" — [arXiv 2602.02959](https://arxiv.org/html/2602.02959)
- **MA2B-DDQN** (preprint, submitted to *Eng. Appl. of AI*):
  - Setup: VISSIM, three-intersection Melbourne corridor, four-phase plan. State includes pedestrian counts at 8 zones per intersection. Reward is the negative count of delayed travellers (vehicle occupants plus pedestrians).
  - Baselines: Webster fixed-time, green-wave fixed-time, MADQN, MADDQN, MADDPG, CMRM, MASAC, MAA2C, and an ablation.
  - Pedestrian metrics: pedestrians delayed per second and average waiting time per pedestrian. The proposed method did not win the pedestrian metrics (e.g. CMRM had the lowest pedestrian measures but high vehicle delay).

  Source: [arXiv 2602.02959](https://arxiv.org/html/2602.02959)
- **PedSLight** (Fu, Cheng, Fang, Di — Columbia; *Frontiers in Future Transportation* 2026):
  - Setup: SUMO, four-leg intersection with crosswalks, PPO (SB3) at cycle level, reward = waiting time + TTC-based pedestrian-conflict cost.
  - Baselines: only SUMO actuated and fixed-time splits.
  - Results: no separate pedestrian-delay metric. Single-intersection results: actuated 83.80 s TT vs PedSLight 98.51 s (low-medium demand), and 99.93 vs 99.62 s (medium-high). PedSLight "does not dominate".
  - Code available on request only.

  Source: [Frontiers 2026](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)
- **Poudel et al.** (IROS 2025): single-agent deep RL controlling 8 signals on a real corridor with Wi-Fi- and video-derived pedestrian demand. Reports pedestrian and vehicle wait reductions of up to 67% and 52% respectively vs **fixed-time only** — [arXiv 2504.05018](https://arxiv.org/abs/2504.05018)
- **Cabrejas-Egea & Connaughton** (2020): evaluated 30 reward functions on a calibrated Greater Manchester junction serving pedestrians and vehicles. Speed-maximising rewards gave the lowest waiting time for both groups, with queue minimisation close behind. Compared against "traditional adaptive controllers" — [arXiv 2010.08819](https://arxiv.org/abs/2010.08819)
- **Cyclists**: Magnana et al. propose a 3DQN that adapts the green cycle when bike-lane phases add waiting time. Compared against the actuated controller over whole days. Reported results focus on vehicle waiting time and robustness to bike-demand changes — [arXiv 2311.13905](https://arxiv.org/pdf/2311.13905)
- A pedestrian-aware DRL paper (MDPI *Electronics* 2022) includes pedestrian waiting and tolerance time in the reward and compares with fixed-time timing — [Electronics 11(21):3519](https://doi.org/10.3390/electronics11213519)
- A 2025 review (IET/OUP *Intelligent Transportation Infrastructure*) notes that Yazdani (2023) added delays from vehicle-pedestrian interactions, including jaywalking, to the reward — [review, liaf009](https://academic.oup.com/iti/article/doi/10.1093/iti/liaf009/8125227)
- DeCoR (2026 preprint) uses separate vehicle and pedestrian delay terms per crosswalk with L2 aggregation and exponential penalties on extreme delays — [arXiv 2605.21311](https://arxiv.org/pdf/2605.21311)
- Vehicle-only SUMO examples with RL vs actuated: PPO vs fixed-time and actuated ([Zhu et al., arXiv 2112.13817](https://arxiv.org/pdf/2112.13817)). DQN and A2C vs round-robin and feedback control on a Bengaluru intersection ([arXiv 2109.00937](https://arxiv.org/pdf/2109.00937))

### Inferences
- There is no established "multimodal RL baseline". Standard TSC baselines (IDQN, MPLight) are vehicle-only by design.
- The baseline should be run in two flavours: native vehicle-only reward, which shows what a "car-centric RL" does to pedestrians and cyclists, and the same multimodal reward, which tests whether the proposed architecture helps beyond the reward.
- The vehicle-only-reward baseline doubles as a clear demonstration of the multimodal trade-off that the preference-conditioned weights are meant to control.

### Gaps
- No SUMO study was found that reports cyclist delay as a separate class against any RL baseline. The search was not exhaustive (e.g. TR-C/T-ITS full-text keyword searches for "bicycle" and "reinforcement learning" were not done).
- I could not confirm the simulator in Cabrejas-Egea & Connaughton or Magnana et al. from the abstract pages.

---

## Q5. Recent LLM / foundation-model signal-control methods (LLMLight, PromptGAT-type): used as baselines yet, and relevant?

### Takeaway
LLMLight and its successors are compared against the CityFlow RL line. They are CityFlow-only, 4-phase and vehicle-only, and take seconds per decision. PromptGAT is a sim-to-real dynamics-grounding method (with a DQN policy), not a controller baseline. Neither is a sensible baseline for a SUMO multimodal isolated intersection. At most they belong in related work.

### Cited Findings
- LLMLight:
  - Setup: CityFlow, Jinan/Hangzhou/New York datasets, 30 s green + 3 s yellow + 2 s all-red, four phases. Baselines are FixedTime, MaxPressure, MPLight, AttendLight, PressLight, CoLight, Efficient-CoLight, Advanced-CoLight, plus raw LLMs (GPT-4, GPT-3.5, Qwen2, Llama2/3) — [LLMLight arXiv v5](https://arxiv.org/html/2312.16044v5)
  - Limitations: "does not consider the impact of other dynamic factors at the intersection, such as pedestrians and bicycles" — [LLMLight arXiv v5](https://arxiv.org/html/2312.16044v5)
  - Inference latency: 2.52 s (LightGPT Llama3-8B), 3.53 s (Llama2-13B) and 8.60 s (GPT-4) per batch for one intersection — [LLMLight arXiv v5](https://arxiv.org/html/2312.16044v5)
  - Advanced-CoLight "slightly outperforms LLMLight on Hangzhou datasets" but uses neighbour communication. LLMLight wins in the communication-free "fair setting" — [LLMLight arXiv v4](https://arxiv.org/html/2312.16044v4)
- A 2026 follow-up (ProcessLight, process supervision for LLM-based TSC) again treats Advanced-CoLight as a reference RL method — [arXiv 2609.22746](https://arxiv.org/pdf/2609.22746)
- PromptGAT (Da, Gao, Mei, Wei; AAAI-24) extends Grounded Action Transformation with LLM-prompted dynamics. "All the experiments are conducted under a simulation-to-simulation setting", with DQN policies. Code is in the DaRL-LibSignal org — [AAAI OJS](https://ojs.aaai.org/index.php/AAAI/article/view/27758); [arXiv 2308.14284](https://arxiv.org/abs/2308.14284v6)
- A 2026 preprint uses RL from AI feedback (LLM feedback) to balance multiple objectives in urban traffic control. It surfaced in search but was not read — [arXiv 2602.20728](https://arxiv.org/pdf/2602.20728)

### Inferences
- Including LLMLight would require porting to SUMO, extending it to 8 phases and crosswalk/bike states, and running an 8B-13B model per decision. That is a large effort with low reviewer payoff for a CAV-plus-signal paper. A sentence in related work suffices.
- If reviewers ask, the defence is that LLM controllers in this literature are CityFlow, vehicle-only, 4-phase and multi-second-latency, citing LLMLight's own limitation statement.

### Gaps
- LLMLight's venue (believed to be KDD 2025) could not be confirmed from the arXiv HTML, which had a template placeholder.
- I did not survey 2025-2026 T-ITS/TR-C papers to see whether LLM controllers have started to appear as baselines in SUMO multimodal studies. None appeared in the searches run.

---

## Q6. What do reviewers commonly criticise in RL signal-control evaluations?

### Takeaway
The recurring critiques are:
- missing or weak non-RL baselines, especially Max-Pressure and tuned fixed-time or actuated;
- stylised synthetic grids and uncalibrated simulators;
- inconsistent sensing assumptions;
- best-episode cherry-picking;
- per-method tuning asymmetries;
- evaluation on the training distribution only.

When evaluated across MDP families or under incidents, Fixed-time and Max-Pressure can beat DRL.

### Cited Findings
- RESCO: prior work used "custom-made scenarios that were, in many cases, tailored for the evaluated RL algorithm". MA2C's Monaco scenario added "18 synthetic traffic signals" with "non-validated inflated traffic demands". CityFlow is "not rigorously calibrated". "algorithms that claim state-of-the-art performance struggle in realistic traffic scenarios and are often outperformed by a decentralized deep Q-learning approach" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- RESCO on sensing: assumptions vary from full-road sensing (MPLight's code "uses an unbounded sensing radius") to 50 m (FMA2C) or 200 m (IDQN). "previous algorithms are not robust to varying sensing assumptions and non-stylized intersection layouts" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf); [RESCO abstract](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/hash/f0935e4cd5920aa6c7c996a5ee53a70f-Abstract-round1.html)
- RESCO conclusion: "Deep RL methods should give increased attention to hyper-parameter sensitivity". "Synthetic scenarios ... relate poorly to more realistic scenarios" — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- LibSignal: "Traditional transportation methods like MaxPressure can achieve consistent satisfactory performance though it is not the best" — [LibSignal paper](https://arxiv.org/html/2211.10649v2)
- LibSignal travel times (s) on single intersections:

  | Scenario, simulator | IDQN | FRAP | PressLight | MaxPressure | FixedTime (t=30) |
  |---|---|---|---|---|---|
  | Cologne1x1, SUMO | 49.98 | — | 54.54 | 56.91 | — |
  | CityFlow1x1 net, SUMO | 91.72 | 89.92 | 97.55 | 137.93 | 270.70 |

  On networks, MaxPressure 59.55 vs IDQN 60.20 on Cologne1x3-SUMO, and MPLight 96.12 there — [LibSignal paper](https://arxiv.org/html/2211.10649v2)
- Note on LibSignal's own consistency: the text claims IDQN "performs the best in single intersection scenarios", but its Table 4 shows FRAP lower on CityFlow1x1. Its Table 8 uses best-episode selection — [LibSignal paper](https://arxiv.org/html/2211.10649v2) (inconsistency observed in the paper's own tables)
- Task underspecification (NeurIPS 2022): in RESCO-based experiments over a family of intersection MDPs, "the non-RL Fixed time controller and Max pressure controller perform significantly better than all the four DRL controllers". Scores were normalised against "an untuned yet sufficiently performant fixed time controller" — [Jayawardana et al., arXiv 2210.08607 PDF](https://arxiv.org/pdf/2210.08607) (quoted via search snippet of the PDF; the abstract page confirms only the general claim)
- Incident robustness study: IDQN improves travel time by 5.62% over Max-Pressure in the matched base-base setting, but suffers drops of 57.41% and 23.2% in the incident-base and incident-incident settings — [arXiv 2506.13836](https://arxiv.org/pdf/2506.13836); journal version in *European Transport Research Review* — [Springer 2026](https://link.springer.com/article/10.1186/s12544-026-00841-1)
- A multi-agent graph-RL paper is noted for reporting Max-Pressure in only part of its evaluation, which illustrates inconsistent baseline coverage — [arXiv 2311.03756](https://arxiv.org/pdf/2311.03756) (via search summary; not read in full)

### Inferences
- A **Max-Pressure** baseline is the single most expected non-RL comparator in this literature. It appears in RESCO, LibSignal, LLMLight and Advanced-XLight. The current baseline set (SUMO actuated, NEMA dual-ring actuated, joint MPC) lacks it. Max-Pressure is trivial to add for an 8-phase intersection: pick the feasible phase with maximal summed movement pressure, subject to min-green and clearance. A tuned fixed-time (Webster) is also routinely expected.
- An RL baseline trained and tested on one demand profile invites the underspecification critique. Test all methods, including the RL baselines, on held-out demand levels and seeds.
- Because the proposed controller has more information (CAV states, pedestrian and cyclist counts, world model), reviewers can attribute gains to sensing rather than method. This is the RESCO critique, and the "same-information" variant in Q3 pre-empts it.

### Gaps
- I did not find published reviewer reports or editorial guidelines from TR-C or T-ITS. The critiques above are inferred from benchmark and meta-evaluation papers.
- The underspecification quote comes from a search-result snippet of the PDF, not a full read. Exact effect sizes were not extracted.

---

## Q7 (objective). Which 1-3 RL baselines are most appropriate and feasible for a single 8-phase SUMO intersection with pedestrians and cyclists?

### Takeaway
Recommended, in priority order:
1. **IDQN (RESCO / Ault et al. 2020 style DQN)**: the strongest and most consistent single-intersection RL baseline in the SUMO benchmarks.
2. **A pressure-based phase-competition DQN (FRAP/MPLight, which at one intersection collapses to PressLight-style pressure reward on a FRAP network)**: this represents the dominant KDD/CityFlow lineage.
3. **A flat (non-hierarchical) actor-critic on the same state and multimodal reward**: PPO, matching RESCO's IPPO, or a discrete SAC without the CAV layer and world model. It is the "generic DRL" and ablation baseline.

Add **Max-Pressure** as a non-RL anchor regardless.

### Cited Findings
- IDQN is SUMO-native and single-intersection-capable. In RESCO's final-10-episode comparison it beat all other RL methods on every task except Cologne Regional. Single-signal delays: IDQN 21.48 s (Ingolstadt) and 26.05 s (Cologne). IPPO was 19.85 s on Ingolstadt but 55.07 s on Cologne because it was unstable. The best of MPLight/MPLight* was 28.31 s and 28.74 s, and FMA2C 25.36 s and 30.12 s — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- IDQN also leads on LibSignal's Cologne1x1-SUMO (49.98 s vs MaxPressure 56.91 s and PressLight 54.54 s). FRAP leads on CityFlow1x1-in-SUMO (89.92 s vs IDQN 91.72 s and MaxPressure 137.93 s) — [LibSignal paper](https://arxiv.org/html/2211.10649v2)
- IDQN and MPLight converge in about 100 episodes, against about 1,400 for FMA2C and IPPO. That makes DQN-family baselines cheap to train to convergence — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf)
- MPLight is built "on top of the FRAP model" with pressure state and reward. LibSignal ships FRAP and MPLight "adapted for irregular intersections" and runs them in SUMO — [RESCO paper](https://datasets-benchmarks-proceedings.neurips.cc/paper/2021/file/f0935e4cd5920aa6c7c996a5ee53a70f-Paper-round1.pdf); [LibSignal GitHub](https://github.com/DaRL-LibSignal/LibSignal)
- Advanced-MPLight (state-of-the-art pressure RL in the CityFlow line) uses FRAP plus an "advanced traffic state". Its code is CityFlow-only — [arXiv 2112.10107](https://arxiv.org/abs/2112.10107v3); [Advanced_XLight GitHub](https://github.com/LiangZhang1996/Advanced_XLight)
- sumo-rl provides SB3-DQN and RLlib-PPO single-intersection examples (MIT). However, it lacks all-red support and vehicle-class filtering — [sumo-rl GitHub](https://github.com/LucasAlegre/sumo-rl); [traffic_signal.py](https://raw.githubusercontent.com/LucasAlegre/sumo-rl/main/sumo_rl/environment/traffic_signal.py)
- Max-Pressure is included in every major benchmark and is "consistent" — [LibSignal paper](https://arxiv.org/html/2211.10649v2). It can beat DRL under distribution shift — [arXiv 2210.08607](https://arxiv.org/pdf/2210.08607); [arXiv 2506.13836](https://arxiv.org/pdf/2506.13836)

### Inferences
- **Baseline 1: IDQN (must-have).**
  - Why: it is the SUMO benchmark winner, the most defensible "standard RL" choice, cheap to train, and has a published reference implementation and hyperparameters (RESCO/PFRL).
  - How: implement it in the existing env over the same 8-phase action set, with the same masking, min-green and clearance logic. Use RESCO lane features (queue, approaching count, waiting time, approaching speed) within 200 m and the negative total waiting time reward. Also run a variant with the multimodal reward and pedestrian/cyclist features appended.
  - Signal-only, with no residual CAV layer. CAVs run with default car-following, the same as for the actuated baselines.
- **Baseline 2: FRAP-style pressure DQN, labelled "MPLight/FRAP (single-intersection)" (recommended).**
  - Why: it covers the pressure-based lineage reviewers associate with PressLight/MPLight/Advanced-MPLight. FRAP's phase-competition structure handles 8 movement-pair phases naturally. Paired with Max-Pressure it isolates "learned vs rule-based pressure".
  - Lower-effort alternative: a plain DQN with pressure state and reward (PressLight-style). Be explicit that it is a re-implementation.
- **Baseline 3: flat PPO or flat discrete-SAC (optional but valuable).**
  - What: the same observation and preference-weighted multimodal reward as the upper level, but with no hierarchy, no residual CAV control and no world model.
  - Why: it answers "is the hierarchy / CAV layer / world model needed?" and mirrors RESCO's IPPO. PPO is available off the shelf (SB3/RLlib). A flat discrete-SAC is the tightest ablation, but reviewers may read it as an ablation rather than an external baseline, so label it as such.
  - Budget: give it the same environment-step budget as the full method.
- **Not recommended as baselines:**
  - CoLight, MA2C/FMA2C, UniLight, PressLight-as-coordination: network methods, meaningless at one isolated intersection.
  - MetaLight, AttendLight: transfer/universality methods. They fit only if generalisation across intersections is claimed.
  - DynamicLight: a phase-duration method, a different action design. It could be a secondary point of contrast, but has CityFlow code.
  - LLMLight, PromptGAT: CityFlow, 4-phase, vehicle-only, sim-to-real focus.
- **Non-RL completion:** add Max-Pressure and a Webster-tuned fixed-time. Together with the existing SUMO-actuated, NEMA dual-ring actuated and MPC baselines, this covers the reviewer checklist in Q6.
- **Feasibility:** all three RL baselines reuse the existing SUMO environment, phase masks and pedestrian/cyclist metric pipeline. Only the agent and its state/reward adapter change.
  - Training cost estimate: DQN-family converges in about 100 episodes in RESCO, so roughly a fraction of the current 900-episode HRL runs per seed.
  - For 5 seeds × (IDQN native + IDQN multimodal + FRAP/pressure + flat PPO/SAC), compute is dominated by SUMO wall-clock with pedestrians and bicycles.

### Gaps
- I found no published RL baseline that natively models pedestrians and cyclists in SUMO with open code. Every multimodal RL baseline will be a re-implementation.
- How FRAP's phase-pair competition maps onto an 8-phase NEMA ring-barrier with concurrent crosswalks is not covered by the sources. This is a design decision for the implementer: treat each of the 8 phases as an action, or the dual-ring phase pairs.
- I did not check whether any 2025-2026 SUMO paper with CAV-plus-signal joint control has used IDQN/MPLight as a baseline. This would be the closest precedent for the proposed controller's paper.

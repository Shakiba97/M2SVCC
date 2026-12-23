# Vehicle-side (CAV) and joint signal-plus-vehicle control baselines for a hierarchical signal + CAV controller at an isolated intersection

Scope note: research done 12 Dec 2026, about 30 tool calls. Full texts were read for CoTV (arXiv 2201.13143v2), Jayawardana et al. (arXiv 2204.12561), Busch et al. (arXiv 2309.09881), Liu et al. TR-C 2022 (open access), IntersectionZoo (arXiv 2410.15221) and Yang et al. (arXiv 2509.12378). The other papers below come from abstracts, publisher or repository pages, or search summaries, and are marked where that matters.

---

## Q1. Vehicle-side baselines (GLOSA, eco-approach and departure, optimal-control eco-driving, IDM/ACC/CACC): which are used and how are they combined with fixed or actuated signals?

### Takeaway
The usual vehicle-side reference is a "human-like" IDM or SUMO-default driver under fixed-time signals. Model-based eco-driving baselines in use are GLOSA, EAD and Eco-CACC (Yang/Rakha). Learned eco-driving papers report gains against both. Most eco-driving baselines assume fixed-time signals with known SPaT. Actuated signals appear in field EAD work (Hao et al. 2018) and in CoTV, which pairs GLOSA with actuated signals. Our reference driver (IDM + stop-line + GLOSA) behind a CBF filter is therefore already a credible "classical GLOSA/EAD" baseline. It needs to be run on its own under the conventional (actuated/NEMA) signals.

### Cited Findings
- **IDM variants as the naturalistic baseline.** Jayawardana et al. (MIT, eco-driving MARL at a signalized intersection in SUMO) use four baselines:
  - V-IDM: deterministic IDM.
  - N-IDM: IDM plus uniform noise of ±0.2 m/s² on acceleration.
  - M-IDM: IDM with each driver's parameters sampled from Gaussians, giving varied aggressiveness.
  - Eco-CACC: "a model-based trajectory optimization strategy" from Yang, Rakha and Ala, "Eco-cooperative adaptive cruise control…".
  — [Jayawardana et al., arXiv 2204.12561](https://arxiv.org/pdf/2204.12561)
- **Setup and results of that study.**
  - Setup: single-lane 4-way intersection, 250 m approaches, through traffic only, speed limit 15 m/s, deterministic inflow of 800 veh/h, 100% CAV in the base case, pre-timed fixed plan (30 s green, 4 s yellow), TRPO with CTDE.
  - DRL vs V-IDM: fuel −17.76%, emissions −25.38%, speed +19.95%.
  - DRL vs Eco-CACC: only −4.70% fuel and −2.98% emissions, and −1.04% speed (worse).
  - The abstract claims up to 18% fuel and 25% CO2 reduction, and says 25% CAV penetration yields at least 50% of the total benefit when humans are V-IDM.
  — [arXiv 2204.12561](https://arxiv.org/pdf/2204.12561)
- **GLOSA as a joint-control comparator.** CoTV (IEEE T-ITS 2023) uses "GLOSA" as a baseline, "combined with actuated signals, with all vehicles as CAVs". Its other baselines are:
  - "Baseline": static fixed-timing signals with IDM human drivers.
  - "FlowCAV": DRL speed control with static signals.
  — [CoTV, arXiv 2201.13143v2](https://arxiv.org/html/2201.13143v2)
- **SUMO's built-in GLOSA device.** It exists since SUMO 1.9.1. Defaults: minimum slow-down speed 5 m/s, maximum speedFactor 1.1 to reach green. A newer switch-time option (v1.21) makes vehicles aim to arrive just before green, which results in late braking. The common pattern in SUMO GLOSA studies is "no advisory" vs "built-in/classical GLOSA" vs the proposed variant. — [SUMO GLOSA docs](https://sumo.dlr.de/docs/Simulation/GLOSA.html), via search summary
- **One adaptive-frequency GLOSA RL paper** uses "the traditional GLOSA algorithm used by SUMO" as a comparison point. — [arXiv 2306.04660](https://arxiv.org/pdf/2306.04660), search summary only
- **Eco-approach and departure (EAD), UC Riverside line (Barth, Boriboonsomsin, Wu, Hao, Xia).**
  - A USDOT summary reports that the UCR EAD algorithm showed up to 18% fuel savings at a connected-vehicle testbed. An FHWA evaluation estimated EAD saves under about 1% of fuel over an average trip. — [energy.gov EAD article](https://www.energy.gov/eere/vehicles/articles/experimental-evaluation-eco-driving-strategies-0); [FHWA-HRT-15-011](https://www.fhwa.dot.gov/publications/research/operations/15011/15011.pdf) (search summary; I did not open these documents to confirm which figure comes from which)
  - EAD for actuated signals: Hao, Wu, Boriboonsomsin, Barth, "Eco-approach and departure (EAD) application for actuated signals in real-world traffic", IEEE T-ITS 20(1):30–40. A field test ran on El Camino Real (Palo Alto): 1.7 miles, all intersections fitted with DSRC RSUs. — [Liu et al. 2022 reference list](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1); field-test description via [search summary](https://escholarship.org/content/qt85z0g65g/qt85z0g65g_noSplash_55df23a97b1e1ef5ff8ad1ffb216daab.pdf)
  - Mixed traffic: Wang, Wu, Barth, "Cooperative eco-driving at signalized intersections in a partially connected and automated vehicle environment", IEEE T-ITS 21(5):2029–2038, 2019. — [Liu et al. 2022 refs](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)
- **How Liu et al. (TR-C 2022) group individual speed-guidance systems.** They list GLOSA (Stevanovic 2013; Li 2014a; Stebbins et al. 2017, TR-C 82) and EAD (Altan 2017; Hao 2018; Wang 2019). They say these "are dedicated to an individual vehicle rather than vehicle platoon(s)". They also note that corridor trajectory planners (Asadi & Vahidi 2010; Kamal 2012; HomChaudhuri 2016) assume exogenous signal timings and "lack signal optimization". — [Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)
- **Optimal-control eco-driving references used as model-based baselines:**
  - HomChaudhuri, Vahidi, Pisu (fuel-economy MPC).
  - Sun, Shen, Moura, "Robust optimal eco-driving".
  - Jiang et al. 2017, reporting 2.02–58.01% fuel reduction.
  - Ma et al. 2017, parsimonious shooting heuristic.
  — [arXiv 2204.12561 refs](https://arxiv.org/pdf/2204.12561); [Wu & Qu 2022 review](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)
- **SUMO CACC model.** It is based on Milanés & Shladover (2014), Xiao, Wang & van Arem (2017) and Xiao et al. (2018). Its modes are speed control, gap control, gap-closing (switches at a time gap of 1.5–2 s) and collision avoidance (added in TransAID; Porfyri et al. 2018). The model page warns that it "is known to produce collisions at the default 1 s step length". A separate SUMO ACC model page exists. — [SUMO CACC docs](https://sumo.dlr.de/docs/Car-Following-Models/CACC.html)
- **Hybrid RL eco-driving.** Bai, Hao, Shangguan, Cai, Barth, IEEE T-ITS 2022, combine a rule-based driving manager with a DRL policy, tested in a Unity simulator with mixed traffic. They report −12.70% energy and −11.75% travel time vs a "state-of-the-art model-based Eco-Driving approach". — [arXiv 2201.07833](https://arxiv.org/abs/2201.07833)
- **Safe CBF-RL GLOSA (platoon-centric, MAPPO + differentiable CBF-QP, fixed-time arterial).** The baselines are:
  - PureHDV: IDM, no GLOSA.
  - NEcoSA: a PID nominal controller with a CBF filter and no RL. This is structurally the same as our "residual off" case.
  - HeuSSA: a shooting-heuristic planner.
  - RL-SoftSafe: safety by reward shaping only.
  - RL-CE: a feasible speed region.
  - RL-Selfish: vehicle-centric reward.
  — [Yang et al., arXiv 2509.12378](https://arxiv.org/html/2509.12378)
- **Reviews.**
  - Wu & Qu (JICV 2022) split isolated-intersection CAV work into trajectory planning under given signals and joint control. Their typical baselines: FCFS, fixed-time, conventional adaptive, HDV traffic. They note "most studies compare only against basic models". — [Wu & Qu 2022](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)
  - Systematic review of dynamic eco-driving near signals. — [TRID 1682885](https://trid.trb.org/View/1682885)
  - Hybrid/plug-in hybrid eco-driving + energy-management review (Applied Sciences 2023). — [MDPI 2076-3417/13/8/5035](https://mdpi.com/2076-3417/13/8/5035)

### Inferences
- Three baseline layers are the de facto standard on the vehicle side:
  1. A human-like driver: IDM or SUMO-default Krauss, optionally noisy or heterogeneous.
  2. A rule- or model-based eco-driver: GLOSA, EAD or Eco-CACC.
  3. A learned eco-driver.

  Our setup can produce all three internally: SUMO-driven vehicles; reference driver (IDM + GLOSA) + CBF with no residual; full residual SAC.
- Running the reference driver (IDM + stop-line + GLOSA) + CBF under SUMO-actuated or NEMA signals reproduces CoTV's "GLOSA + actuated" baseline. It is also the closest in-house analogue to EAD for actuated signals (Hao et al. 2018). With actuated signals, the GLOSA target arrival time depends on a predicted switch time. That prediction error is a known weakness of GLOSA/EAD under actuation, and it is a fair point to show.
- SUMO's CACC/ACC car-following models are a cheap "automation without eco-driving" baseline. Two caveats: the CACC model needs a sub-second step length, and it has no SPaT awareness. It is optional rather than expected.
- Eco-CACC (Yang/Rakha) is the model-based eco-driving baseline used by the MIT line. Reimplementing it would add credibility, but our GLOSA reference already fills the "model-based eco-driver" slot.

### Gaps
- I did not open the Xia/Boriboonsomsin/Barth/Wu EAD papers. The exact EAD algorithm (trajectory types, the per-intersection 18% figure) is from a USDOT summary only.
- I found no open-source SUMO implementation of EAD or Eco-CACC in this pass. The SUMO GLOSA device is the only built-in model-based eco-driving baseline found.
- I did not verify how SUMO's GLOSA device predicts switch times for actuated or NEMA controllers. It may use only the currently scheduled switch, which under actuation can still be extended.

---

## Q2. Joint signal + vehicle control by optimization or MPC (Feng 2015, Guler 2014, Li 2014, Xu, Yu 2018, platoon-based, bi-level): which are reproducible baselines?

### Takeaway
The canonical optimization-based joint controllers at an isolated intersection are:
- Li, Elefteriadou & Ranka 2014 (TR-C 49).
- Yang, Guler & Menendez 2016 (TR-C).
- Feng, Yu & Liu 2018 (TR-C 89).
- Yu et al. 2018 (TR-B 112, MILP).
- Xu et al. (IEEE T-ITS 20(4), two-step cooperative method).
- Guo et al. 2019 (TR-C 98, DP + shooting heuristic).
- Niroumand et al. 2020 (white phase, mixed autonomy).
- Liu et al. 2022 (TR-C 134, single-layer MILP).

Feng et al. 2015 is a connected-vehicle signal-only DP controller, not a joint one. None of these ship code as far as I found. Most compare against actuated or Webster fixed-time control, and only Liu et al. 2022 re-implements a prior joint method (Xu et al.) as a baseline. Our MILP-based multi-scale MPC already fills this slot, so there is no need to reimplement Yu or Xu.

### Cited Findings
- **Feng, Head, Khoshmagham, Zamanipour 2015**, "A real-time adaptive signal control in a connected vehicle environment", TR-C 55:460–473.
  - Method: DP-based phase allocation (an improvement on COP). It estimates unequipped vehicles to build an arrival table.
  - Evaluation: VISSIM, a real intersection, varied penetration rates and demand levels, compared against well-tuned fully actuated control. It beats actuated control above a penetration threshold; the value was not retrieved.
  — [U. Arizona record](https://experts.arizona.edu/en/publications/a-real-time-adaptive-signal-control-in-a-connected-vehicle-enviro/); [TRID](https://trid.trb.org/View/1393159)
- **Yu, Feng, Liu, Ma, Yang 2018**, "Integrated optimization of traffic signals and vehicle trajectories at isolated urban intersections", TR-B 112:89–112.
  - Method: MILP. Vehicles form platoons that pass without stopping. Only the platoon leader's trajectory is optimized; followers use Newell car-following.
  - Results: beats vehicle-actuated control on capacity, delay and CO2.
  — [EconPapers](https://econpapers.repec.org/RePEc:eee:transb:v:112:y:2018:i:c:p:89-112); [Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)
- **Xu, Ban, Bian, Li, Wang, Li, Li**, "Cooperative method of traffic signal optimization and speed control of connected vehicles at isolated intersections", IEEE T-ITS 20(4):1390–1403 (online 2018). Two layers: roadside signal optimization and onboard speed control. Objectives: fuel and travel time. — [ORNL record](https://impact.ornl.gov/en/publications/cooperative-method-of-traffic-signal-optimization-and-speed-contr/); [Liu et al. 2022 refs](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)
- **Li, Elefteriadou, Ranka 2014**, "Signal control optimization for automated vehicles at isolated signalized intersections", TR-C 49:1–18. — [Liu et al. 2022 refs](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1); [library record](https://bvbvf1.bib-bvb.de/vufind/PrimoRecord/cdi_proquest_miscellaneous_1660093286)
  - Follow-on work from the same group (Pourmehrab, Elefteriadou, Ranka, Martin-Gasulla; arXiv 2017, later IEEE T-ITS 2020): 38–52% lower average travel time than conventional actuated control. — [arXiv 1707.01748](https://arxiv.org/abs/1707.01748v1)
- **Yang, Guler, Menendez 2016**, "Isolated intersection control for various levels of vehicle technology: Conventional, connected, and automated vehicles", TR-C. It extends a connected-vehicle signal algorithm to mixed conventional, connected and automated vehicles. — [Penn State record](https://pure.psu.edu/en/publications/isolated-intersection-control-for-various-levels-of-vehicle-techn/)
- **Liu et al.'s taxonomy of the joint-control literature (TR-C 2022):**
  - Joint control is usually cast as bi-level optimization solved iteratively (Li 2014b; Yang 2016; Xu 2018; Feng 2018; Guo 2019b; Niroumand 2020; Liu 2021).
  - Signal parameters are found by enumeration (Li 2014b; Xu 2018; Liu 2021) or forward/backward recursion (Feng 2018; Guo 2019b).
  - Signals are "not explicitly optimized" in Li 2014b, Yang 2016 and Yu 2018.
  - Trajectory simplifications: rule-based trajectory patterns (Li 2014b, Yang 2016); only the platoon leader is controlled (Feng 2018, Yu 2018); each vehicle is optimized individually (Xu 2018).
  - Receding horizon is used in Li 2014b, Yang 2016 and Feng 2018. Niroumand 2020 updates trajectories more often than signals.
  — [Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)
- **Liu, Zhao, Hoogendoorn, Wang 2022** (TR-C 134:103459, CC BY 4.0, DOI 10.1016/j.trc.2021.103459), single-layer MILP for signals and platoon accelerations. Their comparison is a clean template:
  - Case I: Webster signal + IDM vehicles.
  - Cases II–IV: Webster, capacity-factor-maximization or delay-minimization signals, each with optimized trajectories (signal-optimization + trajectory-optimization two-layer).
  - Case V: Xu et al. 2018 joint method.
  - Case VI: the proposed method.
  - Metrics: throughput, delay, fuel (Kamal model) and HC emissions (VT-Micro).
  - Case VI vs Case I: throughput 46 vs 32 veh/cycle, delay 31.04 vs 38.76 s/veh, fuel 0.0739 vs 0.0814 ml/m.
  - Case V (Xu et al.) has the lowest fuel (0.0692 ml/m), but it excludes stopping vehicles.
  - Main limitation: computation time.
  - The paper also argues that ignoring pedestrians, cyclists and human drivers "challenges the realistic applications" of signal-free cooperative controllers.
  — [Liu et al. 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)
- **Other joint-control approaches:**
  - Guo et al. 2019, "Joint optimization of vehicle trajectories and intersection controllers with connected automated vehicles: Combined dynamic programming and shooting heuristic approach", TR-C 98:54–72. — [Liu refs](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1). The Wu & Qu review reports up to 35.72% lower travel time and 31.5% lower energy for it. — [Wu & Qu](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)
  - Hao et al. 2023 (TR-C), MILP for lane-allocation-free intersections. — [arXiv 2008.10239](https://arxiv.org/pdf/2008.10239v1)
  - CIVIC-E² (Hou et al.), two-level energy minimization of signal timing plus approach speed. — [OSTI 1426638](https://www.osti.gov/biblio/1426638)
  - Hu, Smith, Goldstein (CMU), cooperative slow-down of selected vehicles to improve signal timing. — [CMU](https://www.ri.cmu.edu/app/uploads/2019/07/split_iros.pdf)
- **Benchmarking state of the field.** Wu & Qu say the field lacks "widely recognized benchmarks". Few studies compare against state-of-the-art models "partly because reproducing others' work is hard". Computation time is reported without complexity analysis. Sequential decomposition sacrifices optimality, and many platoon/AIM methods assume 100% CAV. — [Wu & Qu 2022](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)
- **Survey.** Guo, Li, Ban 2019, "Urban traffic signal control with connected and automated vehicles: A survey", TR-C 101:313–334. — [Liu refs](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)

### Inferences
- In the joint-optimization literature the expected comparators are:
  1. Actuated control (Feng 2015, Yu 2018, Pourmehrab).
  2. Webster or other optimized fixed-time control paired with human-like car-following (Liu 2022, Case I).
  3. Signal optimization + trajectory optimization done sequentially (Liu 2022, Cases II–IV). This is the "decoupled" ablation.
  4. Rarely, one prior joint method (Xu 2018 in Liu 2022).

  Our MILP MPC covers item 4 by class. We should still cite it explicitly as representing the Yu 2018 / Liu 2022 family, and we should report its solve time per decision next to the RL inference time.
- No optimization paper found includes pedestrians and cyclists in the joint optimization. Liu et al. flag this as a limitation of cooperative controllers. Our multimodal setting therefore lacks a direct published baseline, which justifies building in-house baselines rather than reimplementing a car-only MILP.
- Reproducibility: Liu et al. 2022 is open access with a complete MILP formulation and is the most reimplementable. Yu 2018 and Xu 2018 are paywalled and, as far as I found, have no public code.

### Gaps
- "Guler et al. 2014" is presumably Guler, Menendez, Meier, "Using connected vehicle technology to improve the efficiency of intersections", TR-C 46, 2014. Searches did not surface a page confirming the citation details. Verify before citing.
- I could not match "Yang/Jayakrishnan". The closest verified match is Yang, Guler, Menendez 2016.
- I did not retrieve exact delay or fuel numbers for Feng 2015, Yu 2018 or Xu 2018, or Feng 2015's penetration threshold.
- I found no GitHub/SUMO implementations of these optimization-based joint controllers.

---

## Q3. Joint control by RL/MARL: which papers learn both signal timing and vehicle speeds or eco-driving, and what baselines and ablations do they report?

### Takeaway
The best-documented learned joint controllers are CoTV (T-ITS 2023; SUMO + Flow, PPO, open code) and Busch et al. 2023 (SUMO + RESCO scenarios, IPPO, open code). Both report the same decomposition:
- a no-control or fixed baseline,
- signal-only RL (with human-driven vehicles),
- vehicle-only RL (with static signals),
- the joint controller,
- plus an independent-vs-cooperative training ablation.

Recent hierarchical variants are close to our architecture: hierarchical SAC (Ma et al. 2025), hierarchical PPO (SVCC-HPPO, IET ITS 2026), and HONEST-CAV (IEEE IV 2026, MARL signal + EAD). They use signal-only and trajectory-only baselines.

### Cited Findings
- **CoTV** (Guo, Cheng, Wang; IEEE T-ITS 24(10), 2023). Multi-agent PPO with parameter sharing; one traffic-light agent and one CAV agent per approach (the closest CAV). — [arXiv 2201.13143v2](https://arxiv.org/html/2201.13143v2); [dblp](https://dblp.uni-trier.de/rec/journals/tits/GuoCW23.html)
  - Baselines:
    - Baseline: fixed signals, IDM humans.
    - PressLight: DQN signal-only, 0% CAV.
    - FlowCAV: DRL vehicle-only, static signals.
    - GLOSA: with actuated signals, 100% CAV.
  - Ablations:
    - I-CoTV: independent training, no shared state/action.
    - M-CoTV: action-dependent MARL.
    - CoTV*: controls all CAVs rather than the closest one. Training time for Dublin: 2.37 h vs 1.33 h.
    - A 0% penetration check.
  - Metrics: travel time, delay, fuel (l/100 km), CO2 (g/km) with HBEFA3/PC_G_EU4, and TTC (SUMO 3 s threshold).
  - Results: averaged over 18 episodes; no seeds or significance tests reported.
  - Dublin vs Baseline: travel time −29.61%, fuel −27.41%, TTC events −83.84%. The 1x6 grid: travel time −27.15%.
  - Safety: no hard safety constraint. Episodes involving collisions get low reward and are discarded. Action is acceleration in [−3, 3] m/s².
  - Code: [github.com/Guojyjy/CoTV](https://github.com/Guojyjy/CoTV)
- **Busch et al. 2023** (TU Dresden), "Deep RL for the Joint Control of Traffic Light Signaling and Vehicle Speed Advice". — [arXiv 2309.09881](https://arxiv.org/pdf/2309.09881)
  - Method: IPPO (RLlib) on 11 RESCO-based SUMO scenarios.
  - Ablation chain:
    - TLC: signal-only with loop-detector-like state.
    - TLC+V2X: signal-only with vehicle-level state.
    - TLC+V2X+VSA: adds a speed-advice agent that changes lane-leader speed limits by ±10% every 5 s.
  - Result: joint control reduced delay vs signal-only in 8 of 11 scenarios. Single-intersection delays:
    - Low demand: 1.55 → 1.44 → 1.36 s.
    - Moderate demand: 5.48 → 3.66 → 3.47 s.
    - High demand: 9.95 → 10.05 → 9.26 s.
  - Statistics: 5 training seeds, mean ± std over runs, minimum over episodes.
  - Emissions: CO2 differences were "minimal", so emissions were not reported.
  - Code: [github.com/robvoe/RELESAS](https://github.com/robvoe/RELESAS)
- **Ma, Li, Liang, Tang 2025**, J. South China Univ. Tech. 53(12). Hierarchical SAC: a signal layer (phase duration) and a trajectory layer (acceleration), shared reward (efficiency, safety, fuel), asynchronous training to handle different decision intervals, SUMO. — [SciOpen](https://www.sciopen.com/article/10.12141/j.issn.1000-565X.240549) (abstract only)
  - Baselines: mathematical programming, signal-only, trajectory-only.
  - Fuel: −24.24%, −5.39% and −22.23% against those three baselines respectively.
  - Robustness: deviation within 5% under observation noise.
  - Structurally this is the closest published analogue to our controller.
- **HONEST-CAV** (Zhang, Wan, Hao, Boriboonsomsin, Barth, Liu, Ucar, Wu; arXiv 2602.18740, accepted IEEE IV 2026). — [arXiv 2602.18740](https://www.arxiv.org/abs/2602.18740)
  - Method: VDN MARL cycle-based signal timing, plus SPaT prediction and an ML trajectory planner for EAD.
  - Setup: 4x4 real network, mixed traffic.
  - Baseline: Webster only. It also compares with and without the trajectory planner, and varies CAV penetration and powertrain type.
  - Results at 60% CAV: speed +7.67%, fuel −10.23%, idling −45.83%. No code.
- **SVCC-HPPO** (Wu et al., IET Intelligent Transport Systems 2026). Hierarchical PPO with parallel actors for signal timing and CAV trajectories in mixed traffic. — [IET ITS](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/itr2.70147). The page returned 403, so only the search snippet is available; baselines unknown.
- **Other joint RL formulations:**
  - Stackelberg-game MARL: the signal is the leader and CAV platoons are followers, in mixed traffic (Physica A 2024). — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0378437124007994)
  - MADQN for CAV trajectories plus adaptive phase adjustment (ASCE J. Transp. Eng. A). — [ASCE](https://ascelibrary.org/doi/10.1061/JTEPBS.TEENG-9621)
  - Hierarchical DRL for signals and platoon trajectories. — [ResearchGate listing](https://www.researchgate.net/publication/417280903_Hierarchical_joint_optimization_of_traffic_signals_and_vehicle_trajectories_at_intersections_via_deep_reinforcement_learning) (no details retrieved)
- **IntersectionZoo** (ICLR 2025, MIT/ETH). An eco-driving MARL benchmark in SUMO: 16,334 intersections from 10 US cities, about 1M scenarios.
  - Algorithms: PPO, DDPG, MAPPO (centralized critic), GCRL, against calibrated IDM humans.
  - Signals: fixed-time, with the plan chosen by exhaustive search.
  - Metrics: CO2 benefit and a throughput check (benefit set to 0 if throughput drops).
  - Penetration: 1/3 of vehicles for in-distribution runs; the dataset spans 10–100%.
  - Statistics: 4 seeds.
  - Code: [github.com/mit-wu-lab/IntersectionZoo](https://github.com/mit-wu-lab/IntersectionZoo/). Paper: [arXiv 2410.15221](https://arxiv.org/html/2410.15221v1); [ICLR 2025](https://proceedings.iclr.cc/paper_files/paper/2025/hash/bb63841e1ad12370a34504f15c60db4f-Abstract-Conference.html)
- **RESCO** (Ault & Sharon, NeurIPS 2021 datasets track). The standard signal-RL benchmark in SUMO. Non-learning baselines: Fixed Time, Greedy, Max Pressure. Learned: IDQN, IPPO, MPLight, MPLight*, FMA2C. — [paper](https://people.engr.tamu.edu/guni/papers/NeurIPS-signals.pdf); [GitHub](https://github.com/UnivOfAlabama-BittleResearchGroup/RESCO)
  - Busch et al. could reproduce RESCO results only "approximately, but not fully". — [arXiv 2309.09881](https://arxiv.org/pdf/2309.09881)

### Inferences
- The baseline set reviewers expect for a learned joint controller is a 2×2 factorial plus references:

  | | Conventional signal | Learned signal |
  |---|---|---|
  | **Human-like vehicles** | status quo | signal-only RL |
  | **Learned / eco vehicles** | eco-driving-only | joint |

  Add model-based references: GLOSA with actuated signals, and an optimization-based joint method. CoTV, Busch et al. and Ma et al. 2025 all report this decomposition. We currently cover the status quo (actuated/NEMA + SUMO vehicles), the joint model-based reference (MPC MILP) and the full HRL. The signal-only-RL and eco-driving-only cells are missing.
- A fair signal-only baseline is the upper SAC retrained with SUMO-driven vehicles. CoTV trains PressLight separately, and Busch's TLC agent is trained separately. Simply swapping our trained upper policy onto SUMO vehicles mixes two effects: the value of the vehicle layer and the distribution shift. If retraining is too expensive, report both, clearly labelled.
- A fair eco-driving-only baseline is the lower SAC (residual + CBF) retrained or fine-tuned under SUMO actuated or NEMA signals. This is the FlowCAV analogue.
- An "independent vs coordinated" ablation (CoTV's I-CoTV) is a recurring reviewer expectation for multi-agent and hierarchical designs. In our setting: train the two levels separately and then compose them, vs joint training. Also: the lower level receives the upper level's planned phase or SPaT, vs only the current signal state.
- Of the open-source learned joint baselines that run on SUMO, CoTV is the only one with simultaneous per-CAV acceleration control. It is built on Flow (multi-intersection grids, PPO) and would need porting to our single intersection, turning movements and multimodal demand. The Flow dependency and its SUMO version compatibility may make this costly; I did not test it.

### Gaps
- I could not access the full text of SVCC-HPPO (403) or Ma et al. 2025 (abstract only), so their ablations, seeds and penetration levels are unknown.
- I did not find a learned joint controller that models pedestrians and cyclists explicitly. Our multimodal joint setting appears unbenchmarked; this is an absence of evidence from roughly 10 searches, not proof.
- I did not open the Stackelberg MARL or MADQN papers to extract their baselines.

---

## Q4. Safe-RL baselines for vehicle control (CBF safety filters, shielding, Lagrangian constrained RL): are they compared against, and how?

### Takeaway
In CAV intersection RL, safety alternatives are compared as separate baselines: reward-shaping-only ("soft safety"), feasible-set or projection methods, PPO-Lagrangian or CPO, and a CBF filter. "No shield vs shield" collision rates are the standard evidence. Joint signal-CAV RL papers mostly do not do this. CoTV just discards collision episodes, which leaves an obvious place for our CBF to make a difference.

### Cited Findings
- **Safety alternatives in a CBF-QP RL GLOSA study.** Yang et al. (arXiv 2509.12378) compare RL-SoftSafe (reward shaping) and RL-CE (feasible speed region) against CBF-QP RL.
  - Safety metrics: minimum distance to the leading vehicle, minimum TTC, number of collisions, minimum distance to a red light, time to light, red-light violations.
  - Energy: about 7431 (±247) kJ platoon energy, a 24.1% improvement vs 14.5% for the heuristic and 12.5% for RL-CE, at 40% CAV.
  - Collisions and red-light violations: 0 in the regular scenario and under extreme disturbances.
  - Statistics: 5 seeds, mean ± std, no tests.
  - Not compared: a classical GLOSA baseline and PPO-Lagrangian. Also no CBF-off ablation of the proposed method.
  — [arXiv 2509.12378](https://arxiv.org/html/2509.12378)
- **Safe-layer eco-driving.** A safe DRL eco-driving method for connected EVs at a signalized intersection adds a safe layer that prevents red-light violations in both training and deployment, with a dedicated constraint for the sparse, delayed red-light penalty. — [Springer, Automotive Innovation 2025](https://link.springer.com/article/10.1007/s42154-025-00362-y) (abstract via search)
- **Shield vs no shield.** A CBF safety shield on MARL for CAVs cut collisions from about 60–80% of evaluation episodes (no shield) to about 3%. — [arXiv 2309.11057](https://arxiv.org/pdf/2309.11057) (search summary)
- **CBF-informed reward shaping.** In MARL (MAPPO) at a four-way multi-lane intersection, it was compared with distance-based and TTC-based safety terms and gave more stable learning. — [arXiv 2605.16894](https://arxiv.org/pdf/2605.16894) (search summary)
- **Lagrangian and constrained baselines:**
  - BAP-SRL uses PPO-Lagrangian as its baseline and notes gradient conflicts between constraints. — [arXiv 2601.21679](https://arxiv.org/pdf/2601.21679)
  - Parallel constrained policy optimization at an unsignalized intersection is compared with CPO and PPO. — [arXiv 2003.01303](https://arxiv.org/pdf/2003.01303)
  - A CBF-QP safety checker plus constrained MARL, including a red-light-running hazard vehicle. — [arXiv 2210.02300](https://arxiv.org/pdf/2210.02300)
  (all via search summary)
- **CoTV** has no hard safety constraint: collision episodes get low reward and are discarded. It measures safety by TTC < 3 s events. — [arXiv 2201.13143v2](https://arxiv.org/html/2201.13143v2)

### Inferences
- For our controller, the expected safety ablations are:
  1. Residual SAC without the CBF at deployment (same trained policy, filter removed), reporting collisions, red-light violations, minimum TTC and minimum gap. This shows what the filter prevents.
  2. A policy trained without the CBF, with safety only in the reward (RL-SoftSafe). This shows whether the filter changes what is learned.
  3. Optional: PPO- or SAC-Lagrangian with cost constraints, as a constrained-RL alternative.
- In addition, report how often and how much the filter intervenes: the share of steps where the CBF modifies the action, and the mean |Δa|. This shows the residual policy is not "mostly overridden". I found no transportation source that standardizes this metric, so it is my recommendation.
- A caveat for SUMO: unless speed-mode checks are disabled, SUMO's own safe-speed logic may silently prevent collisions in a "no-CBF" ablation. The ablation must specify the TraCI speed mode, or it will understate what the CBF contributes.
- The "reference + CBF, no residual" configuration we already have corresponds to Yang et al.'s NEcoSA baseline (a nominal controller with a CBF filter and no RL).

### Gaps
- I found no joint signal-CAV RL paper that ablates a CBF filter. The safe-RL comparisons above are all vehicle-only.
- Several safe-RL claims (2309.11057, 2601.21679, 2210.02300) come from search summaries, not full texts.

---

## Q5. Evaluation practice: metrics, number of random seeds, statistical tests, penetration-rate sweeps

### Takeaway
The field reports delay or travel time, fuel/energy/CO2, throughput, stops or idling, and sometimes TTC. Seed counts are small: 4–5 training seeds, or around 18 evaluation episodes. Results are reported as mean ± std, and no paper I examined used formal significance tests. Penetration-rate sweeps (0/10/20/25/50/75/100%) are near-universal for CAV papers even when the main case is 100% CAV.

### Cited Findings
- **Seeds and statistics by paper:**
  - CoTV: "averaged from eighteen episodes", no seed count, no tests. — [arXiv 2201.13143v2](https://arxiv.org/html/2201.13143v2)
  - Busch et al.: 5 training seeds, mean ± std over runs, minimum over episodes. They note the alternative of "multiple test runs of the best obtained model" when the work is an application. — [arXiv 2309.09881](https://arxiv.org/pdf/2309.09881)
  - IntersectionZoo: 4 random seeds per algorithm, histograms, no CIs or tests. The best policy is selected on rewards, throughput and emissions. — [arXiv 2410.15221](https://arxiv.org/html/2410.15221v1)
  - Yang et al. (safe GLOSA): 5 seeds, mean ± std, no tests. — [arXiv 2509.12378](https://arxiv.org/html/2509.12378)
- **General RL guidance.** Few-seed point estimates are unreliable; the recommendation is interval estimates (stratified bootstrap CIs) and robust aggregates such as IQM (Agarwal et al., NeurIPS 2021, "Deep RL at the Edge of the Statistical Precipice"). — [arXiv 2108.13264](https://arxiv.org/abs/2108.13264) (canonical reference; not re-fetched this session)
- **Task underspecification.** A related traffic-RL paper argues that evaluating DRL on a narrowly specified task can mislead. — [arXiv 2210.08607](https://arxiv.org/pdf/2210.08607) (title only seen in search)
- **Metrics by paper:**
  - CoTV: travel time, delay, fuel, CO2, TTC.
  - Liu 2022: throughput, delay, fuel (Kamal), HC emissions (VT-Micro).
  - HONEST-CAV: speed, fuel, idling time.
  - Jayawardana: fuel, emissions, average speed, from SUMO's emission model. The authors warn that SUMO emission-model inefficiencies inflate emission gains relative to fuel gains.
  - IntersectionZoo: neural emission models that replicate MOVES.
  - Wu & Qu add riding comfort, near-crash safety and computation time, and criticize reporting computation time only in absolute terms.
  — [CoTV](https://arxiv.org/html/2201.13143v2); [Liu 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1); [HONEST-CAV](https://www.arxiv.org/abs/2602.18740); [Jayawardana](https://arxiv.org/pdf/2204.12561); [IntersectionZoo](https://arxiv.org/html/2410.15221v1); [Wu & Qu](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)
- **Penetration sweeps:**
  - Jayawardana: 25–100%, zero-shot transfer of the 100%-trained policy. — [arXiv 2204.12561](https://arxiv.org/pdf/2204.12561)
  - CoTV: several penetration rates, with a 0% check. — [CoTV](https://arxiv.org/html/2201.13143v2)
  - IntersectionZoo: 10/20/50/75/100%. — [arXiv 2410.15221](https://arxiv.org/html/2410.15221v1)
  - HONEST-CAV: varied penetration, headline result at 60%. — [arXiv 2602.18740](https://www.arxiv.org/abs/2602.18740)
  - Feng 2015: varied connected-vehicle penetration vs actuated control. — [U. Arizona](https://experts.arizona.edu/en/publications/a-real-time-adaptive-signal-control-in-a-connected-vehicle-enviro/)
  - Yang et al.: 20% and 40% CAV. — [arXiv 2509.12378](https://arxiv.org/html/2509.12378)
- **Powertrain.** HONEST-CAV varies powertrain type as a sensitivity factor. — [arXiv 2602.18740](https://www.arxiv.org/abs/2602.18740)

### Inferences
- Bar to clear for a credible paper in this sub-field:
  - At least 5 training seeds per learned controller (upper SAC, lower SAC, HRL, and the signal-only and eco-only retrained baselines).
  - Evaluation on a common set of held-out demand/traffic seeds that is identical across controllers.
  - Paired comparisons: per-traffic-seed differences, Wilcoxon signed-rank or paired bootstrap 95% CIs.
  - Optionally IQM across seeds.

  This would already exceed CoTV, Busch, IntersectionZoo and Yang et al., none of which used significance tests.
- Report energy separately for petrol (fuel, CO2) and electric (kWh, with regeneration) vehicles. Eco-driving optima differ by powertrain, and HONEST-CAV treats powertrain as a factor.
- Report pedestrian and cyclist delay alongside vehicle metrics. Cite the absence of vulnerable road users in prior joint controllers as a motivation (Liu et al. 2022 flag it).
- Report the controller's per-decision computation time next to the MPC's solve time. RL's advantage in real-time inference is a standard argument against MILP baselines (Liu 2022 names computation time as its main limitation).
- Gridlock or outlier exclusion must be applied symmetrically across controllers, and the number of dropped runs per controller should be reported. This is consistent with the project's existing evaluation rule.

### Gaps
- I found no paper in this sub-field that uses formal hypothesis tests. That is a gap in the literature, not a missing citation.
- No standard set of safety-surrogate thresholds beyond SUMO's TTC < 3 s (CoTV) was found.

---

## Q6. Which ablations are expected to show the value of each part of a hierarchical joint controller (signal policy only, vehicle policy only, no safety filter, no world model/lookahead)?

### Takeaway
Every published joint controller I examined reports at least signal-only and vehicle-only variants. Cooperative-vs-independent training (CoTV), the state-information level (Busch: TLC → TLC+V2X → TLC+V2X+VSA) and the trajectory-planner on/off switch (HONEST-CAV) are the next most common. Safety-filter and lookahead/world-model ablations are rare in joint work but standard in safe-RL and model-based-RL work, so reviewers from those communities will expect them.

### Cited Findings
- **Signal-only and vehicle-only comparisons appear in:**
  - CoTV: PressLight = signal-only; FlowCAV = vehicle-only; GLOSA + actuated. — [arXiv 2201.13143v2](https://arxiv.org/html/2201.13143v2)
  - Ma et al. 2025: signal-only, trajectory-only, mathematical programming. — [SciOpen](https://www.sciopen.com/article/10.12141/j.issn.1000-565X.240549)
  - Liu et al. 2022: Webster + IDM (signal-only), signal-opt + trajectory-opt in sequence, Xu 2018 joint. — [Liu 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1)
  - Busch: TLC vs TLC+V2X vs TLC+V2X+VSA. — [arXiv 2309.09881](https://arxiv.org/pdf/2309.09881)
- **Coordination ablations.** CoTV has I-CoTV (independent) and M-CoTV (action-dependent), plus control of all CAVs vs only the closest. Busch found that controlling only lane leaders and using incremental advice outperformed controlling all vehicles. — [CoTV](https://arxiv.org/html/2201.13143v2); [Busch](https://arxiv.org/pdf/2309.09881)
- **Component on/off.** HONEST-CAV compares with and without its ML trajectory planner. — [arXiv 2602.18740](https://www.arxiv.org/abs/2602.18740)
- **Safety and reward ablations.** Yang et al. compare CBF vs reward-shaping safety, and platoon-centric vs selfish reward. — [arXiv 2509.12378](https://arxiv.org/html/2509.12378)
- **Robustness.** Ma et al. 2025 test observation-noise robustness (deviation within 5%). — [SciOpen](https://www.sciopen.com/article/10.12141/j.issn.1000-565X.240549)

### Inferences
Expected ablation set for our HRL, in priority order:
1. **Signal-only:** upper SAC retrained with SUMO-driven vehicles.
2. **Vehicle-only:** lower SAC (residual + CBF) under SUMO actuated or NEMA signals.
3. **Residual off:** reference driver + CBF, with the upper SAC and with actuated signals. We already have this.
4. **CBF off at deployment, and trained with soft safety only.**
5. **No world model / planner:** upper SAC acting without its lookahead planner, if the architecture has one.
6. **No GLOSA in the reference driver:** IDM + stop-line only. This separates what the hand-designed advisory contributes from what the learned residual contributes.
7. **Decoupled vs joint training,** and **lower policy with vs without access to the upper level's planned phase (SPaT).**
8. **Sensitivity:** penetration sweep (for example 0/25/50/75/100%, with HDVs as SUMO Krauss or IDM), demand levels, and powertrain mix.

Items 1–3 are standard. Items 4, 5 and 7 are what safe-RL and HRL reviewers look for. Item 8 is what transportation reviewers routinely ask for even in 100%-CAV papers.

### Gaps
- I found no published joint controller that ablates a world model or lookahead planner. Expectations there come from MBRL norms rather than this sub-field.

---

## Q7. Recommendation: which baselines and ablations should we add, given we already have SUMO actuated, NEMA dual-ring actuated, the MILP multi-scale MPC, and a residual-off switch?

### Takeaway
Fill the two empty cells of the signal × vehicle factorial: signal-only RL with SUMO vehicles, and vehicle-only learned eco-driving under actuated or NEMA signals. Add the standard model-based vehicle baseline (GLOSA + actuated, which our reference driver already provides) and one standard non-learning adaptive signal baseline (Max-Pressure, plus Webster fixed-time). Add the CBF and planner ablations, and run everything under a 5-seed, paired-statistics protocol. Porting CoTV, the only open SUMO joint DRL baseline, is optional.

### Cited Findings
- The factorial decomposition is standard: CoTV, Ma et al. 2025, Liu et al. 2022 and Busch et al. 2023 all report it. — [CoTV](https://arxiv.org/html/2201.13143v2); [Ma 2025](https://www.sciopen.com/article/10.12141/j.issn.1000-565X.240549); [Liu 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1); [Busch](https://arxiv.org/pdf/2309.09881)
- Max-Pressure, Fixed-Time and Greedy are the standard non-learning signal baselines in SUMO signal-RL benchmarking (RESCO). — [RESCO GitHub](https://github.com/UnivOfAlabama-BittleResearchGroup/RESCO)
- Webster fixed-time is the signal baseline in Liu 2022 and HONEST-CAV. — [Liu 2022](https://repository.tudelft.nl/file/File_0f5af5d9-6cdc-473f-a68c-9de0e336d110?preview=1); [HONEST-CAV](https://www.arxiv.org/abs/2602.18740)
- Open SUMO code available:
  - CoTV (joint DRL): [github.com/Guojyjy/CoTV](https://github.com/Guojyjy/CoTV)
  - RELESAS (joint signal + speed advice): [github.com/robvoe/RELESAS](https://github.com/robvoe/RELESAS)
  - IntersectionZoo (eco-driving MARL): [github.com/mit-wu-lab/IntersectionZoo](https://github.com/mit-wu-lab/IntersectionZoo/)
  - RESCO (signal RL): [GitHub](https://github.com/UnivOfAlabama-BittleResearchGroup/RESCO)
  - SUMO GLOSA device: [docs](https://sumo.dlr.de/docs/Simulation/GLOSA.html)
  - SUMO CACC model: [docs](https://sumo.dlr.de/docs/Car-Following-Models/CACC.html)
- Most joint-control studies "compare only against basic models", and reproducing others' work is hard. Reviewers know this, so a strong in-house factorial plus one optimization benchmark (our MPC) is defensible. — [Wu & Qu 2022](https://www.emerald.com/insight/content/doi/10.1108/JICV-06-2022-0023)

### Inferences
**Must add (P1):**
1. **Signal-only RL.** Upper SAC retrained with SUMO-driven vehicles, with the same pedestrian and bike demand. This is the PressLight / TLC analogue and answers "is vehicle control worth it?".
2. **Eco-driving only.** Lower residual SAC + CBF, retrained or fine-tuned under NEMA dual-ring (and/or SUMO actuated). This is the FlowCAV / trajectory-only analogue and answers "is learned signal control worth it?".
3. **GLOSA + actuated (classical model-based).** Reference driver (IDM + stop-line + GLOSA) + CBF, no residual, under NEMA/actuated signals. This matches CoTV's GLOSA baseline and is the closest in-house analogue to EAD for actuated signals (Hao et al. 2018). We have this switch already; it needs running in this cell.
4. **Statistics protocol.** At least 5 training seeds for each learned arm, a fixed set of evaluation traffic seeds shared across all arms, paired tests or bootstrap CIs, and symmetric gridlock exclusion with counts reported.

**Should add (P2):**
5. **Max-Pressure** with SUMO vehicles (non-learning adaptive, RESCO standard), and **Webster fixed-time** with SUMO vehicles (the Liu 2022 / HONEST-CAV standard). Both are cheap to run.
6. **Safety ablations.** CBF removed at deployment (with SUMO speed-mode checks disabled, or reported), and soft-safety training. Report collisions, red-light violations, minimum TTC, minimum gap, and CBF intervention rate and magnitude.
7. **No world-model/planner** in the upper level.
8. **No GLOSA** inside the reference driver.
9. **Decoupled training:** separately trained levels, composed.

**Nice to have (P3):**
10. **Penetration sweep** (0/25/50/75/100%), using the same trained policy zero-shot as Jayawardana did. The 0% point collapses to signal-only.
11. **CoTV ported** to the single four-leg intersection: open code, but Flow/SUMO-version effort.
12. **SUMO CACC car-following** as an automation-without-eco-driving baseline (needs a sub-second step).
13. **Demand-level and powertrain-mix sensitivity.**

**Framing:**
- Position our MILP MPC as representative of the Yu 2018 / Xu 2018 / Liu 2022 optimization family, and cite them.
- Do not try to reimplement those specific MILPs; they are car-only and have no code.
- Emphasize that no published joint baseline includes pedestrians and cyclists.

### Gaps
- Cost estimates for porting CoTV or IntersectionZoo to our scenario were not assessed (Flow is a legacy dependency; SUMO-version compatibility not checked).
- I found no published multimodal joint signal-CAV benchmark against which to position results externally.

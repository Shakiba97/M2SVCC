# Multimodal (pedestrian / cyclist / transit) traffic signal control: methods, the baselines they use, and what a preference-conditioned HRL controller for an isolated intersection should be compared against

Scope note: researched 12 Dec 2026, focused on work comparable to one isolated four-leg signalized intersection in SUMO with pedestrians on concurrent crosswalks and cyclists. Where I could only see a search snippet or abstract (not full text), I say so.

## Q1. Which RL signal-control papers put pedestrians and/or cyclists in the state or reward, and which baselines do they report?

### Takeaway
Pedestrian-aware RL is a small but growing literature, almost entirely 2020 to 2026. A 2026 review-style count found only 2 of 44 RL signal papers with pedestrians in the reward. Cyclist-aware RL is almost absent: one SUMO paper, and its reward ignores mode. The baselines are weak and inconsistent. Fixed-time or Webster appears almost everywhere. Actuated appears in only some papers (PedSLight, Chan et al. 2026, the cyclist 3DQN paper). Max-pressure, pedestrian-aware max-pressure and multi-objective RL baselines are essentially never used by the RL papers. Most "RL baselines" are generic DQN, DDQN, SAC or PPO variants retrained on the same reward.

### Cited Findings
**Single-intersection pedestrian-aware DRL (SUMO)**
- Han, Zheng, Liao, Tang, Li, Zhu (2022), *Electronics* 11(21):3519.
  - Setup: 3DQN (dueling plus double DQN) in SUMO 1.8.0 / TraCI. Two single intersections: a standard crossroad and a real Fuzhou intersection. The state includes a position grid of vehicles and pedestrians (DTSE), the red duration of each pedestrian crossing and the green duration of each lane.
  - Reward: throughput − pedestrian waiting time − penalty for pedestrian red beyond 70 s − penalty for vehicle green under 10 s, at equal weights.
  - Baselines: fixed-time 30 s and 40 s, Webster, and Dueling DQN. **No actuated baseline.**
  - Results: pedestrian wait 7.99 s vs 15.91 s for Webster and 13.34 s for Dueling DQN, i.e. −49.78% vs Webster. No code. — [MDPI](https://www.mdpi.com/2079-9292/11/21/3519)
- Cederle, Scatto, Susto (2026), arXiv 2605.10170 (preprint).
  - Setup: DDQN at a single 4-way, 3-lane intersection in SUMO through FLOW, using **Barnes-dance phasing** (2 vehicle phases + 1 exclusive pedestrian phase).
  - Reward: (1−β)·R_veh + β·R_ped + R_stab.
  - Trade-off curve: traced by **retraining one agent per β ∈ {0.4, 0.5, 0.6}**.
  - Baseline: **only** a Webster-optimal fixed-time controller (cycles of 85, 95 and 105 s). The authors explicitly omit actuated and other RL baselines. No code. — [arXiv](https://arxiv.org/html/2605.10170v1)
- Fu, Cheng, Fang, Di (2026), "PedSLight", *Frontiers in Future Transportation* 7.
  - Setup: cycle-level PPO whose continuous action is the share of protected-left green. Tested at a single intersection and on a 3-intersection corridor in SUMO, with 5 seeds.
  - Reward: waiting time + β · (TTC-based near-conflict count between left-turning vehicles and pedestrians).
  - Baselines: **SUMO actuated** and symmetric fixed-time swept over λ = 0 to 0.6.
  - Single-intersection results: conflict cost about 28% below actuated at low-to-medium demand, **but travel time about 18% higher** (98.51 s vs 83.80 s). At medium-to-high demand, cost is 19% lower and travel time is roughly equal.
  - Code: available on request only. — [Frontiers](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)
- Cao, Sun, Zhang, Yang (2025), *PLoS One* 20(6):e0322945, "EXP-DDQN".
  - Setup: SUMO with **mixed HDV and CAV traffic** (50% CAV in the case study; CACC/ACC models). The state covers pedestrian waiting, demand and conflict (TTC). An exclusive pedestrian phase is in the action set.
  - Reward: weighted vehicle efficiency, pedestrian efficiency, safety and a switching penalty.
  - Baselines: **Webster, DQN, DDQN only**.
  - Results: pedestrian wait 13.99 s vs 21.58 s for Webster; conflicts 545 vs 745. The paper's tables have internal inconsistencies (daily vs hourly basis, misaligned weight table). No code. — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC12143511/)
- Chen, Hu, Zhang, Chen, "A2CMP: Synergistic RL models for pedestrian-friendly traffic signal control" (UCL manuscript; venue not visible in the PDF).
  - Setup: advantage actor-critic combined with max-pressure, plus a pedestrian-friendly phase-skipping mechanism. SUMO single intersection (Washington DC), with London and Monaco datasets.
  - Baselines: **DQN, SAC, fixed-time, SCOOT**.
  - Results: total waiting time −91% vs fixed-time, 15% lower than DQN and 40% lower than SAC.
  - Code: github.com/chendesong/A2CMP. — [UCL Discovery PDF](https://discovery.ucl.ac.uk/10215752/1/Manuscript.pdf)

**Corridor or network pedestrian-aware RL**
- Poudel, Wang, Li, Zhu, Heaslip (2025), arXiv 2504.05018 (a search snippet lists it as IROS 2025).
  - Setup: one PPO agent controls one intersection and 7 signalized mid-block crosswalks on a real corridor in SUMO. The intersection action set includes **all-pedestrian phases**.
  - Baselines: (i) **Unsignalized** mid-block crosswalks, where SUMO gives pedestrians right-of-way (a pedestrian-prioritized baseline); (ii) **Signalized**, i.e. fixed-time with real-world timings and MUTCD-based pedestrian intervals (a safety-oriented baseline).
  - Results at 1× demand: pedestrian wait about 65% below Signalized (5.9 s), matching Unsignalized (2.1 s). Vehicle wait 20.8 s vs 31.3 s (Signalized) and 20.7 s (Unsignalized).
  - The authors concede that "direct comparison with" other RL methods is missing.
  - Code: github.com/poudel-bibek/Urban-Control. — [arXiv PDF](https://arxiv.org/pdf/2504.05018); [IROS listing via search](https://arxiv.org/abs/2504.05018v2)
- Zhang, Nassir, Chan, Haghani (2026), arXiv 2602.02959 (submitted to *EAAI*).
  - Setup: MA2B-DDQN in **VISSIM** on 3 Melbourne intersections with cars, buses and pedestrians. Cyclists appear only in the concept figure.
  - Reward: a **person-count reward**, i.e. the number of delayed travellers (vehicle occupants including bus passengers + pedestrians), weighted equally.
  - Baselines (9): Webster fixed-time, green-wave fixed-time, MADQN, MADDQN, MADDPG, CMRM, MASAC, MAA2C, and an ablation. 20 seeds.
  - Notes that only 2 of 44 reviewed RL-TSC studies put pedestrians in the reward: Wu et al. 2020b (multi-agent recurrent DDPG) and Wang et al. 2021b (DQN with a delayed-traveller reward), plus their own M2SAC (2025). — [arXiv](https://arxiv.org/html/2602.02959)
- Chan, Zhang, Nassir, Sarvi (2026), *Multimodal Transportation* 5:100271.
  - Setup: Branching Double DQN with a **jaywalking (non-compliance) model** in VISSIM, real Melbourne intersection.
  - Reward: multi-objective, combining delay and jaywalking risk.
  - Baselines: **actuated (SCATS-like gap-based) with and without jaywalking**, the same network with single-objective rewards (delay-only, jaywalk-only), DDPG and BDQN. Each scenario was run 500 times.
  - Metrics: jaywalking count, pedestrian delay, vehicle delay, and **monetised pedestrian–vehicle and vehicle–vehicle near-miss safety cost** from post-simulation trajectory conflict analysis.
  - Results include pedestrian delay −60% vs actuated with jaywalking in one scenario. — [Univ. Melbourne repository PDF](https://minerva-access.unimelb.edu.au/server/api/core/bitstreams/616004e1-5ecb-4eec-9f9c-04138e14c81c/content)
- Yazdani, Sarvi, Asadi Bagloee, Nassir, Price, Parineh (2023), "Intelligent Vehicle Pedestrian Light (IVPL)", *Transportation Research Part C*.
  - Setup: deep RL that allocates green between vehicles and pedestrians, minimising total user delay (vehicle + pedestrian), tested on a calibrated Melbourne intersection microsimulation.
  - Baseline: **the real SCATS signal parameters** (from the abstract and search snippets; full text not accessed). — [Univ. Melbourne record](https://findanexpert.unimelb.edu.au/scholarlywork/1757997-intelligent%20vehicle%20pedestrian%20light%20(ivpl)-%20a%20deep%20reinforcement%20learning%20approach%20for%20traffic%20signal%20control); [ORNL record](https://impact.ornl.gov/en/publications/intelligent-vehicle-pedestrian-light-ivpl-a-deep-reinforcement-le/); vol/page cited as "vol. 125, p. 102942, 2023" in [A2CMP refs](https://discovery.ucl.ac.uk/10215752/1/Manuscript.pdf) (volume/year combination unverified)

**Other pedestrian-aware RL (search snippets only)**
- Two-step DRL for pedestrian safety using connected-vehicle data (*Accident Analysis & Prevention*, 2025). It detects crossing pedestrians from CV data and runs in SUMO. Its conflict indicators include PET and TTC, and it reports fewer conflicts and delays than "adaptive and PPRT control". — [ScienceDirect abstract](https://www.sciencedirect.com/science/article/abs/pii/S0001457525002477)
- Pedestrian-aware curiosity-enhanced MAPPO for multi-intersection control (IET ITS, 2026). — [Wiley](https://ietresearch.onlinelibrary.wiley.com/doi/10.1049/itr2.70247?af=R)
- PedSLight's related work also lists:
  - Zhang et al. 2025, "TS-PVL", two-stage DRL for pedestrian–vehicle control in mixed autonomy;
  - Ren et al. 2025;
  - Elharoun et al. 2025 (TTC conflict counts);
  - SafeLight (Du et al. 2023);
  - Tahir & Haque 2026.
  - — [Frontiers](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)
- Cederle et al. cite Zhu et al. 2022, context-aware multi-agent broad RL for mixed pedestrian–vehicle control. — [arXiv](https://arxiv.org/html/2605.10170v1)
- A2CMP cites Chen & Cassandras (ECC 2024), "Adaptive traffic light control for competing vehicle and pedestrian flows". — [UCL PDF](https://discovery.ucl.ac.uk/10215752/1/Manuscript.pdf)

**Cyclists**
- Magnana, Rivano, Chiabaut (2024), arXiv 2311.13905 (*Journal of Cycling and Micromobility Research*).
  - Setup: 3DQN in SUMO at a single synthetic 4-way crossing with one bike lane and one car lane per approach and **dedicated ("secured") bike phases**, calibrated to Paris counts.
  - Reward: −(waiting bikes + waiting cars)², so **not mode-weighted**.
  - Baselines: unsecured fixed-time (shared phase), static secured fixed-time (40 s per phase), and **German-style detector actuated** (10 s min green, 40 s max green, 5 s gap).
  - Results: securing the light multiplies daily mean wait by 4.24× (static), 1.71× (actuated) and 1.25× (3DQN).
  - Left turns were removed because SUMO cannot reproduce left-turners waiting inside the junction.
  - Code: GitHub (LucasMagnana/A-DRL-solution-to-help-reduce-the-cost-in-waiting-time-of-securing-a-traffic-light-for-cyclists). — [arXiv](https://arxiv.org/html/2311.13905)
- A review of RL for traffic signal control mentions joint management of cars, pedestrians, cyclists and transit only as future scope (search snippet). — [Oxford ITI review](https://academic.oup.com/iti/article/8125227)

### Inferences
- The norm in the field is **fixed-time/Webster plus 1 to 3 generic DRL variants**. Your existing set (SUMO actuated, NEMA dual-ring fully-actuated with pedestrian and bike calls, joint signal-and-vehicle MPC) is already stronger than what most published multimodal RL papers use.
- A NEMA actuated controller with pedestrian and bike calls is roughly equivalent to the "actuated/SCATS" baselines in Chan et al. 2026, IVPL and Magnana 2024.
- No paper I found combines pedestrians, cyclists (two-stage left), 100% CAVs with vehicle-level control, and preference-conditioned RL at an isolated intersection. The combination appears novel, but that rests on these searches, not a systematic review.
- PedSLight is a cautionary precedent: a multimodal or safety-aware RL can lose about 18% in car travel time to SUMO actuated at moderate demand. A pattern of "large pedestrian and cyclist gains, small car gains" is therefore consistent with the literature.

### Gaps
- IVPL full text (exact baselines, numbers, simulator) was paywalled (403).
- The two-step DRL paper in *Accident Analysis & Prevention* was seen only as an abstract snippet. "PPRT" is not defined in what I saw.
- "TS-PVL" (Zhang et al. 2025, mixed autonomy) could not be located.
- I found no RL paper that weights cyclist delay separately in the reward at an intersection with a two-stage bicycle left turn.

## Q2. Optimization and actuated multimodal methods (person-based delay, pedestrian- or person-based max-pressure, bicycle priority, pedestrian crossings, exclusive vs concurrent phasing): which are used as baselines?

### Takeaway
The analytically strongest multimodal family is **pedestrian-aware max-pressure**: Ped-MP (rule-based) and PQ-MP (integrated pedestrian queues), with stability proofs and SUMO evaluations, plus an NMV/bicycle variant. These studies compare mainly against vehicle-only queue-based MP and each other, not against RL. Person-based optimization (Christofa et al.) is transit-occupancy oriented and benchmarked against optimal pretimed plans. Bicycle-priority and exclusive-phase studies are mostly VISSIM/Synchro scenario comparisons. None of these families is used as a baseline by the RL papers in Q1, which is a gap you can exploit.

### Cited Findings
**Pedestrian- and bicycle-aware max-pressure**
- PQ-MP: Liu, Gayah, Levin, "A max pressure algorithm for traffic signals considering pedestrian queues" (TR Part C, 2024; arXiv 2406.19305).
  - Method: adds crosswalk pedestrian queues to phase pressure, scaled by λ in (0, 1). It **reduces right-turn saturation flow when right-turners must yield to an active crosswalk**, which is the same structure as your concurrent crosswalk with permitted right turns.
  - Proves maximum stability for both vehicles and pedestrians.
  - Evaluation: SUMO 5×5 grid, 10 seeds. Baselines: **Q-MP (Varaiya 2013)** and **rule-based pedestrian MP (Xu et al.)**.
  - Person delay assumes 1.3 persons/vehicle. PQ-MP saves 114 h (400 veh/h) and 20 h (700 veh/h) of person delay vs the rule-based MP.
  - The rule-based MP has a larger vehicle stability region at a large threshold τ. — [arXiv](https://arxiv.org/html/2406.19305); [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0968090X24003863)
- 2026 max-pressure review (arXiv 2611.04029), Section 6:
  - Xu et al. 2024b, **Ped-MP**: forces a crosswalk on after a waiting-time threshold. It is stable for vehicles in a reduced region and **cannot represent permissive right turns**.
  - Chen, Hu, Levin, Rey (2020), *TR-C* 114: integrated vehicle–pedestrian pressure with fully autonomous connected vehicles.
  - Li et al. 2025a: **non-motorized-vehicle (bicycle) MP**, using a bicycle conversion factor of 0.22 and dropping the NMV term when the motor-vehicle queuing ratio exceeds 0.85. Its baseline is vehicle-only MP.
  - Ahmed, Liu, Gayah 2024, **OCC-MP** (*TR-C* 166, occupancy-weighted pressure).
  - Transit-MP (Tan et al.).
  - The review states that "a person-based pressure measure may provide a more consistent framework", and that a unified multimodal MP remains an open question. — [arXiv review](https://arxiv.org/html/2611.04029); [OCC-MP](https://arxiv.org/pdf/2406.19269)

**Person-based delay optimization**
- Christofa, Papamichail, Skabardonis (2013), "Person-based traffic responsive signal control optimization", *IEEE T-ITS* 14(3):1278.
  - Method: minimizes total **person** delay with occupancy-based transit priority.
  - Argues that vehicle-based optimization treats high-occupancy travellers unfairly. — [listing](https://www.slideshare.net/slideshow/ieeepro-techno-solutions-2013-ieee-embedded-project-personbased-traffic-responsive-signal-control-optimization/57601264); [Berkeley ITS](https://its.berkeley.edu/node/5294)
- Arterial person-based extension (Christofa, Ampountolas, Skabardonis).
  - Baseline: **optimal pretimed (fixed-time) settings**, which it outperforms on total person delay. — [Berkeley ITS](https://its.berkeley.edu/publications/arterial-traffic-signal-optimization-person-based-approach)
- A 2022 *IEEE T-ITS* follow-up adds **phase rotation** (sequence + cycle + splits). Phase rotation cuts person delay mainly at low flow ratios. — [ORNL record](https://impact.ornl.gov/en/publications/incorporating-phase-rotation-into-a-person-based-signal-timing-op/)
- These person-based models do not use pedestrians as the person-delay unit. A 2020 connected-vehicle study adding pedestrian delay to the objective found improvements for both pedestrians and vehicles vs ignoring pedestrians (search snippet; paper not identified). — [search source](https://its.berkeley.edu/node/5294)

**Exclusive (Barnes dance) vs concurrent phasing**
- Ma, Liu, Head (2014), *J. Adv. Transp.* 48:1138–1152.
  - Method: multi-objective GA choosing between an **exclusive pedestrian phase (EPP)** and **two-way crossing (TWC)** plus timings.
  - Companion paper: Ma, Liao, Liu et al. (2015), *TR-C* 58:502–514, on isolated intersections. — [Arizona record](https://experts.arizona.edu/en/publications/optimization-of-pedestrian-phase-patterns-at-signalized-intersect/); [MDPI ref list](https://www.mdpi.com/1660-4601/19/13/8176/xml)
- A National Academies report:
  - Exclusive phasing removes pedestrian–vehicle conflicts, but the near-miss benefit is "theoretical".
  - It cites about 1,200 pedestrian crossings/day across all legs as a threshold above which exclusive phasing may have a safety benefit over concurrent. — [NAP](https://www.nap.edu/read/25905/chapter/9)
- ÉTS thesis comparing EPP, leading-through interval (LTI) and TWC: EPP is better on potential conflicts, LTI is better on delay, and both beat TWC. — [ÉTS](https://espace.etsmtl.ca/3220/1/MONTAZERI_Farzaneh.pdf)
- NYC DOT lists sidewalk crowding, higher pedestrian and vehicle delay, and non-compliance as Barnes-dance drawbacks. — [NYC DOT](https://a860-gpp.nyc.gov/downloads/5138jf470?locale=en)

**Bicycle priority**
- Fuzzy-logic cyclist priority at isolated intersections (VISSIM, 2025) using vehicle and cyclist queues. It reports lower delay than its comparison controllers, but more cyclist priority raises delay at high cyclist volumes. — [SciTePress](https://www.scitepress.org/publishedPapers/2025/132925/pdf/index.html)
- Vial et al. (2023, TRR), **CAV-observed cyclist detection** feeding conditional cyclist priority. It reduces cyclist delay and stops even at low CAV penetration. — [SAGE](https://journals.sagepub.com/doi/full/10.1177/03611981231166947)
- Bicycle-coordination (green wave for bikes) has the largest effect on cyclist delay. — [Sustainability 2021](https://doi.org/10.3390/su13031016)
- PSU/NITC, VISSIM: exclusive bicycle phase and leading bicycle interval improve safety but raise delay for all users; bicycle delay rose 100% to 565% under an exclusive bike phase. — [NITC-RR-897](https://ppms.trec.pdx.edu/media/project_files/NITC-RR-897_Alternate_Signal_Control_Strategies_Reduce_Conflict_dq5GOc0.pdf); [PDXScholar](https://pdxscholar.library.pdx.edu/cgi/viewcontent.cgi?article=1028&context=cengin_gradprojects)

### Inferences
- PQ-MP is the closest published analytic analogue to your controller. It is multimodal, explicitly models right-turn/crosswalk interaction, has a single trade-off parameter (λ) that plays the role of your preference weight, and was evaluated in SUMO. At an isolated intersection, downstream pressure is near zero, so MP becomes a weighted longest-queue-first phase selector: trivial to implement through TraCI with no training.
- A bicycle term can be added following Li et al. 2025a's NMV formulation. The bicycle extension is your own adaptation; no published PQ-MP has one.
- An EPP (Barnes-dance) variant of your NEMA controller is a meaningful "safety-oriented" reference point, in the spirit of Poudel et al.'s "Signalized" baseline. Your controller allows permitted right turns across concurrent crosswalks, so reviewers may ask how it compares with conflict-free phasing.

### Gaps
- I did not retrieve Xu et al. 2024b (Ped-MP) or Li et al. 2025a (NMV-MP) full texts, so their exact venues, simulators and baseline lists are unverified beyond the review's summary.
- I found no peer-reviewed person-based optimization that treats pedestrians and cyclists as persons alongside vehicle occupants at one intersection.

## Q3. Multi-objective and preference-conditioned signal control: how are trade-off families compared to baselines, and which MORL baselines are standard?

### Takeaway
In traffic, the dominant practice is still **retraining one fixed-weight agent per weight** (e.g., Cederle et al. with 3 β values) and comparing each to single-point baselines. The one directly comparable preference-conditioned signal paper found is a 2026 TSP study. It established the protocol you can copy:
- an 11-point preference sweep;
- 10 seeds;
- hypervolume (HV) and number of non-dominated points;
- dominance counts against each conventional baseline;
- a **fixed-weight specialist per preference** (PPO-S) as the key MORL baseline.

Envelope Q-learning is the conditioned method used there. PD-MORL, PGMORL, PCN, CAPQL and GPI-PD exist in morl-baselines but I found no traffic-signal paper using them as baselines.

### Cited Findings
**Preference-conditioned MORL for transit signal priority** (arXiv 2607.18286, 2026)
- Setup:
  - one policy π(a|s, w_bus) trained with **Envelope Q-learning** (morl-baselines), selecting the next phase under min/max green constraints;
  - SUMO 1.25 / SUMO-RL / IntersectionZoo, 13 single intersections.
- Baselines:
  - offline-optimized **FixedTime**;
  - rule-based TSP overlay (**RuleTSP**);
  - **PPO-S**: 11 MaskablePPO specialists, one per w_bus ∈ {0, 0.1, …, 1}, same training budget.
- Metrics: HV% with a fixed reference point (500, 500); #ND; **FT-dom / TSP-dom** = how many of the 11 preferences dominate each baseline; non-bus CVaR0.1 tail delay.
- Results:
  - HV% for MORL vs PPO-S: 83.7 vs 83.1, 89.6 vs 88.6, 96.1 vs 95.7, i.e. **one conditioned policy matches or slightly beats 11 specialists**;
  - one weak site is dominated by fixed-time;
  - phase count correlates with lower dominance (ρ ≈ −0.89, exploratory).
- Code: github.com/urbanAIthi/morl-tsp. — [arXiv](https://arxiv.org/html/2607.18286v1)

**Retrain-per-weight practice**
- Cederle et al. 2026 retrain DDQN per β and show all three agents are Pareto-optimal vs Webster. — [arXiv](https://arxiv.org/html/2605.10170v1)
- PedSLight sweeps the fixed-time parameter λ to give the **baseline its own trade-off curve**. — [Frontiers](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)
- Chan et al. 2026 use **single-objective variants of the same network** (delay-only, jaywalk-only) as baselines for the multi-objective one. — [Melbourne PDF](https://minerva-access.unimelb.edu.au/server/api/core/bitstreams/616004e1-5ecb-4eec-9f9c-04138e14c81c/content)
- A fairness-oriented intersection-management MORL paper selects a policy from the front post hoc with a fairness criterion. — [arXiv 2507.09311](https://arxiv.org/pdf/2507.09311)
- A review mentions dynamic-weight multi-objective RL (DWMORA), which adapts weights to traffic state (snippet). — [Oxford ITI review](https://academic.oup.com/iti/article/8125227)

**MORL methodology**
- Hayes et al., "A practical guide to multi-objective reinforcement learning and planning" (*AAMAS journal*, 2022):
  - linear scalarisation can oversimplify;
  - non-linear utility breaks reward additivity;
  - recommends utility-based evaluation (search summary). — [Springer](https://link.springer.com/doi/10.1007/s10458-022-09552-y); [arXiv](https://arxiv.org/pdf/2103.09568v1.pdf)
- Standard MORL evaluation metrics:
  - **hypervolume**, which is sensitive to the reference point;
  - **expected utility** over a preference distribution;
  - sparsity;
  - a single conditioned policy is evaluated on a preference grid and only non-dominated points are kept. — [C-MORL](https://arxiv.org/pdf/2410.02236); [PD-MORL](https://arxiv.org/pdf/2208.07914)
- morl-baselines (Felten et al., NeurIPS 2023) implements Envelope Q-learning, PGMORL, PCN, CAPQL, GPI-LS/GPI-PD, MORL/D, OLS, EUPG and others. Its README lists no traffic/SUMO environment. — [GitHub](https://github.com/LucasAlegre/morl-baselines)

### Inferences
- **Fixed-weight specialists** are the most defensible MORL baseline for a preference-conditioned SAC: the same architecture and budget, trained at K fixed weights. They answer the reviewer question "does conditioning cost performance?". The precedent is the TSP paper's PPO-S. K = 3 to 5 weights is a reasonable compute compromise; the TSP paper used 11.
- **Envelope Q-learning or CAPQL** could be added as an off-the-shelf conditioned MORL baseline. CAPQL is the natural continuous-action, SAC-based choice. This is optional and costly given your hierarchical action structure, and I found no traffic precedent for CAPQL or PD-MORL.
- Every parameterized conventional baseline should be swept to give its own curve, compared curve to curve (HV with a shared reference point, dominance counts), not curve to single point. Parameters to sweep: NEMA max-green / pedestrian recall / bike extension, MP λ or Ped-MP τ, fixed-time cycle, and the MPC's own mode weights. The joint MPC is the strongest "same-preference" comparator if it accepts the same weight vector.

### Gaps
- I found no traffic paper using PD-MORL, PGMORL or scalarized-DQN baselines beyond retrain-per-weight.
- I found no multimodal (pedestrian/cyclist) signal paper reporting HV or expected utility. The TSP paper is bus vs non-bus vehicles only.

## Q4. Pedestrian and cyclist metrics and safety measures, and how pedestrian–vehicle conflicts are defined in SUMO

### Takeaway
Efficiency metrics are consistent across papers:
- average or total pedestrian waiting time and delay;
- waiting counts;
- per-mode delay;
- person delay or "impacted travellers";
- sometimes tail measures.

Safety metrics are not consistent. SUMO's built-in SSM device **only logs vehicle–vehicle conflicts**, so every SUMO pedestrian-safety paper writes its own TraCI conflict logic (TTC-style arrival-time difference at the crosswalk) or does post-processing. Compliance risk from long waits is handled via maximum-red penalties (e.g., 70 s) or explicit jaywalking models.

### Cited Findings
- **SUMO SSM device**:
  - computes TTC, DRAC, MDRAC and PET (PET only for crossing/merging), plus BR, SGAP and TGAP;
  - defaults: TTC < 3.0 s, PET < 2.0 s, DRAC > 3.0 m/s²;
  - logs conflicts with "other traffic participants (currently only vehicles)";
  - PET cannot be computed at unregulated junctions;
  - crossing lanes are treated as orthogonal. — [SUMO docs](https://sumo.dlr.de/docs/Simulation/Output/SSM_Device.html)
- **PedSLight**: threshold TTC surrogate for left-turning vehicles vs pedestrians on the turn-in crosswalk. A near-conflict is counted when the arrival-time difference to the conflict boundary is below a threshold. The metric is a count per cycle, with no named SSM device. — [Frontiers](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)
- **Chan et al. 2026** (VISSIM):
  - near-miss safety costs for pedestrian–vehicle and vehicle–vehicle pairs, from post-simulation trajectory conflict detection;
  - monetised with crash probability × severity, using TTC and impact energy;
  - also jaywalking count, pedestrian delay and vehicle delay in user-seconds. — [Melbourne PDF](https://minerva-access.unimelb.edu.au/server/api/core/bitstreams/616004e1-5ecb-4eec-9f9c-04138e14c81c/content)
- **Cao et al. 2025**: pedestrian–vehicle conflict frequency (TTC), queue, vehicle delay and pedestrian crossing wait. — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC12143511/)
- **Two-step DRL** (*AA&P*, 2025): lists PET, TTC, time-to-vehicle and deceleration as conflict indicators (snippet). — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0001457525002477)
- **Compliance proxies**:
  - Han et al. penalize pedestrian red beyond **70 s**; — [MDPI](https://www.mdpi.com/2079-9292/11/21/3519)
  - Ped-MP forces a crosswalk after a waiting threshold τ (best τ = 80 s in the PQ-MP person-delay comparison); — [arXiv](https://arxiv.org/html/2406.19305)
  - Chan et al. model jaywalking with dynamic gap acceptance and show actuated control's rigid pedestrian phases encourage non-compliance. — [Melbourne PDF](https://minerva-access.unimelb.edu.au/server/api/core/bitstreams/616004e1-5ecb-4eec-9f9c-04138e14c81c/content)
- **Poudel et al.**: counts vehicle–pedestrian right-of-way conflicts at unsignalized crosswalks, which rise with demand. Metrics are average pedestrian and vehicle wait and total wait. — [arXiv PDF](https://arxiv.org/pdf/2504.05018)
- **Person-level metrics**:
  - PQ-MP uses person delay at 1.3 persons/vehicle; — [arXiv](https://arxiv.org/html/2406.19305)
  - Zhang et al. use aggregate individual delay, per-capita delay, and per-mode average delay/waiting. — [arXiv](https://arxiv.org/html/2602.02959)
- **Tail metrics**: the TSP MORL paper reports CVaR0.1 of non-bus delay. — [arXiv](https://arxiv.org/html/2607.18286v1)
- **Cyclist metrics**: mean waiting time per hour and summed waiting (Magnana); delay and stops (Vial et al.). — [arXiv](https://arxiv.org/html/2311.13905); [SAGE](https://journals.sagepub.com/doi/full/10.1177/03611981231166947)

### Inferences
- With 100% CAVs, pedestrian–vehicle and bicycle–vehicle conflicts at the crosswalk and bike crossing are controllable by your lower level. Report a TraCI-computed PET at crosswalk/bike-crossing conflict areas: pedestrian or bike exit time to vehicle entry time, using a 2 s threshold consistent with the SUMO SSM default. Report it for every controller.
- Report tail and compliance metrics, not only means:
  - 95th-percentile or maximum pedestrian and cyclist wait;
  - share of pedestrians waiting beyond a threshold (e.g., 60 s / 70 s / 80 s, matching the literature thresholds above).

  These show the benefit of a multimodal controller most clearly, and they map to compliance risk.
- Person delay with a stated occupancy assumption is the most common bridge metric between modes.

### Gaps
- I did not find a source verifying a specific "pedestrian impatience" threshold such as the HCM 30 s guideline. Treat it as unverified here.
- I found no published SUMO tool or plugin that computes pedestrian–vehicle PET out of the box.

## Q5. Simulators and open code in multimodal signal-control papers

### Takeaway
SUMO dominates the RL and max-pressure work: Han 2022, Poudel 2025, PedSLight, Cederle, Cao, A2CMP, PQ-MP, Magnana, and the TSP MORL paper. VISSIM dominates the Melbourne multimodal group (Zhang 2026, Chan 2026, likely IVPL) and the bicycle-priority studies. Open code is the exception.

### Cited Findings
- **SUMO + open code**:
  - Poudel et al. (Urban-Control) — [arXiv PDF](https://arxiv.org/pdf/2504.05018)
  - A2CMP (github.com/chendesong/A2CMP) — [UCL PDF](https://discovery.ucl.ac.uk/10215752/1/Manuscript.pdf)
  - Magnana cyclist 3DQN — [arXiv](https://arxiv.org/html/2311.13905)
  - preference-conditioned TSP MORL (github.com/urbanAIthi/morl-tsp) — [arXiv](https://arxiv.org/html/2607.18286v1)
- **SUMO without public code**:
  - Han 2022 (no code) — [MDPI](https://www.mdpi.com/2079-9292/11/21/3519)
  - PedSLight (on request) — [Frontiers](https://www.frontiersin.org/journals/future-transportation/articles/10.3389/ffutr.2026.1953597/full)
  - Cao 2025 (no repo) — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC12143511/)
  - Cederle 2026 (none mentioned) — [arXiv](https://arxiv.org/html/2605.10170v1)
  - PQ-MP (no code statement in the portion read) — [arXiv](https://arxiv.org/html/2406.19305)
- **VISSIM**:
  - Zhang et al. 2026 (demand data on OneDrive, no code) — [arXiv](https://arxiv.org/html/2602.02959)
  - Chan et al. 2026 — [Melbourne PDF](https://minerva-access.unimelb.edu.au/server/api/core/bitstreams/616004e1-5ecb-4eec-9f9c-04138e14c81c/content)
  - fuzzy cyclist priority — [SciTePress](https://www.scitepress.org/publishedPapers/2025/132925/pdf/index.html)
  - NITC bicycle conflicts — [NITC](https://ppms.trec.pdx.edu/media/project_files/NITC-RR-897_Alternate_Signal_Control_Strategies_Reduce_Conflict_dq5GOc0.pdf)
- **Generic benchmarks**:
  - RESCO (Ault & Sharon, NeurIPS 2021) provides Fixed Time, Greedy and Max Pressure baselines plus IDQN, IPPO, MPLight and FMA2C, vehicles only. — [NeurIPS](https://neurips.cc/virtual/2021/22729); [GitHub fork](https://github.com/behradkoohy/RESCO)
  - morl-baselines — [GitHub](https://github.com/LucasAlegre/morl-baselines)
- **Fair-baseline evidence (vehicle-only)**:
  - One RL methodology study matched the best static and actuated controllers but **could not beat max-pressure**; — [arXiv 2101.09614](https://arxiv.org/pdf/2101.09614)
  - a 2026 robustness study benchmarks against actuated with Synchro-optimized timings, all movements detected, and **the same minimum green/clearance as the RL**. — [arXiv 2603.15283](https://arxiv.org/pdf/2603.15283)

### Inferences
- Because the closest open SUMO codebases (Urban-Control, A2CMP, Magnana, morl-tsp) each assume their own phase set and action interface, porting one wholesale is less useful than re-implementing its key idea inside your phase and constraint framework. The ideas to borrow: PQ-MP's pressure, Ped-MP's threshold, and the specialist protocol from morl-tsp.
- Vehicle-only benchmarking shows max-pressure is the baseline RL most often fails to beat, which strengthens the case for adding a multimodal MP.

### Gaps
- Not confirmed whether IVPL used VISSIM; it was described only as "microsimulation".
- No multimodal (pedestrian + cyclist) SUMO benchmark scenario suite was found. IntersectionZoo and RESCO are vehicle or transit only.

## Q6. Which of these methods could serve as baselines for this controller, and what is the recommendation?

### Takeaway
Keep the three existing baselines; the NEMA dual-ring with pedestrian and bike calls is the main conventional competitor. Add, in priority order:
1. A **multimodal max-pressure** controller (PQ-MP style with a bicycle term, plus the Ped-MP threshold rule), swept over its weight.
2. **Fixed-weight specialists** of your own hierarchical controller at 3 to 5 weights, plus a **car-only-reward** variant.
3. A **Webster/optimized fixed-time** plan with pedestrian minimums, for comparability with nearly every multimodal RL paper.
4. Optionally, an **exclusive-pedestrian-phase (Barnes dance) NEMA variant** as a conflict-free safety reference.

Compare trade-off curves to trade-off curves: HV with a shared reference point, dominance counts, expected utility. Add tail-wait and PET metrics.

### Cited Findings
- Multimodal MP precedent:
  - PQ-MP and Ped-MP are SUMO-evaluated, stability-proven multimodal controllers with a single trade-off parameter (λ or τ), compared against vehicle-only MP; — [arXiv](https://arxiv.org/html/2406.19305)
  - the MP review lists an NMV/bicycle MP and calls person-based pressure an open question; — [arXiv review](https://arxiv.org/html/2611.04029)
  - in vehicle-only benchmarks, MP is the hardest baseline for RL to beat. — [arXiv 2101.09614](https://arxiv.org/pdf/2101.09614)
- Specialist precedent:
  - the TSP MORL paper's PPO-S (one specialist per weight, same budget) is the central baseline for a preference-conditioned signal policy; — [arXiv](https://arxiv.org/html/2607.18286v1)
  - Chan et al. use delay-only and jaywalk-only reward variants as baselines; — [Melbourne PDF](https://minerva-access.unimelb.edu.au/server/api/core/bitstreams/616004e1-5ecb-4eec-9f9c-04138e14c81c/content)
  - Zhang et al. report that most RL signal papers ignore pedestrians in the reward, so a car-only RL represents "conventional RL". — [arXiv](https://arxiv.org/html/2602.02959)
- Fixed-time/Webster is the near-universal baseline in multimodal RL papers. — [MDPI](https://www.mdpi.com/2079-9292/11/21/3519); [arXiv 2605.10170](https://arxiv.org/html/2605.10170v1); [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC12143511/); [arXiv 2602.02959](https://arxiv.org/html/2602.02959); [UCL PDF](https://discovery.ucl.ac.uk/10215752/1/Manuscript.pdf)
- Exclusive-phase precedent:
  - Poudel et al. use a fully signalized, conflict-eliminating "safety-oriented" baseline and a pedestrian-prioritized one; — [arXiv PDF](https://arxiv.org/pdf/2504.05018)
  - Ma et al. optimize the EPP vs TWC choice; — [Arizona record](https://experts.arizona.edu/en/publications/optimization-of-pedestrian-phase-patterns-at-signalized-intersect/)
  - exclusive phasing eliminates pedestrian–vehicle conflicts at a delay cost. — [NAP](https://www.nap.edu/read/25905/chapter/9)
- Fair-baseline tuning: the actuated controller should share the RL's minimum green and clearance and have optimized timings. — [arXiv 2603.15283](https://arxiv.org/pdf/2603.15283)
- RESCO notes that fixed-time baselines should be "fine tuned". — [arXiv 2210.08607](https://arxiv.org/pdf/2210.08607)

### Inferences
**Ranked recommendation, with rationale**

1. **Primary conventional baseline (keep): NEMA dual-ring fully-actuated with pedestrian and bike calls.**
   - It is the only baseline type that matches real practice, and it is equivalent to the actuated/SCATS baselines in the strongest multimodal RL papers.
   - Tune it to the same min green, clearances and pedestrian walk/flash-don't-walk (FDW) as the RL.
   - Sweep 2 to 3 settings (max green, pedestrian recall on/off, bike extension) to give it a small trade-off curve.
   - SUMO's default actuated controller is weaker; keep it only as a secondary reference.
2. **Add a multimodal max-pressure (strongest missing baseline).**
   - Implement PQ-MP's pressure at your isolated intersection:
     - vehicle queues per movement;
     - pedestrian queues per crosswalk (λ-scaled);
     - right-turn saturation reduced when the parallel crosswalk is active;
     - a bicycle-queue term using Li et al. 2025a's style of conversion factor (your extension; label it as such).
   - Optionally also add the Ped-MP waiting-time override, which also serves as a compliance safeguard.
   - Sweep λ, or set its weights from the same (car, pedestrian, bike) weight vector your policy takes: a "person-weighted MP" evaluated on the same weight grid.
   - It needs no training and has a stability argument, and the MP review flags person-based MP as open. That makes it the most scientifically credible "does learning help beyond a principled multimodal rule?" test.
3. **Add MORL ablations of your own controller.**
   - (a) **Fixed-weight specialists** at 3 to 5 weights, same architecture and budget. These show the conditioned policy's front matches or dominates retrain-per-weight. A previously trained single-weight model counts as one specialist.
   - (b) **Car-only reward** (pedestrian and bike weights = 0). This shows what the multimodal reward buys, i.e. the "conventional vehicle-centric RL" reference.
   - (c) If not already done, **signal-only** (lower-level CAV control off). This separates signal from vehicle-control contributions, which matters because the MPC is joint.
   - An external MORL algorithm (Envelope Q-learning, or CAPQL for continuous SAC) is optional: lower value, high cost.
4. **Add Webster/optimized fixed-time** with pedestrian minimum green.
   - It is cheap and is the common denominator across Han 2022, Cederle 2026, Cao 2025, Zhang 2026, A2CMP and Poudel 2025.
   - Present it as a reference, not a competitor.
5. **Optional: an EPP (Barnes-dance) variant of the NEMA controller.**
   - It is a conflict-free safety reference point for the PET/conflict axis.
   - Your concurrent phasing with permitted right turns trades conflicts for delay, and reviewers in safety venues (e.g., AA&P) will expect this comparison.
6. **Not recommended as main baselines:**
   - porting specific published pedestrian-RL agents (Han 2022 3DQN, PedSLight, Magnana's 3DQN). They are tied to their own phase/action designs, single-mode, and evaluated only against weak baselines, so beating them adds little over items 2 and 3. Cite them instead.
   - RESCO-style vehicle-only RL baselines. They do not model pedestrians or cyclists.

**Evaluation protocol** (adapted from the TSP MORL paper and MORL practice)
- 10+ seeds, with outlier and gridlock filtering applied identically to all controllers.
- An 11-point (or coarser) preference grid over the weight simplex. Because you have 3 objectives (car, pedestrian, bike), consider a 2-D simplex grid; HV in 3-D is still standard.
- Report:
  - HV with a fixed reference point shared by all controllers;
  - #ND;
  - "dominance count" against each baseline (how many preference points dominate NEMA, MP, MPC);
  - expected utility under a uniform weight prior;
  - per-mode mean delay, 95th-percentile/maximum pedestrian and cyclist wait, and share above 60/70/80 s;
  - person delay with a stated occupancy;
  - TraCI-computed pedestrian/bike–vehicle PET counts (threshold 2 s).
- Evaluate the joint MPC on the same weight grid, if its objective takes mode weights, so it forms its own front.

**Framing your car-gain result**
- The literature shows RL rarely beats well-tuned actuated or MP control by much on vehicle metrics. PedSLight lost about 18% in car travel time to SUMO actuated at moderate demand.
- So "small car gains, large pedestrian and cyclist gains, tunable along a front" is a defensible and expected result, provided the baselines are tuned and given their own curves.

### Gaps
- No published baseline set exists for pedestrians + cyclists + CAV control at an isolated intersection; the recommendation above is a synthesis, not an established standard.
- Not verified: how the joint MPC's weights map to the RL preference vector (project-specific).
- The PQ-MP bicycle extension and its stability properties with a bicycle term have not been studied in the literature found.

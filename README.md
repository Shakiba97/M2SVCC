<h1 align="center">M²SVCC</h1>

<p align="center">
  <b>Multimodal Multiscale Signal–Vehicle Coupled Control</b><br>
  Joint control of traffic signals and connected and automated vehicles (CAVs) at an intersection shared by
  cars, pedestrians and cyclists. The problem is solved two ways: a model-predictive optimization that has been
  <b>field-tested at Mcity</b>, and a <b>hierarchical reinforcement-learning</b> agent with <b>provably safe</b> CAV control.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.12%2B-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/PyTorch-2.9-EE4C2C?logo=pytorch&logoColor=white" alt="PyTorch">
  <img src="https://img.shields.io/badge/SUMO-traffic%20simulation-2E8B57" alt="SUMO">
  <img src="https://img.shields.io/badge/GAMS-MINLP-1F4E79" alt="GAMS">
  <a href="https://www.sciencedirect.com/science/article/pii/S0968090X26004183"><img src="https://img.shields.io/badge/Paper-Transportation%20Research%20Part%20C%202026-B31B1B" alt="Paper"></a>
</p>

## Two controllers, one intersection

<table>
<tr>
<th width="50%">Optimization: MPC-MINLP</th>
<th width="50%">Learning: Hierarchical RL</th>
</tr>
<tr>
<td valign="top">

<img src="Slides/Diagram2.png" width="100%">

- **Two time scales.** Every 5 s, a MILP plans the signal phases and vehicle sequences; every 0.5 s, an NLP refines each CAV's trajectory.
- **Closed loop.** Solved in GAMS against the live SUMO state, then applied through TraCI.
- **Pedestrian-aware phasing.** Concurrent or exclusive pedestrian phases; permitted, protected, leading-interval or delayed right turns.
- **Field-tested.** The base SVCC model ran on the Mcity CAV testbed (University of Michigan).

</td>
<td valign="top">

<img src="Slides/HRL_diagram.png" width="100%">

- **Signal agent.** A masked discrete SAC picks the next phase every 5 s.
- **CAV agent.** One SAC policy, shared by all CAVs, adds a learned correction to an IDM + GLOSA reference every 0.5 s.
- **World model.** Predicts the next three signal windows and gives every CAV a target position.
- **Safety.** A control-barrier-function (CBF) filter; red-light and stopping-distance safety are formally proven ([proof](agent%20-%20HAC/docs/provable_safety.pdf)).
- **Real time.** About 40 ms per signal decision and under 1 ms for all CAVs, with no solver at run time.

</td>
</tr>
</table>

## Results

<p align="center"><img src="Slides/Picture11.png" width="80%"></p>
<p align="center"><sub>Case study for both controllers: Denny Way and Fairview Avenue, downtown Seattle, modelled in SUMO.</sub></p>

| Change vs an actuated signal | MPC-MINLP ¹ | Hierarchical RL ² |
|---|:---:|:---:|
| Fuel (petrol cars) | **−34%** | **−38%** |
| Energy (electric cars) | – | **−22%** |
| Car time loss | **−16%** | **−8%** |
| Pedestrian time loss | **−24%** | **−27%** |
| Cyclist time loss | **−29%** | **−20%** |

<sub>¹ Medium pedestrian and cyclist demand, concurrent phasing with permitted right turns.
² Mean over 262 unseen test demands, from light to heavy for cars, pedestrians and cyclists. All differences are
significant (p &lt; 0.01). The agent also beats max-pressure control on all five measures (−40%, −21%, −15%, −8%, −5%),
with 0 collisions and 0 red-light violations in all test runs.</sub>

### MPC-MINLP: trade-offs across signal settings

<p align="center"><img src="Slides/Picture22.png" width="100%"></p>

Fuel and energy savings hold in every signal setting. The settings trade off differently:
- **Concurrent-permitted right**: best overall mobility for all modes
- **Concurrent-protected right**: best safety for active users under high demand
- **Exclusive phase**: eliminates vehicle–pedestrian conflicts entirely under high demand (conflicts → 0)
- **Concurrent-delayed turn**: most balanced across all three dimensions

### Hierarchical RL vs actuated and max-pressure control

<table>
<tr>
<td width="50%" valign="top"><img src="Slides/HRL_results_vs_baselines.png" width="100%"><br>
<sub><b>Change vs each baseline</b>, per measure and demand level (blue = better).</sub></td>
<td width="50%" valign="top"><img src="Slides/HRL_cav_driving.png" width="100%"><br>
<sub><b>How the CAV agent drives.</b> It slows early and reaches the line at speed just as the light turns green, where SUMO's driver stops.</sub></td>
</tr>
</table>

### Field test at Mcity

<p align="center">
  <img src="Slides/Screencast-from-2024-07-09-12-28-35.gif" width="80%" alt="Deployment at the Mcity CAV testbed, University of Michigan">
</p>

The base SVCC version of the MPC controller ran on the Mcity physical CAV testbed (University of Michigan), improving
system efficiency by more than 25% in simulation and in the field.

<table>
  <tr>
    <td align="center"><img src="Slides/Picture1.png" width="400"></td>
    <td align="center"><img src="Slides/Picture2.png" width="400"></td>
  </tr>
</table>

## Quick start

**MPC-MINLP** needs [GAMS](https://www.gams.com/download/) 46.5 (licensed, in `/opt/gams`) and [SUMO](https://eclipse.dev/sumo/) 1.20:

```bash
python main.py                      # M2SVCC
python main.py --seed 30000         # another demand seed
python main.py --control actuated   # actuated baseline
```

**Hierarchical RL** needs PyTorch and SUMO 1.26 (libsumo); no GAMS. Details in the [HRL README](agent%20-%20HAC/README.md):

```bash
cd "agent - HAC"
python stage0_world_model.py --run-name demo --episodes 6   # pre-train the world model
python train.py --run-name demo --set episodes=1500          # train both agents
python evaluate.py --run-name demo                           # evaluate on unseen demand seeds
```

## Repository structure

```
M2SVCC/
├── main.py            # run the MPC-MINLP controller
├── agent/             # MPC agent and GAMS models (MILP signals, NLP trajectories)
├── agent - HAC/       # hierarchical RL agent, tests and safety proof (docs/)
├── environment/       # SUMO interface, networks and route generator
├── configs/           # scenario parameters: phasing, turning treatment, demand
├── Results/           # simulation outputs
└── Slides/            # figures and documentation
```

## Contributors

- **Shakiba Naderian** · University of Washington · [naderian@uw.edu](mailto:naderian@uw.edu)
- **Qiangqiang Guo** · Google · [guoqq77@gmail.com](mailto:guoqq77@gmail.com)
- **Xuegang (Jeff) Ban** · University of Washington

## Related work

> Naderian, S., et al. (2026). *Multimodal MultiScale Signal-Vehicle Coupled Control*, Transportation Research Part C: Emerging Technologies. [(link)](https://www.sciencedirect.com/science/article/pii/S0968090X26004183)

> Guo, Q., & Ban, X. (2023). *A multi-scale control framework for urban traffic control with connected and automated vehicles* Transportation Research Part B. [(link)](https://www.sciencedirect.com/science/article/abs/pii/S0191261523001121)

Real-world validation of the base SVCC model was conducted at the Mcity connected and automated testbed:

> Naderian, S., et al. (2025). *Testing Multiscale Signal-Vehicle Coupled Control with Connected and Automated Vehicles through remote access of Mcity 2.0* [(link)](https://papers.ssrn.com/sol3/papers.cfm?abstract_id=5202811)

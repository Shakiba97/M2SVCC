# M2SVCC (Multimodal Multiscale Signal-Vehicle Coupled Control)

## About
This project implements a Model Predictive Control (MPC)–based Mixed-Integer Nonlinear Programming (MINLP) **optimization framework** for multimodal signal–vehicle coupled control with Connected and Automated Vehicles (CAVs). The framework jointly optimizes traffic signal timing and CAV trajectories to maximize throughput, minimize user delays, and reduce fuel and energy consumption at signalized intersections, and has been successfully **deployed and validated in the real-world** Mcity Test Facility.

The whole process is summarized in the diagram below:  

![MPC Agent Diagram](Slides/Diagram2.png)
Within a Python-based environment, the system operates in a closed loop where traffic states are continuously updated through SUMO, optimized control actions are generated using GAMS, and the resulting signal timings and vehicle trajectories are fed back into the simulation for real-time control


## Requirements
| Dependency | Version | Notes |
|------------|---------|-------|
| Python | 3.12 | |
| [GAMS](https://www.gams.com/download/) | 46.5 | Requires valid license; see [Python API setup](https://www.gams.com/latest/docs/API_PY_GETTING_STARTED.html). `agent/mpc_agent.py` expects it in `/opt/gams` (`gams_dir`) |
| [SUMO](https://eclipse.dev/sumo/) | 1.20.0 | Must be on `PATH`; set `SUMO_HOME` env variable |
| numpy | latest | |
| matplotlib | latest | |
| gamsapi | matched to GAMS 46.5 | Installed via GAMS installer, not pip |
| traci | latest | Bundled with SUMO |
| sumolib | latest | Bundled with SUMO |

## Structure
```
M2SVCC/
├── main.py                      # Entry point — configure and run a scenario here
├── setup.py                     # Package setup
├── Requirements.txt             # Python dependencies
│
├── agent/
│   ├── mpc_agent.py             # MPC agent: orchestrates A1/A2/A3 control loop
│   └── gams_models/             # GAMS files for A2 (signal) and A3 (trajectory) optimization
│
├── agent - HAC/                 # Hierarchical RL agent (HAC) on the same environment; see its README
│
├── environment/
│   ├── single_intersection.py   # SUMO interface: TraCI I/O, state estimation, signal commands, metrics
│   ├── sumo_network_reader.py   # Reads lanes, crossings and phases from the .net.xml
│   ├── sumo_routes_generator.py # Writes the vehicle, cyclist and pedestrian routes
│   └── network_model/           # SUMO networks, signal programs (.add.xml) and .sumocfg files
│
├── configs/
│   └── set_parameters.py        # All model parameters: phasing, turning treatments, demand
│
├── Results/                     # Simulation output (generated at runtime)
└── Slides/
    ├── Diagram2.png             # Architecture diagram
    └── documentation.docx       # Detailed algorithm documentation
```


## Running the Model

```bash
python main.py                                   # multi_scale (M2SVCC), asymmetric volumes
python main.py --seed 30000                      # sets both random_seed (arrivals) and the SUMO seed
python main.py --control actuated --volume symmetric
```

| Option | Values | Default |
|---|---|---|
| `--control` | `multi_scale` (M2SVCC), `actuated`, `fixed_time` | `multi_scale` |
| `--volume` | `asymmetric`, `symmetric` | `asymmetric` |
| `--seed` | integer; overrides `random_seed` and the SUMO seed | `random_seed` in `configs/set_parameters.py` |

`main.py` opens `sumo-gui`. `actuated` exists only for Concurrent phasing (its `.sumocfg` files
are `single_intersection_actuated_Concurrent_(<turning treatment>).sumocfg`).

The script will:
1. Initialize the SUMO intersection environment and load network parameters from `configs/`
2. Start the MPC loop: at each step, solve the slower-scale **MILP** (signal timing + vehicle sequences) in GAMS, then solve the faster-scale **NLP** (trajectory refinement) in GAMS
3. Feed the optimized control actions back to SUMO via TraCI
4. Log mobility, safety, and sustainability metrics to `Results/`

Ensure GAMS and SUMO are installed and accessible on your `PATH` before running.

  
> **Signal phasing** (concurrent vs exclusive) and **turning treatment** (permitted, protected, LPI, delayed right turn) are configured in `configs/set_parameters.py`.

#### Key parameters (`configs/set_parameters.py`)

| Parameter | Description | Options (default first) |
|---|---|---|
| `ped_phasing` | Pedestrian and cyclist phasing | `"Concurrent"`, `"Exclusive"` (`"Hybrid"` has GAMS and SUMO files but cannot run: `main.py` and the MPC agent do not handle it) |
| `ped_subsetting` | Turning treatment, Concurrent only | `"permitted_right"`, `"protected_right"`, `"LPI"`, `"delayed_turn"` |
| `weight(Vehicles/Pedestrians/Bikes)` | Weights of the three modes in the signal-level (MILP) objective | `(0.5, 0.1, 0.3)` |
| `penetration` | Share of CAVs among cars | `1` |
| `ratio_ev` | Share of electric vehicles | `0.5` |
| `poisson_gamma_pedestrian` | Pedestrian arrival rate | `0.01` (LowPed), `0.04` (MedPed), `0.07` (HighPed) |
| `poisson_gamma_bike` | Cyclist arrival rate | `0.01` (LowBike), `0.02` (MedBike), `0.03` (HighBike) |
| `ped_demand_symmetry` | Pedestrian demand pattern | `"Asymmetric"`, `"Symmetric"` |
| `low_volume_veh`, `high_volume_veh` | Through volume range, veh/h, rising over the run. `--volume asymmetric`: W→E and S→N get this range, E→W and N→S half of it; `symmetric`: every direction gets 0.75 × the range | `400`, `600` |
| `left_right_ratio` | Left and right turns as a share of the through volume | `1/6` |
| `random_seed` | Seed of the generated arrivals (`--seed` overrides it) | `23423` |
| `simulation_duration` | Seconds of generated demand | `900` |

Yellow, all-red, flashing don't-walk and LPI times follow from `ped_phasing` and `ped_subsetting`.

#### Outputs and known limitations

- Each run writes one text file to the repo's `Results/` folder (wherever `main.py` is started
  from), named after the control type, penetration, EV ratio, phasing, turning treatment,
  pedestrian demand symmetry, weights (`multi_scale` only), pedestrian level, cyclist level and
  `random_seed`, e.g. `multi_scale_penetration(1)_EVratio(0.5)_Concurrent_permitted_right_Asymmetric_(0.5, 0.1, 0.3)_LowPed_seed(23423).txt`.
  The cyclist level is added only when it is not the default 0.01 (`_MedBike`, `_HighBike`),
  so earlier file names stay the same. A rate outside the table above is written by its value
  (`ped0.05`, `bike0.025`).
- The vehicle volume type (`--volume`) is not in the results file name: runs that differ only
  in it write the same file.
- The SUMO queue, tripinfo and SSM outputs of each run go to
  `environment/simulation_data/single_intersection/` under the run's name (its results file
  name plus the volume type, with spaces and commas replaced by `_`), and are kept, about
  5–10 MB per run. The SSM file is what the conflict counts are computed from: each pair of
  road users counts once, in its group (bike–bike and vehicle–bike: minimum TTC ≤ 1.5 s;
  vehicle–vehicle: ≤ 1 s). Results files written before 30 Nov 2026 counted each car–bike pair about twice and put most of the others in the car–car count (a precedence slip in `get_number_of_conflicts`, fixed on 30 Nov 2026).
- **Runs can go in parallel** (different seeds, settings or control types): each run writes its
  routes to its own temporary file, which SUMO gets through `--route-files` instead of the
  `.sumocfg`'s `network_model/single_intersection.rou.xml`, and solves its GAMS models in its
  own temporary folder (`MpcAgent.work_dir`, deleted by `MpcAgent.close()` at the end; a run
  that fails keeps it, with GAMS's listing files).
- The slower-scale GAMS models (`agent/gams_models/unified_four_legs_three_lanes_slower_Bikes_*.gms`)
  no longer divide `f_dist` and `f_delay` by `sum(i, sum(j, vehicle_indi(i,j)))`. GAMS evaluates
  that sum over a set as 1 when there is any vehicle and 0 when there is none, so it divided by 1
  (`f_dist` and `f_delay` are totals over the vehicles, not averages) or, for an empty
  intersection, by 0. Without it the results with vehicles are the same. `main.py` still does not solve
  without vehicles (it keeps the current phase); the HAC's MPC teacher does.
- "number of times each phase happened" in the results is the phase's total seconds divided
  by 5 (seconds in 5 s steps), not a count of how often the phase started.

## Key Results

### Single intersection (SUMO simulation)
The intersection on Denny Way and Faireview, Downtown Seattle, Washington:
<p align="center">
  <img src="Slides/Picture11.png" width="60%"/>
</p>

#### Performance Metrics:  
- Total and per-mode loss time, waiting time, and queue length (vehicles, pedestrians, cyclists)
- Fuel and energy consumption by vehicle type (ICE, EV)
- Traffic conflict counts (safety metric)

Compared to an actuated signal baseline (permitted right), M²SVCC achieves the following under medium active user demand in the concurrent-permitted setting:  
| Metric | Actuated | M²SVCC | Improvement |
|---|---|---|---|
| Fuel consumption (mg/veh) | ~103 | ~68 | **~34%** |
| Vehicle waiting time (s/veh) | ~44 | ~38 | **~14%** |
| Vehicle time loss (s/veh) | ~67 | ~56 | **~16%** |
| Bike waiting time (s/bike) | ~36 | ~23 | **~35%** |
| Bike time loss (s/bike) | ~48 | ~34 | **~29%** |
| Pedestrian time loss (s/ped) | ~48 | ~37 | **~24%** |
| Veh–pedestrian conflicts | 261 | 231 | **~11%** |

Sustainability improvements (fuel and energy reduction) are consistent across all signal settings.
The framework also exposes clear policy trade-offs:
- **Concurrent-permitted right**: best overall mobility for all modes
- **Concurrent-protected right**: best safety for active users under high demand
- **Exclusive phase**: eliminates vehicle–pedestrian conflicts entirely under high demand (conflicts → 0)
- **Concurrent-delayed turn**: most balanced across all three dimensions

<p align="center">
  <img src="Slides/Picture22.png" width="90%"/>
</p>

### Mcity network real-world testing, University of Michigan, Michigan
Deployment at Mcity physical automated vehicle testbed, University of Michigan:  
![Deployment at Mcity physical automated vehicle testbed, University of Michigan](Slides/Screencast-from-2024-07-09-12-28-35.gif)

evaluated performance in simulation and real-world deployment (Mcity testbed), achieving >25% improvement in system efficiency:
<table>
  <tr>
    <td align="center">
      <img src="Slides/Picture1.png" width="400">
    </td>
    <td align="center">
      <img src="Slides/Picture2.png" width="400">
    </td>
  </tr>
</table>


## Contributors

- **Shakiba Naderian** · University of Washington · [naderian@uw.edu](mailto:naderian@uw.edu)
- **Qiangqiang Guo** · Google · [guoqq77@gmail.com](mailto:guoqq77@gmail.com)
- **Xuegang (Jeff) Ban** · University of Washington

## Related work

> Naderian, S., et al. (2026). *Multimodal MultiScale Signal-Vehicle Coupled Control*, Transportation Research Part C: Emerging Technologies. [(link)](https://www.sciencedirect.com/science/article/pii/S0968090X26004183)
  
> Guo, Q., & Ban, X. (2023). *A multi-scale control framework for urban traffic control with connected and automated vehicles* Transportation Research Part B. [(link)](https://www.sciencedirect.com/science/article/abs/pii/S0191261523001121)

Real-world validation of the base SVCC model was conducted at the Mcity connected and automated testbed:

> Naderian, S., et al. (2025). *Testing Multiscale Signal-Vehicle Coupled Control with Connected and Automated Vehicles through remote access of Mcity 2.0* [(link)](https://papers.ssrn.com/sol3/papers.cfm?abstract_id=5202811)


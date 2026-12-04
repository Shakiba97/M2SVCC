"""Training demand of any shape, and the route file that plays it.

The repo's generator (environment/sumo_routes_generator.py) spreads three numbers per episode
(the vehicle volume, poisson_gamma_pedestrian and poisson_gamma_bike) over fixed shares:
eastbound and northbound cars heaviest, turns 1/6 of through, sidewalks 6:3:2:1. A Demand
instead gives every movement its own rate in every time interval, so the agent can be
trained on symmetric or asymmetric demand from any direction and on any lane:

  cars         12 movements (through, left, right of each approach), veh/h. Lane 3 carries the
               right turns and a share of the through cars (through_shared), lane 4 the other
               through cars, lane 5 the left turns (the network's lane connections).
  pedestrians  12 walks: each side crossing in both directions and the 4 diagonals, ped/s.
               SUMO routes the diagonal walkers, as the repo's diagonal flows: over the diagonal
               crossing in Exclusive, over two side crossings in Concurrent.
  cyclists     12 movements, bikes/s; through and right turns from bike lane 1, left from lane 2.

write_routes writes it in the repo's route-file format (the repo's own vTypes and routes, car
ids <route>_<n>, cyclist ids containing "bike", the repo's CAV / HDV / EV draws), so the
environment, its metrics and the MPC read it unchanged. sample_demand draws one episode's
demand from the HACConfig demand_* ranges.
"""
import random
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

APPROACHES = ("W", "S", "E", "N")
AXES = (("W", "E"), ("S", "N"))
# The repo's route ids per approach and movement.
MOVES = {"W": {"through": "WE", "left": "WN", "right": "WS"},
         "S": {"through": "SN", "left": "SW", "right": "SE"},
         "E": {"through": "EW", "left": "ES", "right": "EN"},
         "N": {"through": "NS", "left": "NE", "right": "NW"}}
CAR_LANE = {"through": 4, "left": 5, "right": 3}
SHARED_LANE = 3                     # right turns and through
BIKE_LANE = {"through": 1, "right": 1, "left": 2}
# Pedestrian walks (start sidewalk, end sidewalk). An approach's incoming sidewalk ends at a
# corner walking area (2_1: SW :1_w3, 3_1: SE :1_w2, 4_1: NE :1_w1, 5_1: NW :1_w0); the outgoing
# sidewalks start at 1_2: NW, 1_3: SW, 1_4: SE, 1_5: NE. Each side walk crosses one leg, along the
# path in SIDE_PATHS (as the repo's NS_ped / SN_ped / WE_ped / EW_ped routes): without it SUMO
# sends some walkers whose start and end are on the same road around the far end of that road.
SIDE_WALKS = {"W": (("2_1", "1_2"), ("5_1", "1_3")),    # c5, northbound and southbound
              "N": (("5_1", "1_5"), ("4_1", "1_2")),    # c0, eastbound and westbound
              "E": (("4_1", "1_4"), ("3_1", "1_5")),    # c2, southbound and northbound
              "S": (("3_1", "1_3"), ("2_1", "1_4"))}    # c4, westbound and eastbound
_CORNER_IN = {"2_1": ":1_w3", "3_1": ":1_w2", "4_1": ":1_w1", "5_1": ":1_w0"}
_CORNER_OUT = {"1_2": ":1_w0", "1_3": ":1_w3", "1_4": ":1_w2", "1_5": ":1_w1"}
_LEG_CROSSING = {"W": ":1_c5", "N": ":1_c0", "E": ":1_c2", "S": ":1_c4"}
SIDE_PATHS = {w: f"{w[0]} {_CORNER_IN[w[0]]} {_LEG_CROSSING[leg]} {_CORNER_OUT[w[1]]} {w[1]}"
              for leg, walks in SIDE_WALKS.items() for w in walks}
DIAG_WALKS = (("2_1", "1_5"), ("4_1", "1_3"), ("3_1", "1_2"), ("5_1", "1_4"))
# Total pedestrian and cyclist rates of the repo's generator per unit of poisson_gamma_*:
# pedestrians 6 (side walks) + 4 x 1.5 (diagonals); cyclists the sum of its 12 flow shares.
PED_TOTAL_PER_GAMMA = 12.0
BIKE_TOTAL_PER_GAMMA = 11.5
PATTERNS = ("symmetric", "axis", "single", "random")
SHAPES = ("flat", "rising", "falling", "peak")


@dataclass
class Demand:
    interval: float                     # length of one time interval [s]
    cars: dict                          # route -> veh/h in each interval
    through_shared: dict                # approach -> share of its through cars departing on lane 3
    peds: dict                          # (start, end) -> ped/s in each interval
    bikes: dict                         # route -> bikes/s in each interval
    info: dict = field(default_factory=dict)    # what was drawn, for the logs


# ------------------------------------------------------------------------------ route file
def write_routes(demand, paras, path):
    """Rewrite the route file at path (written by the repo's generator, whose vTypes and routes
    are kept) with this demand. Returns (cav_ids, hdv_ids, veh_id_with_ev) as the repo's
    generator does. Arrivals: cars one Bernoulli draw per second and movement (random_seed),
    as the repo; pedestrians and cyclists SUMO Poisson flows (SUMO's seed)."""
    root = ET.parse(path).getroot()
    header = [ET.tostring(el, encoding="unicode").strip() for el in root if el.tag in ("vType", "route")]
    rng = random.Random(paras["random_seed"])
    T = int(paras["simulation_duration"])
    n_int = len(next(iter(demand.cars.values())))
    items = []                          # (time, order, xml): SUMO reads route files in time order
    cav, hdv = set(), set()
    for a in APPROACHES:
        for kind, route in MOVES[a].items():
            rates, k = demand.cars[route], 0
            for t in range(T):
                if rng.random() < rates[min(int(t // demand.interval), n_int - 1)] / 3600.0:
                    lane = CAR_LANE[kind]
                    if kind == "through" and rng.random() < demand.through_shared[a]:
                        lane = SHARED_LANE
                    vid = f"{route}_{k}"
                    k += 1
                    is_cav = rng.random() < paras["penetration"]
                    (cav if is_cav else hdv).add(vid)
                    color = ' color="0,1,0"' if is_cav else ""
                    items.append((t, 2, f'<vehicle id="{vid}" type="cars" route="{route}" depart="{t}" '
                                        f'departLane="{lane}"{color}/>'))
    for i in range(n_int):
        b, e = i * demand.interval, min((i + 1) * demand.interval, T)
        if b >= T:
            break
        for (start, end), rates in demand.peds.items():
            if rates[i] > 1e-9:
                side = SIDE_PATHS.get((start, end))
                walk = f'edges="{side}"' if side else f'from="{start}" to="{end}"'
                items.append((b, 0, f'<personFlow id="ped_{start}_{end}_{i}" begin="{b:g}" end="{e:g}" '
                                    f'period="exp({rates[i]:.6g})" departPos="100"><walk {walk}/></personFlow>'))
        for a in APPROACHES:
            for kind, route in MOVES[a].items():
                r = demand.bikes[route][i]
                if r > 1e-9:
                    items.append((b, 1, f'<flow id="{route}-bike_{i}" begin="{b:g}" end="{e:g}" period="exp({r:.6g})" '
                                        f'type="bike" route="{route}" departLane="{BIKE_LANE[kind]}"/>'))
    items.sort(key=lambda x: (x[0], x[1]))
    with open(path, "w") as f:
        f.write("<routes>\n")
        for line in header + [x[2] for x in items]:
            f.write("    " + line + "\n")
        f.write("</routes>\n")
    veh_id_with_ev = {"cav_ice": set(), "cav_ev": set(), "hdv_ice": set(), "hdv_ev": set()}
    for vid in sorted(cav):
        veh_id_with_ev["cav_ev" if rng.random() < paras["ratio_ev"] else "cav_ice"].add(vid)
    for vid in sorted(hdv):
        veh_id_with_ev["hdv_ev" if rng.random() < paras["ratio_ev"] else "hdv_ice"].add(vid)

    def groups(ids):
        we = {v for v in ids if v.startswith("WE_")}
        ew = {v for v in ids if v.startswith("EW_")}
        return {"we": we, "ew": ew, "others": ids - we - ew, "all": set(ids)}
    return groups(cav), groups(hdv), veh_id_with_ev


# --------------------------------------------------------------------------- building demand
def profile(shape, floor, n):
    """Factor of each of n intervals: 1 at the peak, floor at the lowest."""
    x = np.linspace(0.0, 1.0, n) if n > 1 else np.ones(1)
    if shape == "flat":
        f = np.ones(n)
    elif shape == "rising":
        f = floor + (1 - floor) * x
    elif shape == "falling":
        f = 1 - (1 - floor) * x
    else:                               # peak in the middle interval(s), floor at both ends
        d = np.abs(np.arange(n) - (n - 1) / 2)
        d = (d - d.min()) / (d.max() - d.min()) if n > 2 else np.zeros(n)
        f = 1 - (1 - floor) * d
    return f


def make_demand(interval, n_int, veh_peak, turns, through_shared, veh_profile,
                ped_total, ped_leg_share, ped_dir_share, ped_diag_share, ped_diag_split, ped_profile,
                bike_total, bike_share, bike_turns, bike_profile, info=None):
    """Demand from its parts.
    veh_peak[a]       peak car volume of approach a [veh/h]
    turns[a]          (left share, right share) of approach a's cars; through is the rest
    veh_profile[a]    factor of each interval
    ped_total         pedestrians per second over all walks
    ped_leg_share[l]  share of the side walkers crossing leg l (sums to 1)
    ped_dir_share[l]  share of leg l's walkers going the first way of SIDE_WALKS[l]
    ped_diag_share    share of all walkers on the diagonal walks, split by ped_diag_split (sums to 1)
    ped_profile[u]    factor of each interval for leg u, or "diag"
    bike_total, bike_share[a], bike_turns[a], bike_profile[a]: the same for cyclists
    """
    cars, bikes, peds = {}, {}, {}
    for a in APPROACHES:
        left, right = turns[a]
        share = {"through": 1 - left - right, "left": left, "right": right}
        bl, br = bike_turns[a]
        bshare = {"through": 1 - bl - br, "left": bl, "right": br}
        for kind, route in MOVES[a].items():
            cars[route] = [float(x) for x in veh_peak[a] * share[kind] * veh_profile[a]]
            bikes[route] = [float(x) for x in bike_total * bike_share[a] * bshare[kind] * bike_profile[a]]
    for leg in APPROACHES:
        first, second = SIDE_WALKS[leg]
        side = ped_total * (1 - ped_diag_share) * ped_leg_share[leg] * ped_profile[leg]
        peds[first] = [float(x) for x in side * ped_dir_share[leg]]
        peds[second] = [float(x) for x in side * (1 - ped_dir_share[leg])]
    for walk, s in zip(DIAG_WALKS, ped_diag_split):
        peds[walk] = [float(x) for x in ped_total * ped_diag_share * s * ped_profile["diag"]]
    return Demand(interval=interval, cars=cars, through_shared=dict(through_shared), peds=peds, bikes=bikes,
                  info=dict(info or {}))


def uniform_demand(cfg, veh_peak, ped_gamma, bike_gamma, left=0.2, right=0.2, through_shared=0.25,
                   diag_share=0.5):
    """The same flat demand on every approach, crossing and direction (used for the saturation
    check). ped_gamma / bike_gamma are the repo's poisson_gamma_* with the same total rate."""
    n = cfg.demand_intervals
    flat = {u: np.ones(n) for u in APPROACHES + ("diag",)}
    even = {a: 0.25 for a in APPROACHES}
    return make_demand(cfg.simulation_duration / n, n, {a: veh_peak for a in APPROACHES},
                       {a: (left, right) for a in APPROACHES}, {a: through_shared for a in APPROACHES}, flat,
                       PED_TOTAL_PER_GAMMA * ped_gamma, even, {a: 0.5 for a in APPROACHES}, diag_share,
                       (0.25,) * 4, flat, BIKE_TOTAL_PER_GAMMA * bike_gamma, even,
                       {a: (left, right) for a in APPROACHES}, flat,
                       info={"pattern": "uniform", "veh_peak": veh_peak, "ped_gamma": ped_gamma,
                             "bike_gamma": bike_gamma})


def _pattern(rng, kind, min_share):
    """Weights of the four approaches (or legs), the largest 1."""
    if kind == "symmetric":
        w = {a: 1.0 for a in APPROACHES}
    elif kind == "axis":
        heavy = AXES[rng.integers(2)]
        low = rng.uniform(min_share, 1.0)
        w = {a: 1.0 if a in heavy else low for a in APPROACHES}
    elif kind == "single":
        top = APPROACHES[rng.integers(4)]
        w = {a: 1.0 if a == top else rng.uniform(min_share, 1.0) for a in APPROACHES}
    else:
        w = {a: rng.uniform(min_share, 1.0) for a in APPROACHES}
        m = max(w.values())
        w = {a: v / m for a, v in w.items()}
    return w


def _in_third(rng, lo, hi, third):
    step = (hi - lo) / 3.0
    return rng.uniform(lo + third * step, lo + (third + 1) * step)


def total_cap(cfg, ped_gamma, bike_gamma):
    """Cap on the sum of the approaches' peak car volumes: demand_veh_total_cap[0] up to medium
    pedestrian / cyclist load, falling linearly to demand_veh_total_cap[1] at the top of both ranges."""
    (p0, p1), (b0, b1) = cfg.demand_ped_gamma, cfg.demand_bike_gamma
    load = 0.5 * ((ped_gamma - p0) / (p1 - p0) + (bike_gamma - b0) / (b1 - b0))
    hi, lo = cfg.demand_veh_total_cap
    return hi - (hi - lo) * min(max((load - 0.5) / 0.5, 0.0), 1.0)


def repo_like_demand(cfg, rotation, scale, ped_gamma, bike_gamma, low, high, ratio):
    """The repo generator's asymmetric car demand (configs/set_parameters.py set_volume_paras and
    environment/sumo_routes_generator.py), rotated by `rotation` approaches (0-3) around the junction.
    Unrotated: through W and S ramp low -> high veh/h, E and N half that; the turns of W and N are
    ratio x the heavy through rate, those of S and E ratio x the light one. Rotation 1 gives S what W
    had, E what S had, N what E had and W what N had, so every approach plays every role over the
    four rotations (cfg.train_repo_every). Volumes x scale; the same linear ramp low -> high on every
    approach; pedestrians and cyclists even over legs and approaches at the repo-equivalent totals."""
    n = cfg.demand_intervals
    hi_t, lo_t = high * scale, high * scale / 2          # peak through volume, heavy and light
    base = {"W": (hi_t, ratio * hi_t), "S": (hi_t, ratio * lo_t), "E": (lo_t, ratio * lo_t), "N": (lo_t, ratio * hi_t)}
    rot = {APPROACHES[(i + rotation) % 4]: base[a] for i, a in enumerate(APPROACHES)}
    veh_peak = {a: t + 2 * turn for a, (t, turn) in rot.items()}
    turns = {a: (turn / veh_peak[a], turn / veh_peak[a]) for a, (t, turn) in rot.items()}
    ramp = profile("rising", low / high, n)
    flat = {u: np.ones(n) for u in APPROACHES + ("diag",)}
    even = {a: 0.25 for a in APPROACHES}
    info = {"cell": f"repo_rot{rotation}", "veh_peak": round(hi_t, 1), "ped_gamma": ped_gamma, "bike_gamma": bike_gamma,
            "veh_pattern": f"repo_rot{rotation}", "ped_pattern": "even", "bike_pattern": "even",
            "veh_busiest": round(max(veh_peak.values()), 1), "veh_total": round(sum(veh_peak.values()), 1),
            "veh_capped": False}
    return make_demand(cfg.simulation_duration / n, n, veh_peak, turns, {a: 0.25 for a in APPROACHES},
                       {a: ramp for a in APPROACHES}, PED_TOTAL_PER_GAMMA * ped_gamma, even,
                       {a: 0.5 for a in APPROACHES}, 0.5, (0.25,) * 4, flat, BIKE_TOTAL_PER_GAMMA * bike_gamma, even,
                       {a: (ratio, ratio) for a in APPROACHES}, flat, info=info)


def single_approach_gain(demand, interval=-1):
    """Per axis ("WE", "SN"): the share of that axis's green time that the single-approach phases
    (through + left of one approach, then the other approach's) save over the paired phases (both
    throughs, then both lefts), from the critical lane flows in one interval (default the last).
    Paired phases need max(T_a, T_b) + max(L_a, L_b); the sequence single a -> both throughs ->
    single b needs max(L_a + T_b, T_a + L_b) (a dual ring). T = the busier through lane (lane 4,
    or lane 3 with its right turns), L = the left lane. 0 when the approaches are alike."""
    out = {}
    for a, b in AXES:
        f = {}
        for x in (a, b):
            t, l, r = (demand.cars[MOVES[x][k]][interval] for k in ("through", "left", "right"))
            s = demand.through_shared[x]
            f[x] = (max(t * (1 - s), t * s + r), l)
        paired = max(f[a][0], f[b][0]) + max(f[a][1], f[b][1])
        ring = max(f[a][1] + f[b][0], f[a][0] + f[b][1])
        out[a + b] = 1.0 - ring / paired if paired > 0 else 0.0
    return out


def skewed_demand(cfg, rng, ped_gamma, bike_gamma):
    """Strongly lopsided car traffic, for the training mix (cfg.train_mix = "skewed", README
    Departures 15): one busy approach, or two busy neighbouring ones (share cfg.train_skew_two),
    each with a heavy through (cfg.train_skew_through) AND a heavy left (cfg.train_skew_left); the
    other approaches carry cfg.train_skew_quiet x the busy approach's movements. Then the single-
    approach phase of a busy approach saves about a quarter of its axis's green time over the paired
    phases (single_approach_gain), against at most 9% in the repo's asymmetric traffic, so phases 1,
    2, 5 and 6 clearly pay off. Two busy approaches are neighbours (W+S, S+E, E+N, N+W), one per axis,
    so both axes reward their single-approach phase; their volumes are x cfg.train_skew_two_scale to
    stay below capacity. One time profile for all approaches (a SHAPES shape, floor drawn from
    demand_profile_floor), so the skew holds all episode. Pedestrians and cyclists even over legs
    and approaches at the repo-equivalent totals, as in repo_like_demand."""
    n = cfg.demand_intervals
    two = rng.uniform() < cfg.train_skew_two
    first = int(rng.integers(4))
    busy = [APPROACHES[first]] + ([APPROACHES[(first + 1) % 4]] if two else [])
    k = cfg.train_skew_two_scale if two else 1.0
    peak, turns = {}, {}
    for a in busy:
        t = k * rng.uniform(*cfg.train_skew_through)
        l = k * rng.uniform(*cfg.train_skew_left)
        peak[a] = (t, l, 0.15 * t)
    ref = [peak[a] for a in busy]
    for a in APPROACHES:
        if a not in peak:
            q = rng.uniform(*cfg.train_skew_quiet)
            t, l, r = ref[int(rng.integers(len(ref)))]
            peak[a] = (q * t, q * l, q * r)
    veh_peak = {a: t + l + r for a, (t, l, r) in peak.items()}
    turns = {a: (l / veh_peak[a], r / veh_peak[a]) for a, (t, l, r) in peak.items()}
    shape = profile(SHAPES[rng.integers(len(SHAPES))], rng.uniform(*cfg.demand_profile_floor), n)
    flat = {u: np.ones(n) for u in APPROACHES + ("diag",)}
    even = {a: 0.25 for a in APPROACHES}
    cell = f"skew{len(busy)}_{''.join(busy)}"
    info = {"cell": cell, "veh_peak": round(max(t for t, _, _ in peak.values()), 1), "ped_gamma": ped_gamma,
            "bike_gamma": bike_gamma, "veh_pattern": cell, "ped_pattern": "even", "bike_pattern": "even",
            "veh_busiest": round(max(veh_peak.values()), 1), "veh_total": round(sum(veh_peak.values()), 1),
            "veh_capped": False}
    d = make_demand(cfg.simulation_duration / n, n, veh_peak, turns, {a: 0.25 for a in APPROACHES},
                    {a: shape for a in APPROACHES}, PED_TOTAL_PER_GAMMA * ped_gamma, even,
                    {a: 0.5 for a in APPROACHES}, 0.5, (0.25,) * 4, flat, BIKE_TOTAL_PER_GAMMA * bike_gamma, even,
                    {a: (1 / 6, 1 / 6) for a in APPROACHES}, flat, info=info)
    gain = single_approach_gain(d, int(np.argmax(shape)))
    d.info["single_gain"] = {ax: round(g, 3) for ax, g in gain.items()}
    return d


def sample_demand(cfg, rng, cell):
    """One episode's demand. cell = (vehicle, pedestrian, cyclist) third of each level range
    (0 low, 1 medium, 2 high); the spatial pattern, turning shares, lane use and time profile
    of each mode are drawn independently. A mode with the "symmetric" pattern is symmetric
    throughout the episode: every approach (or leg) gets the same peak, time profile and turning
    shares (pedestrians: both directions of a crossing and the four diagonals alike)."""
    n = cfg.demand_intervals
    turn_lo, turn_hi = cfg.demand_turn_share
    floor_lo, floor_hi = cfg.demand_profile_floor

    def prof():
        return profile(SHAPES[rng.integers(len(SHAPES))], rng.uniform(floor_lo, floor_hi), n)

    def per_unit(units, same, draw):
        """draw() for each unit, or one draw shared by all units when the pattern is symmetric."""
        if same:
            x = draw()
            return {u: x for u in units}
        return {u: draw() for u in units}

    def turn_pair():
        return rng.uniform(turn_lo, turn_hi), rng.uniform(turn_lo, turn_hi)

    veh_level = _in_third(rng, *cfg.demand_veh_peak, cell[0])
    ped_gamma = _in_third(rng, *cfg.demand_ped_gamma, cell[1])
    bike_gamma = _in_third(rng, *cfg.demand_bike_gamma, cell[2])
    pv, pp, pb = (PATTERNS[rng.integers(len(PATTERNS))] for _ in range(3))
    wv = _pattern(rng, pv, cfg.demand_min_share)
    veh_peak = {a: veh_level * wv[a] for a in APPROACHES}
    cap = total_cap(cfg, ped_gamma, bike_gamma)
    capped = sum(veh_peak.values()) > cap
    if capped and pv == "symmetric":    # stays symmetric: every approach scaled down alike
        veh_peak = {a: cap / len(APPROACHES) for a in APPROACHES}
    elif capped:                        # the busiest keeps its level, the other approaches are scaled down
        top = max(veh_peak, key=veh_peak.get)
        rest = sum(v for a, v in veh_peak.items() if a != top)
        k = (cap - veh_peak[top]) / rest
        veh_peak = {a: v if a == top else v * k for a, v in veh_peak.items()}
    wp = _pattern(rng, pp, cfg.demand_min_share)
    wb = _pattern(rng, pb, cfg.demand_min_share)
    sp, sb = sum(wp.values()), sum(wb.values())
    sym_v, sym_p, sym_b = pv == "symmetric", pp == "symmetric", pb == "symmetric"
    turns = per_unit(APPROACHES, sym_v, turn_pair)
    bike_turns = per_unit(APPROACHES, sym_b, turn_pair)
    info = {"cell": "".join("LMH"[c] for c in cell), "veh_peak": round(veh_level, 1), "ped_gamma": round(ped_gamma, 4),
            "bike_gamma": round(bike_gamma, 4), "veh_pattern": pv, "ped_pattern": pp, "bike_pattern": pb,
            "veh_busiest": round(max(veh_peak.values()), 1), "veh_total": round(sum(veh_peak.values()), 1),
            "veh_capped": capped}
    return make_demand(
        cfg.simulation_duration / n, n,
        veh_peak=veh_peak, turns=turns,
        through_shared=per_unit(APPROACHES, sym_v, lambda: rng.uniform(0.0, cfg.demand_through_shared_max)),
        veh_profile=per_unit(APPROACHES, sym_v, prof),
        ped_total=PED_TOTAL_PER_GAMMA * ped_gamma, ped_leg_share={a: wp[a] / sp for a in APPROACHES},
        ped_dir_share={a: 0.5 for a in APPROACHES} if sym_p else {a: rng.uniform(0.0, 1.0) for a in APPROACHES},
        ped_diag_share=rng.uniform(*cfg.demand_diag_share),
        ped_diag_split=(0.25,) * 4 if sym_p else tuple(rng.dirichlet(np.ones(4))),
        ped_profile=per_unit(APPROACHES + ("diag",), sym_p, prof),
        bike_total=BIKE_TOTAL_PER_GAMMA * bike_gamma, bike_share={a: wb[a] / sb for a in APPROACHES},
        bike_turns=bike_turns, bike_profile=per_unit(APPROACHES, sym_b, prof), info=info)

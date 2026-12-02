"""Stand-alone checks of the sampled training demand (hrl/env/demand.py), no SUMO run.
Run: python tests/test_demand.py"""
import os
import re
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hrl  # noqa: E402,F401  (sys.path setup)
from hac_config import HACConfig  # noqa: E402
from hrl.env.demand import (APPROACHES, BIKE_TOTAL_PER_GAMMA, DIAG_WALKS, MOVES, PED_TOTAL_PER_GAMMA,  # noqa: E402
                            SIDE_PATHS, profile, sample_demand, total_cap, uniform_demand, write_routes)
from hrl.runner import _cell, episode_demand, eval_demand  # noqa: E402

REPO_HEADER = """<routes>
    <vType id="cars" accel="3" decel="5" sigma="1" length="5" minGap="2" maxSpeed="13"/>
    <vType id="bike" vClass="bicycle"/>
    <route id="WE" edges="2_1 1_4"/>
</routes>
"""


def test_cells_are_stratified():
    for start in (0, 27, 54):
        cells = {_cell((0, 0), i) for i in range(start, start + 27)}
        assert len(cells) == 27
    cfg = HACConfig()
    a = [episode_demand(cfg, "train", ep)[2].info for ep in range(3)]
    b = [episode_demand(cfg, "train", ep)[2].info for ep in range(3)]
    assert a == b                                           # reproducible from base_seed
    assert eval_demand(cfg, 0)[1].info == eval_demand(HACConfig().update({"base_seed": 7}), 0)[1].info


def test_levels_and_totals():
    cfg = HACConfig()
    rng = np.random.default_rng(3)
    for cell in [(0, 0, 0), (1, 2, 0), (2, 2, 2)]:
        d = sample_demand(cfg, rng, cell)
        lo, hi = cfg.demand_veh_peak
        step = (hi - lo) / 3
        assert lo + cell[0] * step - 1e-6 <= d.info["veh_peak"] <= lo + (cell[0] + 1) * step + 1e-6
        # The busiest approach's peak (over the intervals) is the drawn level.
        peak = max(max(sum(d.cars[r][i] for r in MOVES[a].values()) for i in range(cfg.demand_intervals))
                   for a in APPROACHES)
        assert abs(peak - d.info["veh_busiest"]) < 0.2, (peak, d.info)
        assert d.info["veh_capped"] or d.info["veh_busiest"] == d.info["veh_peak"]
        # Pedestrian and cyclist totals at their peaks are at most the drawn level's total rate.
        ped_peak = sum(max(v) for v in d.peds.values())
        assert ped_peak <= PED_TOTAL_PER_GAMMA * (d.info["ped_gamma"] + 5e-5)     # info is rounded to 4 decimals
        bike_peak = sum(max(v) for v in d.bikes.values())
        assert bike_peak <= BIKE_TOTAL_PER_GAMMA * (d.info["bike_gamma"] + 5e-5)
        for a in APPROACHES:
            through = d.cars[MOVES[a]["through"]][0]
            assert through >= 0 and 0 <= d.through_shared[a] <= cfg.demand_through_shared_max
        # The four approaches' peaks stay under the load-dependent cap.
        peaks = sum(max(sum(d.cars[r][i] for r in MOVES[a].values()) for i in range(cfg.demand_intervals))
                    for a in APPROACHES)
        assert peaks <= total_cap(cfg, d.info["ped_gamma"], d.info["bike_gamma"]) + 0.5, (peaks, d.info)
    assert total_cap(cfg, 0.045, 0.02) == 3200 and total_cap(cfg, 0.085, 0.035) == 2400
    assert total_cap(cfg, 0.005, 0.005) == 3200


def test_symmetric_is_symmetric():
    cfg = HACConfig()
    rng = np.random.default_rng(5)
    seen = 0
    for _ in range(60):
        d = sample_demand(cfg, rng, (1, 1, 1))
        if d.info["veh_pattern"] == "symmetric":
            seen += 1
            for kind in ("through", "left", "right"):
                rows = np.array([d.cars[MOVES[a][kind]] for a in APPROACHES])
                assert np.allclose(rows, rows[0]), kind              # every approach, every interval
        if d.info["ped_pattern"] == "symmetric":
            rows = np.array(list(d.peds.values())[:8])                # the 8 side walks
            assert np.allclose(rows, rows[0])
    assert seen > 0


def test_profiles():
    n = 6
    assert np.allclose(profile("flat", 0.5, n), 1)
    r = profile("rising", 0.5, n)
    assert r[0] == 0.5 and r[-1] == 1 and np.all(np.diff(r) > 0)
    for shape in ("flat", "rising", "falling", "peak"):
        f = profile(shape, 0.4, n)
        assert abs(f.max() - 1) < 1e-12, shape                   # every shape reaches its peak
        assert f.min() >= 0.4 - 1e-12
    assert np.allclose(profile("peak", 0.4, n), [0.4, 0.7, 1, 1, 0.7, 0.4])


def test_route_file():
    cfg = HACConfig()
    d = uniform_demand(cfg, 600.0, 0.04, 0.02, left=0.2, right=0.2, through_shared=0.3)
    paras = {"random_seed": 1, "simulation_duration": 900, "penetration": 0.5, "ratio_ev": 0.5}
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "r.rou.xml")
        with open(path, "w") as f:
            f.write(REPO_HEADER)
        cav, hdv, ev = write_routes(d, paras, path)
        text = open(path).read()
    assert '<vType id="cars"' in text and '<route id="WE"' in text          # the repo's header kept
    times = [float(m) for m in re.findall(r'(?:depart|begin)="([0-9.]+)"', text)]
    assert times == sorted(times)                                        # SUMO reads in time order
    cars = re.findall(r'<vehicle id="([A-Z]{2})_\d+"[^>]*departLane="(\d)"', text)
    lanes = {(r, int(l)) for r, l in cars}
    assert ("WE", 3) in lanes and ("WE", 4) in lanes and ("WN", 5) in lanes and ("WS", 3) in lanes
    assert not any(l == 3 for r, l in cars if r == "WN")
    n_cars = len(cars)
    assert abs(n_cars - 4 * 600 * 900 / 3600) < 4 * np.sqrt(600), n_cars       # Poisson-like count
    assert cav["all"] | hdv["all"] == {m.split('"')[1] for m in re.findall(r'<vehicle id="[^"]+"', text)}
    assert ev["cav_ev"] | ev["cav_ice"] == cav["all"]
    assert all("bike" in m for m in re.findall(r'<flow id="([^"]+)"', text))
    assert not any("bike" in v for v in cav["all"] | hdv["all"])
    for (start, end), path_edges in SIDE_PATHS.items():
        assert f'edges="{path_edges}"' in text
    for start, end in DIAG_WALKS:
        assert f'from="{start}" to="{end}"' in text


def test_strip_ssm():
    # cfg.train_ssm = False: the repo generator's SSM device parameters go, nothing else changes.
    from hrl.env.sumo_env import strip_ssm
    with open(os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                           "environment", "sumo_routes_generator.py")) as f:
        gen = f.read()
    params = re.findall(r'<param key="(?:has\.ssm\.device|device\.ssm\.[a-z]+)"[^>]*/>', gen)
    assert len(params) >= 2
    text = '<vType id="cars" accel="2.6">\n    ' + "\n    ".join(params) + '\n</vType>\n<vehicle id="WE_0"/>\n'
    out = strip_ssm(text)
    assert "ssm" not in out and '<vType id="cars" accel="2.6">' in out and '<vehicle id="WE_0"/>' in out
    assert strip_ssm(out) == out


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print(f"{name}: ok")

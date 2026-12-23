"""SUMO interface for the HAC agent.

Subclasses the repo's SingleIntersection so routes, the network graph, pedestrian
demand estimates, conflict counting and the performance metrics are exactly the
ones used for the MPC and actuated runs. Differences:
  * routes (generated exactly as in main.py), tripinfo and queue outputs go to the run
    folder, so HAC never reads or writes the shared network_model/single_intersection.rou.xml
    that main.py uses (a baseline and a HAC run can share the machine);
  * optional ballistic position update (matches the CBF / world-model kinematics);
  * SUMO runs through libsumo unless HAC_SUMO_BACKEND=traci (hrl/common/paths.py); the first
    start() of a process prints the SUMO version and warns if it is not cfg.sumo_version;
  * close() only closes this run's SUMO;
  * per-road-user tracking in odometer coordinates: x = position relative to the stop line,
    kept after the road user crosses, until L_exit (leaders, B_model; with cfg.cav_release "exit"
    the lower level also runs to L_exit). Car lanes and bike
    lanes are tracked (obs["lane"] indexes plan.road_lane_ids); cyclists are flagged is_bike;
  * the signal set-up is the one in configs/set_parameters.py (hrl/common/scenario.py), and the
    Exclusive cyclist lane-change rule of apply_control_commands is applied every step.
"""
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
import traci
from sumolib import checkBinary

from ..common import paths  # noqa: F401  (sys.path setup)
from environment.single_intersection import SingleIntersection
from ..common.scenario import Scenario
from ..upper.signal_plan import GREEN, SignalPlan, char_code
from ..world_model.rollout import TYPE_BIKE, TYPE_CAV, TYPE_HDV

RIGHT_TURNS = ("WS", "SE", "EN", "NW")      # the repo's right_turning_vehs (single_intersection.py)


def moving_conflict(dist, v_car, v_ped, min_car_speed):
    """The repo's right-turn car-pedestrian conflict test (distance < 5 m and distance / max(1, v_car + v_ped)
    < 2 s, SingleIntersection.get_state_cur_intersection) with the car MOVING at >= min_car_speed, so a car
    standing at the crossing while pedestrians pass is not counted (README, evaluation metrics; 12 Dec 2026)."""
    return dist < 5 and dist / max(1, v_car + v_ped) < 2 and v_car >= min_car_speed

_SSM_PARAM = re.compile(r'\s*<param key="(?:has\.ssm\.device|device\.ssm\.[A-Za-z.-]+)"[^>]*/>')


def strip_ssm(route_xml):
    """A route file's text without the SSM conflict-device parameters on its vTypes (cfg.train_ssm)."""
    return _SSM_PARAM.sub("", route_xml)


_PERSON_FLOW = re.compile(r"<personFlow\b[^>]*?(?:/>|>.*?</personFlow>)", re.S)


def cut_ped_demand(route_xml, t_end):
    """A route file's text with every pedestrian flow ending at t_end (cfg.ped_demand_end, README
    Departures 16): a personFlow that starts at or after t_end is dropped, one that ends later
    ends at t_end. Both generators (the repo's and hrl/env/demand.py) write pedestrians as
    personFlows; cars and cyclists are untouched."""
    def cut(m):
        tag = m.group(0)
        begin = float(re.search(r'\bbegin="([^"]+)"', tag).group(1))
        end = re.search(r'\bend="([^"]+)"', tag)
        if begin >= t_end:
            return ""
        if end is not None and float(end.group(1)) > t_end:
            tag = tag[:end.start(1)] + f"{t_end:g}" + tag[end.end(1):]
        return tag
    return _PERSON_FLOW.sub(cut, route_xml)


_BIKE_FLOW = re.compile(r'<flow\b[^>]*?\btype\s*=\s*"bike"[^>]*?(?:/>|>.*?</flow>)', re.S)


def cut_bike_demand(route_xml, t_end):
    """A route file's text with every cyclist flow (type "bike") ending at t_end (cfg.bike_demand_end,
    README Departures 23), as cut_ped_demand: a flow that starts at or after t_end is dropped, one
    that ends later ends at t_end. The repo generator writes one flow per movement (0-900 s, written
    'end= "900"'), hrl/env/demand.py one per movement and 150 s slot; car flows and vehicles are untouched."""
    def cut(m):
        tag = m.group(0)
        begin = float(re.search(r'\bbegin\s*=\s*"([^"]+)"', tag).group(1))
        end = re.search(r'\bend\s*=\s*"([^"]+)"', tag)
        if begin >= t_end:
            return ""
        if end is not None and float(end.group(1)) > t_end:
            tag = tag[:end.start(1)] + f"{t_end:g}" + tag[end.end(1):]
        return tag
    return _BIKE_FLOW.sub(cut, route_xml)


class HRLIntersection(SingleIntersection):
    _version_reported = False

    def __init__(self, paras, cfg, run_dir, label, demand=None):
        """demand: a hrl/env/demand.py Demand that replaces the repo generator's traffic (None keeps it)."""
        self.sim_dir = os.path.join(run_dir, "sim")
        os.makedirs(self.sim_dir, exist_ok=True)
        self.route_file = os.path.join(self.sim_dir, f"routes_{label}.rou.xml")
        self.scenario = Scenario.from_paras(paras)
        super().__init__(paras, route_file=self.route_file)
        if demand is not None:
            from .demand import write_routes
            cav_ids, hdv_ids, veh_id_with_ev = write_routes(demand, paras, self.route_file)
            paras["cav_ids"], paras["hdv_ids"], paras["veh_id_with_ev"] = cav_ids["all"], hdv_ids["all"], veh_id_with_ev
        self.cfg, self.label = cfg, label
        self.tls = next(iter(self.network_graph))
        self.plan = SignalPlan(self.network_graph, self.scenario, self.tls, dt=cfg.dt)
        self.queue_file = os.path.join(self.sim_dir, f"queues_{label}.xml")
        self.trip_file = os.path.join(self.sim_dir, f"tripinfo_{label}.xml")
        self.ssm_file = os.path.join(self.sim_dir, f"ssm_{label}.xml")
        self.tracked = {}            # vid -> {"lane", "s_stop", "link", "on_lane"}
        self._delay_seen = {}        # vid -> (sim time, delay then, delay gained in that step)
        self.controlled = set()      # CAVs currently under RL speed control
        self.cav_ids = paras["cav_ids"]
        self.ev_ids = paras["veh_id_with_ev"]["cav_ev"] | paras["veh_id_with_ev"]["hdv_ev"]
        self.sim_step = 0
        # leader_junction_foes / leader_bad_gaps: getLeader results that leaders() replaces (see there)
        self.stats = {"collisions": 0, "teleports": 0, "leader_junction_foes": 0, "leader_bad_gaps": 0}
        self.teleported = set()      # SUMO teleports jump vehicles across the junction (not red running)
        self._link_routes = {}       # signal link index -> its lanes in driving order
        self._current_index = None
        self.ssm = True              # SSM conflict device on (start(ssm=False): training without it)

    # ------------------------------------------------------------------ lifecycle
    def start(self, program="hrl", time_to_teleport=None, ssm=True):
        """program: "hrl" (the HAC sets every step's signal), "cyclic" (the fixed-time Stage 0
        baseline sets it, hrl/env/baseline.py) or "actuated" (the repo's actuated program;
        Concurrent only, the Exclusive network has none). time_to_teleport: None uses
        cfg.time_to_teleport (training episodes pass cfg.train_time_to_teleport). ssm False
        strips the SSM conflict device from this run's route file (training episodes pass
        cfg.train_ssm); the conflict counts are then nan."""
        cfg = self.cfg
        self.ssm = ssm
        self.rt_conflicts_moving = set()      # (car, pedestrian) pairs, count_moving_conflicts
        if not ssm:
            with open(self.route_file) as f:
                routes = f.read()
            with open(self.route_file, "w") as f:
                f.write(strip_ssm(routes))
        if 0 < cfg.ped_demand_end < self.paras["simulation_duration"]:     # README Departures 16
            with open(self.route_file) as f:
                routes = f.read()
            with open(self.route_file, "w") as f:
                f.write(cut_ped_demand(routes, cfg.ped_demand_end))
        if 0 < cfg.bike_demand_end < self.paras["simulation_duration"]:    # README Departures 23
            with open(self.route_file) as f:
                routes = f.read()
            with open(self.route_file, "w") as f:
                f.write(cut_bike_demand(routes, cfg.bike_demand_end))
        if time_to_teleport is None:
            time_to_teleport = cfg.time_to_teleport
        if cfg.sumo_gui and traci.isLibsumo():
            raise SystemExit("sumo_gui needs the TraCI backend: rerun with HAC_SUMO_BACKEND=traci")
        if not self.scenario.has_program(program):
            raise SystemExit(f"{self.scenario.name} has no {program} program ({self.scenario.sumocfg(program)})")
        cmd = [checkBinary("sumo-gui" if cfg.sumo_gui else "sumo"),
               "-c", self.scenario.sumocfg(program),
               "--seed", str(self.paras["sumo_seed"]),
               "--route-files", self.route_file,    # replaces the .sumocfg's shared route file
               "--queue-output", self.queue_file, "--tripinfo-output", self.trip_file,
               "--step-length", str(cfg.dt), "--no-step-log", "true", "--verbose", "false",
               "--no-warnings", "true", "--start"]
        if ssm:
            cmd += ["--device.ssm.file", self.ssm_file]   # cyclist / vehicle conflicts (the vTypes carry SSM devices)
        if cfg.ballistic:
            cmd += ["--step-method.ballistic", "true"]
        cmd += ["--time-to-teleport", str(time_to_teleport)]
        self.push_button = None
        if program in ("actuated", "actuated_pb"):
            # The actuated tlLogic writes detector output to a file named "NULL" next to the
            # config (a tracked repo file); point it into this run's folder instead.
            with open(self.scenario.config_file("actuated", "additional-files")) as f:
                add = f.read().replace('value="NULL"', f'value="{os.path.join(self.sim_dir, "detectors.xml")}"')
            if program == "actuated_pb":     # README Departures 32: the program with a pedestrian push button
                from .baseline import push_button_program
                add, self.push_button = push_button_program(add, self.plan)
            add_path = os.path.join(self.sim_dir, "actuated.add.xml")
            with open(add_path, "w") as f:
                f.write(add)
            cmd += ["--additional-files", add_path]
        if cfg.sumo_gui:
            cmd += ["--quit-on-end"]
        traci.start(cmd)
        if not HRLIntersection._version_reported:
            HRLIntersection._version_reported = True
            version = traci.getVersion()[1]
            print(f"{version} via {'libsumo' if traci.isLibsumo() else 'TraCI'}")
            if cfg.sumo_version and cfg.sumo_version not in version:
                print(f"WARNING: running {version}, but sumo_version = {cfg.sumo_version} "
                      "(the version the MPC/actuated baselines must also use)")
        if program in ("actuated", "actuated_pb"):
            traci.trafficlight.setProgram(self.tls, "actuated_program")
        else:
            self.set_phase(0)
        self._link_routes = self._read_link_routes()

    def _read_link_routes(self):
        """Lanes of each signal link in driving order: approach lane, internal lane(s), exit lane.
        A left turn with a waiting point inside the junction has two internal lanes (e.g. :1_15_0, :1_23_0)."""
        out = {}
        for idx, conns in enumerate(traci.trafficlight.getControlledLinks(self.tls)):
            if not conns:
                continue
            in_lane, out_lane, via = conns[0]
            lanes = [in_lane]
            while via and via not in lanes:
                lanes.append(via)
                via = next((lk[4] for lk in traci.lane.getLinks(via) if lk[4]), "")
            out[idx] = lanes + [out_lane]
        return out

    def close(self):
        traci.close()

    def set_phase(self, sumo_index):
        if sumo_index != self._current_index:
            traci.trafficlight.setPhase(self.tls, sumo_index)
            self._current_index = sumo_index
        # Hold indefinitely; the controller decides every step (the static program would
        # otherwise advance on its own durations).
        traci.trafficlight.setPhaseDuration(self.tls, 1e5)

    def simulation_step(self):
        traci.simulationStep()
        self.sim_step += 1
        self.stats["collisions"] += traci.simulation.getCollidingVehiclesNumber()
        tele = traci.simulation.getStartingTeleportIDList()
        self.stats["teleports"] += len(tele)
        self.teleported.update(tele)

    # ------------------------------------------------------------------ observation
    def observe(self):
        """Kinematics of every tracked road user (all approach lanes + crossed, until L_exit).

        Returns a dict of arrays plus 'ids', 'index', 'exited' (ids that left tracking this
        step) and 'exited_kin' (final odometer/speed of those that passed L_exit).
        """
        state = traci.trafficlight.getRedYellowGreenState(self.tls)
        on_lane = {}
        for j, lane in enumerate(self.plan.road_lane_ids):
            for vid in traci.lane.getLastStepVehicleIDs(lane):
                on_lane[vid] = j
        present = set(traci.vehicle.getIDList())
        t_now = traci.simulation.getTime()
        ids, lane, x, v, acc, length, code, delay, link, odo, bike = [], [], [], [], [], [], [], [], [], [], []
        delay_new, wait = [], []
        exited, exited_kin = [], {}
        for vid in list(self.tracked) + [i for i in on_lane if i not in self.tracked]:
            if vid not in present:
                self.tracked.pop(vid, None)
                self._delay_seen.pop(vid, None)
                exited.append(vid)
                continue
            dist_driven = traci.vehicle.getDistance(vid)
            tr = self.tracked.setdefault(vid, {})
            if "bike" not in tr:
                tr["bike"] = traci.vehicle.getVehicleClass(vid) == "bicycle"
            if vid in on_lane:
                lnk, d_stop = -1, None
                for tls_id, lidx, d, _ in traci.vehicle.getNextTLS(vid):
                    if tls_id == self.tls:
                        lnk, d_stop = lidx, d
                        break
                if d_stop is None:
                    lane_id = self.plan.road_lane_ids[on_lane[vid]]
                    d_stop = self.plan.lane_length[lane_id] - traci.vehicle.getLanePosition(vid)
                tr.update(lane=on_lane[vid], s_stop=dist_driven + d_stop, link=lnk, on_lane=True)
            else:
                tr["on_lane"] = False
            xi = dist_driven - tr["s_stop"]
            if not tr["on_lane"] and xi > self.cfg.L_exit:
                self.tracked.pop(vid)
                self._delay_seen.pop(vid, None)
                exited.append(vid)
                exited_kin[vid] = {"odo": dist_driven, "v": traci.vehicle.getSpeed(vid), "x": xi}
                continue
            ids.append(vid)
            lane.append(tr["lane"])
            x.append(xi)
            v.append(traci.vehicle.getSpeed(vid))
            acc.append(traci.vehicle.getAcceleration(vid))
            length.append(traci.vehicle.getLength(vid))
            d_now = (traci.vehicle.getTimeLoss(vid) if self.cfg.upper_delay == "time_loss"
                     else traci.vehicle.getWaitingTime(vid))
            delay.append(d_now)
            delay_new.append(self._delay_gained(vid, d_now, t_now))
            # seconds stopped without a break (the starvation charge and S_upper's lane waits, README Departures 10)
            wait.append(d_now if self.cfg.upper_delay != "time_loss" else traci.vehicle.getWaitingTime(vid))
            lk = tr["link"] if tr["on_lane"] else -1
            link.append(lk)
            code.append(char_code(state[lk]) if lk >= 0 else GREEN)
            odo.append(dist_driven)
            bike.append(tr["bike"])
        arr = lambda a, t=float: np.asarray(a, dtype=t)  # noqa: E731
        return {"ids": ids, "index": {vid: i for i, vid in enumerate(ids)}, "exited": exited,
                "exited_kin": exited_kin,
                "lane": arr(lane, np.int64), "x": arr(x), "v": arr(v), "a": arr(acc), "L": arr(length),
                "delay": arr(delay), "delay_new": arr(delay_new), "wait": arr(wait), "link": arr(link, np.int64), "code": arr(code, np.int64), "odo": arr(odo),
                "is_cav": np.array([vid in self.cav_ids for vid in ids], dtype=bool),
                "is_ev": np.array([vid in self.ev_ids for vid in ids], dtype=bool),
                "is_bike": np.array(bike, dtype=bool),
                "state_string": state}

    def _delay_gained(self, vid, d_now, t_now):
        """Delay vid gained in the last simulation step. SUMO's time loss never falls and its
        waiting time falls only by resetting to 0, so the gain is d_now - d_prev, or d_now after
        a reset. A road user seen for the first time has just entered tracking on its departure
        lane: at most one step's worth. A second call in the same step returns the same gain."""
        seen = self._delay_seen.get(vid)
        if seen is not None and seen[0] == t_now:
            return seen[2]
        if seen is None:
            gained = min(d_now, self.cfg.dt)
        else:
            gained = d_now - seen[1] if d_now >= seen[1] else d_now
        self._delay_seen[vid] = (t_now, d_now, gained)
        return gained

    def leaders(self, obs, vids, lookahead=250.0):
        """Bumper gap, speed and last acceleration of each vehicle's leader: the nearest vehicle
        ahead on its own path (its lane, then the internal and exit lanes of its signal link).

        getLeader can instead return a junction foe: a vehicle inside the intersection whose path
        crosses the ego's, which SUMO's car following treats as a leader so that the ego yields.
        SUMO then stops looking, so a real leader further along the path is not reported, and the
        foe's gap is not a distance along the ego's lane: TraCI clamps it to 0, except that a foe
        whose back is still on the first internal lane of a two-part left turn while its front is
        on the exit edge leaks SUMO's "stop at the crossing point" code -DBL_MAX (MSLink and TraCI
        Vehicle::getLeader, the same in SUMO 1.16 and 1.26). For a foe (counted in
        leader_junction_foes), or a leader whose gap is not a distance (leader_bad_gaps), the
        nearest vehicle ahead on the ego's path is used instead. Yielding to crossing traffic is
        left to SUMO's right-of-way check, which cav_speed_mode = 31 keeps.
        """
        n = len(vids)
        has, gap, vl, al = np.zeros(n, bool), np.full(n, np.inf), np.zeros(n), np.zeros(n)
        self.last_leader_ids = [None] * n
        for i, vid in enumerate(vids):
            res = traci.vehicle.getLeader(vid, lookahead)
            if not res or res[0] == "":
                continue
            lid, g = res
            bumper = g + traci.vehicle.getMinGap(vid)   # SUMO's gap excludes the ego minGap
            route = self._route_ahead(vid)
            foe = traci.vehicle.getLaneID(lid) not in route
            if foe or not np.isfinite(g) or g < -1e3:
                self.stats["leader_junction_foes" if foe else "leader_bad_gaps"] += 1
                found = self._first_on_route(vid, route, lookahead)
                if found is None:
                    continue
                lid, bumper = found
            self.last_leader_ids[i] = lid
            has[i] = True
            gap[i] = bumper
            if lid in obs["index"]:
                j = obs["index"][lid]
                vl[i], al[i] = obs["v"][j], obs["a"][j]
            else:
                vl[i], al[i] = traci.vehicle.getSpeed(lid), traci.vehicle.getAcceleration(lid)
        return has, gap, vl, al

    def _route_ahead(self, vid):
        """The vehicle's lane followed by the lanes after it on its signal link's path."""
        lane = traci.vehicle.getLaneID(vid)
        route = self._link_routes.get(self.tracked.get(vid, {}).get("link", -1), ())
        return route[route.index(lane):] if lane in route else [lane]

    def _first_on_route(self, vid, route, lookahead):
        """(id, bumper gap) of the nearest vehicle ahead of vid along route (route[0] = vid's lane)."""
        s_ego = traci.vehicle.getLanePosition(vid)
        offset = 0.0
        for lane in route:
            best = None
            for oid in traci.lane.getLastStepVehicleIDs(lane):
                front = offset + traci.vehicle.getLanePosition(oid)
                if oid != vid and front > s_ego and (best is None or front < best[1]):
                    best = (oid, front)
            if best is not None:
                g = best[1] - traci.vehicle.getLength(best[0]) - s_ego
                return (best[0], g) if g <= lookahead else None
            offset += traci.lane.getLength(lane)
            if offset - s_ego > lookahead:
                break
        return None

    @staticmethod
    def _road_lane_stats(obs, j):
        """Road lane j: halting road users before the line, all road users before the line, and
        their mean delay (obs["delay"]). n * d is their total delay."""
        sel = (obs["lane"] == j) & (obs["x"] < 0) if len(obs["ids"]) else np.zeros(0, bool)
        if not sel.any():
            return 0.0, 0.0, 0.0
        return float((obs["v"][sel] < 0.1).sum()), float(sel.sum()), float(obs["delay"][sel].mean())

    def lane_stats(self, obs):
        """Per car lane: q_j halting road users, n_j road users before the line, d_j their mean
        delay, v_j mean speed. Cyclists riding in a car lane count in it, as SUMO reports them."""
        J = len(self.plan.lane_ids)
        q, n, d, v = np.zeros(J), np.zeros(J), np.zeros(J), np.full(J, self.cfg.v_max)
        for j, lane in enumerate(self.plan.lane_ids):
            q[j], n[j], d[j] = self._road_lane_stats(obs, j)
            v[j] = min(traci.lane.getLastStepMeanSpeed(lane), self.cfg.v_max)
        return q, n, d, v

    def _junction_cyclist_rows(self):
        """Cyclists on the first part of a two-stage left turn: on its via lane inside the junction,
        before the waiting point (README Departures 23). Rows (via lane, speed, delay, delay gained
        in the last step); none without cfg.count_junction_cyclists."""
        rows = []
        if not self.cfg.count_junction_cyclists:
            return rows
        t_now = traci.simulation.getTime()
        for via, (cont_pos, _) in self.plan.second_stage.items():
            for vid in traci.lane.getLastStepVehicleIDs(via):
                if traci.vehicle.getLanePosition(vid) > cont_pos + 0.1:
                    continue                 # past the waiting point: riding its second stage
                d_now = (traci.vehicle.getTimeLoss(vid) if self.cfg.upper_delay == "time_loss"
                         else traci.vehicle.getWaitingTime(vid))
                rows.append((via, traci.vehicle.getSpeed(vid), d_now, self._delay_gained(vid, d_now, t_now)))
        return rows

    def junction_cyclists(self):
        """Per bike lane b, (speed, delay, delay gained in the last step) of the junction cyclists
        (_junction_cyclist_rows) whose second stage lane b's green releases (plan.second_stage)."""
        out = [[] for _ in self.plan.bike_lane_ids]
        b_of = {lane: b for b, lane in enumerate(self.plan.bike_lane_ids)}
        for via, v, d_now, gained in self._junction_cyclist_rows():
            b = b_of.get(self.plan.second_stage[via][1])
            if b is not None:
                out[b].append((v, d_now, gained))
        return out

    def junction_cyclist_links(self):
        """(second-stage link, speed) of each junction cyclist (README Departures 23-24)."""
        return [(self.plan.second_stage_link[via], v) for via, v, _, _ in self._junction_cyclist_rows()
                if via in self.plan.second_stage_link]

    def bike_stats(self, obs):
        """Per bike lane: q_n halting cyclists, n_n cyclists before the line, d_n their mean delay.
        With cfg.count_junction_cyclists, a lane also counts the cyclists waiting inside the junction
        for the second stage of a left turn that its green releases (junction_cyclists)."""
        J, nb = len(self.plan.lane_ids), len(self.plan.bike_lane_ids)
        q, n, d = np.zeros(nb), np.zeros(nb), np.zeros(nb)
        for b, extra in enumerate(self.junction_cyclists()):
            q[b], n[b], d[b] = self._road_lane_stats(obs, J + b)
            if extra:
                total = n[b] * d[b] + sum(e[1] for e in extra)
                q[b] += sum(e[0] < 0.1 for e in extra)
                n[b] += len(extra)
                d[b] = total / n[b]
        return q, n, d

    def new_delay_rates(self, obs):
        """Per car lane and per bike lane: the delay its road users before the line gained in the
        last step, per second (sum of obs["delay_new"] / dt). With time loss a stopped road user
        adds 1 and one at half its ideal speed 0.5; with waiting time, the halting count. With
        cfg.count_junction_cyclists a bike lane also gains the delay of the cyclists waiting inside
        the junction for the second stage its green releases (junction_cyclists)."""
        J = len(self.plan.lane_ids)
        r = np.zeros(len(self.plan.road_lane_ids))
        if len(obs["ids"]):
            before = obs["x"] < 0
            np.add.at(r, obs["lane"][before], obs["delay_new"][before] / self.cfg.dt)
        for b, extra in enumerate(self.junction_cyclists()):      # cfg.count_junction_cyclists
            r[J + b] += sum(e[2] for e in extra) / self.cfg.dt
        return r[:J], r[J:]

    def pedestrian_forecast(self, network_state):
        """The repo's constant-speed pedestrian forecast (network_state "pedestrian_demand", made for
        the MPC; README Departures 19): per crossing, how many pedestrians still walking on the
        sidewalk reach it in each coming delta_T step (the table's steps 2..num_predict_steps+1; its
        step 1, those already at the corner, are pedestrian_stats' counts). The table numbers the
        crossings 1.. in network_graph order. None if the environment made no table."""
        table = network_state[self.tls].get("pedestrian_demand")
        if not table:
            return None
        n = int(self.paras["num_predict_steps"])
        arrivals = {c: np.array([len(table.get(i + 1, {}).get(s, ())) for s in range(2, n + 2)], float)
                    for i, c in enumerate(self.network_graph[self.tls]["crossing"])}
        return {"slot": float(self.paras["delta_T"]), "arrivals": arrivals}

    def pedestrian_stats(self, network_state):
        """Per crossing: N_m pedestrians waiting for it, D_m their mean waiting time, the waiting
        they gained in the last step, per second (each standing pedestrian adds 1), and W_m the
        longest of their waits (the pedestrian starvation charge and S_upper; 0 if nobody waits)."""
        demand = network_state[self.tls]["pedestrian_demand_current"]
        dt = self.cfg.dt
        counts, delays, gained, longest = {}, {}, {}, {}
        for c in self.plan.crossing_ids:
            peds = list(demand.get(c, ()))
            waits = [traci.person.getWaitingTime(p) for p in peds]
            counts[c] = len(peds)
            delays[c] = float(np.mean(waits)) if peds else 0.0
            gained[c] = float(sum(min(w, dt) for w in waits)) / dt
            longest[c] = float(max(waits)) if peds else 0.0
        return counts, delays, gained, longest

    # ------------------------------------------------------------------ control
    def command_accelerations(self, vids, a_star, v_now):
        for vid, a, v in zip(vids, a_star, v_now):
            if vid not in self.controlled:
                traci.vehicle.setSpeedMode(vid, self.cfg.cav_speed_mode)
                self.controlled.add(vid)
            traci.vehicle.setSpeed(vid, max(0.0, float(v + a * self.cfg.dt)))

    def release(self, vid):
        if vid in self.controlled:
            self.controlled.discard(vid)
            if vid in traci.vehicle.getIDList():
                traci.vehicle.setSpeed(vid, -1)
                traci.vehicle.setSpeedMode(vid, 31)

    def frame_types(self, obs):
        return np.array([TYPE_CAV if vid in self.controlled else (TYPE_BIKE if b else TYPE_HDV)
                         for vid, b in zip(obs["ids"], obs["is_bike"])], dtype=np.int64)

    def bike_lane_change_control(self, sumo_index):
        """The cyclist lane-change rule of the repo's apply_control_commands (Exclusive only):
        no lane changes on the approach, and inside the junction only during the all-walk phase."""
        if self.scenario.phasing != "Exclusive":
            return
        present = set(traci.vehicle.getIDList())
        for bike_id in self.paras["bike_ids"]:
            if bike_id not in present:
                continue
            inside = traci.vehicle.getLaneID(bike_id).startswith(":")
            mode = 0b011001000000 if inside and sumo_index == self.scenario.exclusive_phase else 0
            traci.vehicle.setLaneChangeMode(bike_id, mode)

    # ------------------------------------------------------------------ results
    def get_average_delay_endtime(self, file):
        """SingleIntersection's trip averages, but an average over no finished trips is nan instead
        of a ZeroDivisionError: an early training episode can stall all traffic until run_episode's
        time cap. trips_completed is the number of vehicles that finished (tripinfo entries)."""
        trips = [e.get("id") for e in ET.parse(file).getroot() if e.tag == "tripinfo"]
        # The repo tells cyclists by "bike" in their id (flows "WE-bike" etc.).
        self.trips_completed = sum(1 for i in trips if "bike" not in i)
        self.bike_trips_completed = len(trips) - self.trips_completed
        self.waiting_time_avg = self.lost_time_avg = self.lost_time_avg_ped = float("nan")
        self.lost_time_avg_bike = self.waiting_time_avg_bike = float("nan")
        try:
            super().get_average_delay_endtime(file)
        except ZeroDivisionError:
            pass   # averages assigned before the division by zero are kept, the rest stay nan
        if self.trips_completed == 0:
            print(f"WARNING: no vehicle finished its trip by t = {self.sim_step * self.cfg.dt:.0f} s; "
                  "vehicle waiting time and time loss are nan")

    def get_average_queue_length_endtime(self, file):
        self.queue_avg = self.queue_avg_bike = float("nan")
        try:
            super().get_average_queue_length_endtime(file)
        except ZeroDivisionError:   # no queue intervals were written
            pass

    def count_moving_conflicts(self):
        """Every step, after the repo's get_state_cur_intersection: the same car and pedestrian selection as the
        repo's right-turn conflict count (right-turning car inside the junction, pedestrian on a crossing), each
        (car, pedestrian) pair counted once, but only while the car moves at >= cfg.conflict_min_car_speed
        (moving_conflict). The repo's own count (rt_conflicts) is unchanged."""
        crossings = set().union(*[g["crossing"] for g in self.paras["network_graph"].values()])
        peds = None
        for car in traci.vehicle.getIDList():
            if "bike" in car or not any(d in car for d in RIGHT_TURNS):
                continue
            if not traci.vehicle.getLaneID(car).startswith(":"):
                continue
            if peds is None:
                peds = [p for p in traci.person.getIDList()
                        if traci.lane.getEdgeID(traci.person.getLaneID(p)) in crossings]
            if not peds:
                return
            pc, vc = traci.vehicle.getPosition(car), traci.vehicle.getSpeed(car)
            if vc < self.cfg.conflict_min_car_speed:
                continue
            for p in peds:
                if (car, p) in self.rt_conflicts_moving:
                    continue
                pp = traci.person.getPosition(p)
                if moving_conflict(float(np.hypot(pc[0] - pp[0], pc[1] - pp[1])), vc, traci.person.getSpeed(p),
                                   self.cfg.conflict_min_car_speed):
                    self.rt_conflicts_moving.add((car, p))

    def conflicts(self):
        """(bike-bike, bike-vehicle, vehicle-vehicle) conflicts from this run's SSM output, counted
        as in the repo's get_number_of_conflicts; nan when the run had no SSM device (start(ssm=False))."""
        if not self.ssm:
            return float("nan"), float("nan"), float("nan")
        try:
            return self.get_number_of_conflicts(self.ssm_file, self.tls)
        except (OSError, ET.ParseError):
            return float("nan"), float("nan"), float("nan")

    def write_results(self, path, extra=None):
        """Same lines as the repo's performance_results (so the figure scripts can parse them)."""
        import matplotlib.pyplot as plt
        self.get_average_delay_endtime(self.trip_file)
        self.get_average_queue_length_endtime(self.queue_file)
        self.get_average_phase_duration([], [], "hrl")
        plt.close("all")
        _, self.bike_veh_conflicts, self.veh_veh_conflicts = self.conflicts()
        ct = "hrl"
        p = self.paras
        n_ice_cav = max(len(p["veh_id_with_ev"]["cav_ice"]), 1)
        n_ice_hdv = max(len(p["veh_id_with_ev"]["hdv_ice"]), 1)
        n_ev_cav = max(len(p["veh_id_with_ev"]["cav_ev"]), 1)
        n_ev_hdv = max(len(p["veh_id_with_ev"]["hdv_ev"]), 1)
        lines = [
            f"average fuel consumption (external model) for CAVs {ct} (in mg): {self.fuel_total_cav_external_model / n_ice_cav}",
            f"average fuel consumption (external model) for HDVs {ct} (in mg): {self.fuel_total_hdv_external_model / n_ice_hdv}",
            f"average power consumption (external model) for CAVs {ct} (in Kw.s): {self.power_total_cav_external_model / n_ev_cav}",
            f"average power consumption (external model) for HDVs {ct} (in Kw.s): {self.power_total_hdv_external_model / n_ev_hdv}",
            f"average waiting time for {ct} scenario (in s): {self.waiting_time_avg}",
            f"average time loss for {ct} scenario (in s): {self.lost_time_avg}",
            f"average queue length for {ct} scenario (in m): {self.queue_avg}",
            f"average bike (sep+int) waiting time for {ct} scenario (in s): {self.waiting_time_avg_bike}",
            f"average bike (sep+int) time loss for {ct} scenario (in s): {self.lost_time_avg_bike}",
            f"average bike (sep) queue length for {ct} scenario (in m): {self.queue_avg_bike}",
            f"average pedestrian time loss for {ct} scenario (in s): {self.lost_time_avg_ped}",
            f"number of right-turn conflicts between vehicles and pedestrians: {self.right_turn_conflicts_measure()}",
            f"number of conflicts between vehicles and cyclists: {self.bike_veh_conflicts}",
            f"number of conflicts between vehicles and vehicles: {self.veh_veh_conflicts}",
            f"number of CAVs passing through the specific intersection in {ct} scenario: {len(p['cav_ids'])}",
            f"number of pedestrians passing through the specific intersection in {ct} scenario: {len(p['ped_ids'])}",
            f"number of Bikes passing through the specific intersection (sep) in {ct} scenario: {len(p['bike_ids'])}",
            f"The time of simulation termination in {ct} scenario: {self.sim_step * self.cfg.dt}",
            f"average phase lengths:  {self.phase_avg}",
            f"number of times each phase happened: {self.phase_ntimes}",
        ]
        for k, val in (extra or {}).items():
            lines.append(f"{k}: {val}")
        with open(path, "w") as f:
            f.write("\n".join(lines) + "\n")

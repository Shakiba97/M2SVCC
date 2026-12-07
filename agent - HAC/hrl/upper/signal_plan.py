"""Signal-plan lookups for the scenario in configs/set_parameters.py (hrl/common/scenario.py).

This file is the HAC's reference card for the traffic light. It answers four kinds of question:

- which car lanes, bike lanes and crossings each green phase serves;
- where each phase's clearance states sit in SUMO's list of signal states;
- which signal state SUMO shows at each 0.5 s step of an option;
- how long pedestrians need (G_p), and how much of it the hold must cover.

Everything is read from the files SUMO loads for the scenario, so the phase -> lane (A),
phase -> crossing (B) and phase -> bike lane (C) lookups cannot drift from the network.
The state indices follow the repo's convention (apply_control_commands), with
G = 9 states that contain a "G" (the 8 vehicle phases and the all-walk phase 8):

    0..7          vehicle phases                     8       all-walk phase (crossings and bike lanes)
    9..16         yellow of phase k at k + G         17      all-red (also "yellow" of phase 8)
    18..25        Concurrent: flashing don't-walk of phase k at k + 2G
    27..34        LPI, delayed_turn: head start of phase k at k + 3G

Every index is checked against the state strings, not assumed.
"""
import xml.etree.ElementTree as ET

import numpy as np

GREEN, YELLOW, RED = 0, 1, 2


def char_code(c):
    if c in "Gg":
        return GREEN
    if c in "yY":
        return YELLOW
    return RED


class SignalPlan:
    def __init__(self, network_graph, scenario, tls_id="1", dt=0.5):
        self.scenario = scenario
        self.n_phases = scenario.n_phases
        self.dt = dt
        self.tls_id = tls_id
        graph = network_graph[tls_id]
        bikes = graph.get("incoming_bike", {})
        # Car lanes j = 1..J in the repo's (and the GAMS model's) order, then the bike lanes.
        # road_lane_ids indexes obs["lane"] and the world model's rows.
        self.lane_ids = list(graph["incoming_veh"].keys())
        self.bike_lane_ids = list(bikes.keys())
        self.road_lane_ids = self.lane_ids + self.bike_lane_ids
        self.lane_index = {lane: j for j, lane in enumerate(self.road_lane_ids)}
        self.lane_length = {lane: (graph["incoming_veh"].get(lane) or bikes[lane])["length"]
                            for lane in self.road_lane_ids}
        self.crossing_ids = list(graph["crossing"].keys())
        self.crossing_geom = {c: (graph["crossing"][c]["length"], graph["crossing"][c]["width"])
                              for c in self.crossing_ids}
        self._read_net(scenario.net_file)
        self._read_program(scenario.add_file)

    # ------------------------------------------------------------------ parsing
    def _read_net(self, net_file):
        root = ET.parse(net_file).getroot()
        internal_len = {}
        crossing_edges = {}
        for edge in root.findall("edge"):
            if edge.get("function") == "crossing":
                crossing_edges[edge.get("id")] = edge.get("crossingEdges", "").split()
            for lane in edge.findall("lane"):
                internal_len[lane.get("id")] = float(lane.get("length"))
        self.lane_links = {lane: [] for lane in self.road_lane_ids}
        self.link_lane, self.link_to_edge, self.link_via_length = {}, {}, {}
        self.crossing_link = {}
        two_stage = []
        for con in root.findall("connection"):
            if con.get("tl") != self.tls_id:
                continue
            link = int(con.get("linkIndex"))
            frm, to = con.get("from"), con.get("to")
            if to in crossing_edges:            # walking area -> crossing
                self.crossing_link[to] = link
                continue
            lane = f"{frm}_{con.get('fromLane')}"
            if lane in self.lane_links:
                self.lane_links[lane].append(link)
                self.link_lane[link] = lane
                self.link_to_edge[link] = to
                self.link_via_length[link] = internal_len.get(con.get("via"), 0.0)
                if con.get("linkIndex2") is not None and con.get("contPos") is not None and con.get("via"):
                    two_stage.append((con.get("via"), float(con.get("contPos")), int(con.get("linkIndex2"))))
        # Two-stage (indirect) left turns of cyclists: the first link takes them to a waiting point
        # inside the junction (contPos on the via lane), linkIndex2 releases them from there.
        # second_stage[via lane] = (contPos, road lane owning linkIndex2): the lane whose green
        # serves their second stage (README Departures 23, cfg.count_junction_cyclists).
        self.second_stage = {via: (cont, self.link_lane[l2]) for via, cont, l2 in two_stage if l2 in self.link_lane}
        self.second_stage_link = {via: l2 for via, cont, l2 in two_stage if l2 in self.link_lane}
        # Crossing a turning road user meets on its exit leg (for the rollout's virtual stop).
        self.link_conflict_crossing = {}
        for link, to_edge in self.link_to_edge.items():
            for c, edges in crossing_edges.items():
                if to_edge in edges and c in self.crossing_link and len(edges) == 2:
                    self.link_conflict_crossing[link] = c
        self.n_links = 1 + max(list(self.link_lane) + list(self.crossing_link.values()))

    def _read_program(self, add_file):
        sc, P = self.scenario, self.n_phases
        root = ET.parse(add_file).getroot()
        logic = next(t for t in root.findall("tlLogic") if t.get("id") == self.tls_id)
        phases = logic.findall("phase")
        states = [p.get("state") for p in phases]
        self.all_states = states
        self.green_states = states[:P]
        # Green durations of the static program (used only by the fixed-time Stage 0 baseline).
        self.program_green_seconds = [float(p.get("duration")) for p in phases[:P]]
        self.all_red_index = next(i for i, s in enumerate(states) if set(s) == {"r"})
        # G: the leading states with a "G", counted as the repo's SumoNetworkReader does.
        G = next(i for i, s in enumerate(states) if "G" not in s)
        crossing_links = set(self.crossing_link.values())

        # Yellow of phase k at k + G (for the exclusive phase this is the all-red state 17).
        self.yellow_index = {k: k + G for k in range(P)}
        vehicle_links = set(self.link_lane)
        self.links_without_yellow = {}     # green in phase k, straight to red (a property of the add.xml)
        self.yellow_after_red = {}         # yellow in phase k's yellow state but red in phase k
        for k, g in enumerate(self.green_states):
            y = states[self.yellow_index[k]]
            greens = {i for i, c in enumerate(g) if c in "Gg" and i in vehicle_links}
            yellows = {i for i, c in enumerate(y) if c in "yY"}
            if yellows - greens:
                self.yellow_after_red[k] = sorted(yellows - greens)
            if greens - yellows:
                self.links_without_yellow[k] = sorted(greens - yellows)
        if self.yellow_after_red:
            print(f"WARNING {sc.name}: in {add_file}, these links show yellow after a phase in which they are "
                  f"red (phase: links) {self.yellow_after_red}; the HAC plays the states as given, like the MPC")
        # Flashing don't-walk of phase k at k + 2G: phase k with its crossings red.
        self.fdw_index = {}
        if sc.phasing == "Concurrent" and sc.fdw_time > 0:
            for k in range(P):
                i = k + 2 * G
                want = "".join("r" if n in crossing_links else c for n, c in enumerate(states[k]))
                if i >= len(states) or states[i] != want:
                    raise ValueError(f"{sc.name}: state {i} is not the flashing don't-walk of phase {k} ({add_file})")
                self.fdw_index[k] = i
        # Head start of phase k at k + 3G: phase k's crossings already green.
        self.lpi_index = {}
        if sc.lpi_time > 0:
            for k in range(P):
                i = k + 3 * G
                if i >= len(states) or any(states[i][n] != states[k][n] for n in crossing_links):
                    raise ValueError(f"{sc.name}: state {i} is not the pedestrian head start of phase {k} ({add_file})")
                self.lpi_index[k] = i
        self.n_links = max(self.n_links, len(self.green_states[0]))
        # Code arrays (n_links,) for every state string used by the controller.
        self.state_codes = {s: np.array([char_code(c) for c in s.ljust(self.n_links, "r")], dtype=np.int64)
                            for s in states}

        def served(k, lane):
            return int(any(self.green_states[k][l] in "Gg" for l in self.lane_links[lane]))

        # A (phase x car lane), B (phase x crossing), C (phase x bike lane).
        self.A = np.array([[served(k, lane) for lane in self.lane_ids] for k in range(P)])
        self.B = np.array([[int(self.green_states[k][self.crossing_link[c]] in "Gg") if c in self.crossing_link else 0
                            for c in self.crossing_ids] for k in range(P)])
        self.C = np.array([[served(k, lane) for lane in self.bike_lane_ids] for k in range(P)]).reshape(P, -1)
        # Crossings served by at least one phase (Concurrent: not the diagonals).
        self.served_crossings = [c for i, c in enumerate(self.crossing_ids) if self.B[:, i].any()]

    # ------------------------------------------------------------------ lookups
    def _n(self, seconds):
        return int(round(seconds / self.dt))

    def link_code(self, sumo_state_index, link):
        if link is None or link < 0:
            return GREEN
        return int(self.state_codes[self.all_states[sumo_state_index]][link])

    def link_green_in_phase(self, k, link):
        if link is None or link < 0:
            return True
        return self.green_states[k][link] in "Gg"

    def crossing_green(self, k, crossing):
        return crossing in self.crossing_link and self.green_states[k][self.crossing_link[crossing]] in "Gg"

    def serves_crossing(self, k):
        return bool(self.B[k].any())

    def clearance_steps(self, k):
        """SUMO state indices from leaving phase k until the next phase may start."""
        sc = self.scenario
        if k == sc.exclusive_phase:
            return [self.all_red_index] * self._n(sc.exclusive_clearance)
        steps = []
        if k in self.fdw_index and self.serves_crossing(k):
            steps += [self.fdw_index[k]] * self._n(sc.fdw_time)
        steps += [self.yellow_index[k]] * self._n(sc.yellow_time)
        steps += [self.all_red_index] * self._n(sc.all_red_time)
        return steps

    def start_steps(self, k):
        """Head start that opens a newly started phase k (LPI, delayed_turn)."""
        if k in self.lpi_index and self.serves_crossing(k):
            return [self.lpi_index[k]] * self._n(self.scenario.lpi_time)
        return []

    def clearance_seconds(self, k):
        return len(self.clearance_steps(k)) * self.dt

    @property
    def max_transition_seconds(self):
        """Longest clearance plus head start of any phase change."""
        P = range(self.n_phases)
        return (max(len(self.clearance_steps(k)) for k in P) + max(len(self.start_steps(k)) for k in P)) * self.dt

    def option_schedule(self, current_phase, new_phase, n_window):
        """SUMO state indices for each 0.5 s step of one upper option, and the number of
        clearance steps. A change runs the clearance of the current phase, then the head start
        of the new one (if any), then the n_window steps of the new phase; a hold is the window."""
        if new_phase == current_phase:
            return [new_phase] * n_window, 0
        clear = self.clearance_steps(current_phase)
        return clear + self.start_steps(new_phase) + [new_phase] * n_window, len(clear)

    def min_ped_green(self, k, ped_counts, ped_speed):
        """G_p = 3.2 + L/S_p + 2.7 N_p / W for the crossings served by phase k (Eq. 6).

        Width in feet as in the repo's MPC agent. Returns 0 when no served crossing
        has waiting pedestrians.
        """
        gp = 0.0
        for c in self.crossing_ids:
            if self.crossing_green(k, c) and ped_counts.get(c, 0) > 0:
                length, width = self.crossing_geom[c]
                gp = max(gp, 3.2 + length / ped_speed + 2.7 * ped_counts[c] / (width * 3.28))
        return gp

    def ped_hold_seconds(self, k, gp):
        """How long phase k must stay on, from the start of its walk, for G_p: the clearance
        that follows the phase (flashing don't-walk, yellow and all-red, or the 20 s all-red
        after the all-walk phase) counts towards G_p, as in the repo's MPC agent."""
        return max(0.0, gp - self.clearance_seconds(k)) if gp > 0 else 0.0

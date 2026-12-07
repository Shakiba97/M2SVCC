"""B_model: logged SUMO trajectories of every road user (Sec. 4.6), and batches of
K-step windows built from them for residual training and validation, with the pedestrian
yield points the planner would apply (yields.py)."""
import numpy as np
import torch

from ..upper.signal_plan import GREEN
from .rollout import BIG, TYPE_BIKE, TYPE_HDV, LaneState
from .yields import yield_points


class ModelBuffer:
    """B_model: logged SUMO trajectories of every road user with its signal state (Sec. 4.6).

    One frame per 0.5 s step: arrays over the road users present, each tagged with the
    approach lane it came from (kept after it crosses the stop line). With plan (the
    SignalPlan), training windows get the planner's pedestrian yield points.
    """

    def __init__(self, max_episodes=20, plan=None):
        self.max_episodes = max_episodes
        self.plan = plan
        self.episodes = []

    def start_episode(self):
        self.episodes.append([])
        if len(self.episodes) > self.max_episodes:
            self.episodes.pop(0)

    def add_frame(self, ids, lane, x, v, length, vtype, code, delay, link=None, state=None, peds=None):
        """link: each road user's signal link (obs["link"]); state: the SUMO state string in force
        during the coming step (the one code is read from); peds: {crossing: pedestrians waiting}.
        These three rebuild the yield points; a frame without them (a b_model.pt logged before
        they were added) trains without yield points."""
        frame = {
            "ids": list(ids), "index": {vid: i for i, vid in enumerate(ids)},
            "lane": np.asarray(lane, dtype=np.int64), "x": np.asarray(x, dtype=np.float32),
            "v": np.asarray(v, dtype=np.float32), "L": np.asarray(length, dtype=np.float32),
            "type": np.asarray(vtype, dtype=np.int64), "code": np.asarray(code, dtype=np.int64),
            "delay": np.asarray(delay, dtype=np.float32),
        }
        if link is not None:
            frame.update(link=np.asarray(link, dtype=np.int64), state=state, peds=dict(peds))
        self.episodes[-1].append(frame)

    def n_frames(self):
        return sum(len(e) for e in self.episodes)

    def frames_without_yield_data(self):
        return sum("peds" not in f for e in self.episodes for f in e)

    # ------------------------------------------------------------ windows
    @staticmethod
    def lane_members(frame, lane):
        """Road users of one lane at one frame, front to back (closest crossed leader first)."""
        sel = np.where(frame["lane"] == lane)[0]
        if sel.size == 0:
            return []
        xs = frame["x"][sel]
        before = sel[xs < 0]
        crossed = sel[xs >= 0]
        order = list(before[np.argsort(-frame["x"][before])])
        if crossed.size:
            order = [crossed[np.argmin(frame["x"][crossed])]] + order
        return [frame["ids"][i] for i in order]

    def sample_index(self, K, require_type=(TYPE_HDV, TYPE_BIKE), car_lanes_only=False):
        """(episode, start frame, lane) of every K-step window with an HDV or cyclist before the line,
        over all road lanes (car and bike lanes), or only the car lanes (residual training with
        cfg.wm_bike_residual_shared_only)."""
        idx = []
        car_lanes = getattr(self.plan, "lane_ids", None)
        n_car = len(car_lanes) if (car_lanes_only and car_lanes is not None) else None
        for e, frames in enumerate(self.episodes):
            for t in range(0, len(frames) - K, 2):
                fr = frames[t]
                for lane in np.unique(fr["lane"]):
                    if n_car is not None and lane >= n_car:
                        continue
                    m = (fr["lane"] == lane) & (fr["x"] < 0) & np.isin(fr["type"], require_type)
                    if m.any():
                        idx.append((e, t, int(lane)))
        return idx

    def build_batch(self, items, K):
        rows = []
        for e, t, lane in items:
            frames = self.episodes[e]
            ids = self.lane_members(frames[t], lane)
            rows.append((frames, t, ids))
        N = max(1, max(len(r[2]) for r in rows))
        B = len(rows)
        x0 = np.full((B, N), -BIG, np.float32)
        v0 = np.zeros((B, N), np.float32)
        L = np.zeros((B, N), np.float32)
        vt = np.full((B, N), TYPE_HDV, np.int64)
        valid = np.zeros((B, N), bool)
        delay = np.zeros((B, N), np.float32)
        codes = np.full((K, B, N), GREEN, np.int64)
        tx = np.zeros((K, B, N), np.float32)
        tv = np.zeros((K, B, N), np.float32)
        tm = np.zeros((K, B, N), bool)
        ya = np.zeros((K, B, N), bool)
        yx = np.full((B, N), BIG, np.float32)
        for b, (frames, t, ids) in enumerate(rows):
            f0 = frames[t]
            d0 = f0["delay"] if "delay" in f0 else f0["wait"]     # b_model.pt from before time loss
            for n, vid in enumerate(ids):
                i = f0["index"][vid]
                x0[b, n], v0[b, n], L[b, n] = f0["x"][i], f0["v"][i], f0["L"][i]
                vt[b, n], valid[b, n], delay[b, n] = f0["type"][i], True, d0[i]
                for k in range(K):
                    fk = frames[t + k]          # signal applied during step k
                    fn = frames[t + k + 1]      # resulting state
                    if vid in fk["index"]:
                        codes[k, b, n] = fk["code"][fk["index"][vid]]
                    if vid in fn["index"]:
                        j = fn["index"][vid]
                        tx[k, b, n], tv[k, b, n], tm[k, b, n] = fn["x"][j], fn["v"][j], True
            if self.plan is not None and "peds" in f0:
                # As planner._lane_batch: links of the road users before the line at the start,
                # pedestrians waiting at the start, and the logged signal states of the window.
                links = np.array([f0["link"][f0["index"][vid]] if f0["x"][f0["index"][vid]] < 0 else -1
                                  for vid in ids], np.int64)
                states = [frames[t + k]["state"] for k in range(K)]
                ya[:, b, :len(ids)], yx[b, :len(ids)] = yield_points(self.plan, links, states, f0["peds"])
        tt = torch.from_numpy
        bike_lane = None
        car_lanes = getattr(self.plan, "lane_ids", None)
        if car_lanes is not None:     # rows on bike lanes (lane indexes plan.road_lane_ids: car lanes first)
            bike_lane = tt(np.array([[lane >= len(car_lanes)] for _, _, lane in items]))
        st = LaneState(tt(x0), tt(v0), tt(L), tt(vt), tt(valid), tt(delay), bike_lane=bike_lane)
        return st, tt(codes), tt(tx), tt(tv), tt(tm), tt(ya), tt(yx)

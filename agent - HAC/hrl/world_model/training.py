"""Residual training with the K-step unrolled loss, and validation against SUMO (Sec. 4.4)."""
import random
import sys

import numpy as np
import torch

from ..upper.signal_plan import GREEN, RED
from .data import ModelBuffer
from .rollout import BIG, TYPE_BIKE, TYPE_CAV, TYPE_HDV


def unrolled_loss(model, buffer, items, K, lambda_v):
    """L(eps) = sum_k ||s_k^model - s_k^SUMO||^2 + lambda_v ||v_k^model - v_k^SUMO||^2 (Sec. 4.4).

    CAVs and teacher-forced road users follow their logged trajectory; the loss is taken
    over HDVs and cyclists only. A single HDV residual covers both signal regimes; the
    red_regime flag is one of its inputs. The pedestrian yield points are the planner's
    (yields.py), so the residuals correct the rollout the planner runs, yield stops included.
    """
    st, codes, tx, tv, tm, ya, yx = buffer.build_batch(items, K)
    is_cav = (st.vtype == TYPE_CAV).unsqueeze(0).expand_as(tm)
    forced = (is_cav & tm, tx, tv)
    xs, vs, _ = model.rollout(st, codes, ya, yx, torch.full_like(st.x, BIG), use_glosa=False, forced=forced)
    mask = tm & ~is_cav & st.valid.unsqueeze(0)
    if model.cfg.wm_bike_residual_shared_only and st.bike_lane is not None:
        # README Departures 20: cyclists in bike lanes follow the physics model alone and train nothing
        mask = mask & ~(st.bike_lane & (st.vtype == TYPE_BIKE)).unsqueeze(0)
    if mask.sum() == 0:
        return None
    err = (xs[1:] - tx) ** 2 + lambda_v * (vs[1:] - tv) ** 2
    return (err * mask).sum() / mask.sum()


def train_residuals(model, buffer, cfg, steps, log_every=200, printer=print):
    params = list(model.res_hdv.parameters()) + list(model.res_bike.parameters())
    opt = torch.optim.Adam(params, lr=cfg.wm_lr)
    index = buffer.sample_index(cfg.wm_K, car_lanes_only=cfg.wm_bike_residual_shared_only)
    if not index:
        printer("world model: no HDV/cyclist windows in B_model yet; residuals unchanged")
        return []
    history = []
    skipped = 0
    for it in range(steps):
        # NumPy, not Python's random, which the repo's route generator reseeds with the traffic
        # seed every episode: the minibatches follow agent_seed only.
        pick = np.random.choice(len(index), min(cfg.wm_batch, len(index)), replace=False)
        loss = unrolled_loss(model, buffer, [index[i] for i in pick], cfg.wm_K, cfg.wm_lambda_v)
        if loss is None:
            continue
        opt.zero_grad()
        loss.backward()
        norm = torch.nn.utils.clip_grad_norm_(params, 1.0)
        # One non-finite loss or gradient would write NaN into every residual weight at this
        # step, for good (the 1 Dec full run lost its world model so at episode 21). Skip it.
        if not (torch.isfinite(loss) and torch.isfinite(norm)):
            skipped += 1
            if skipped == 1:     # where it came from: the logged data, or the rollout
                with torch.no_grad():
                    items = [index[i] for i in pick]
                    st, codes, tx, tv, tm, ya, yx = buffer.build_batch(items, cfg.wm_K)
                    data = {n: int((~torch.isfinite(t.float())).sum()) for n, t in
                            (("x", st.x), ("v", st.v), ("delay", st.delay), ("tx", tx), ("tv", tv), ("yx", yx))}
                    is_cav = (st.vtype == TYPE_CAV).unsqueeze(0).expand_as(tm)
                    xs, vs, _ = model.rollout(st, codes, ya, yx, torch.full_like(st.x, BIG), use_glosa=False,
                                              forced=(is_cav & tm, tx, tv))
                print(f"WARNING: world model: non-finite loss {float(loss)} / grad norm {float(norm)}; "
                      f"non-finite entries in the batch {data}, in the rollout x {int((~torch.isfinite(xs)).sum())} "
                      f"v {int((~torch.isfinite(vs)).sum())}", file=sys.stderr)
            continue
        opt.step()
        history.append(loss.item())
        if log_every and (it + 1) % log_every == 0:
            printer(f"  world model step {it + 1}/{steps}: K-step loss {np.mean(history[-log_every:]):.4f}")
    if skipped:
        print(f"WARNING: world model: skipped {skipped} of {steps} residual steps with a non-finite loss or gradient",
              file=sys.stderr)
    return history


@torch.no_grad()
def validate(model, buffer, horizons=(10, 20, 30), n_samples=400, seed=0):
    """Position/speed RMSE of rollouts from logged SUMO states at 5, 10, 15 s (Sec. 4.4)."""
    K = max(horizons)
    index = buffer.sample_index(K)
    if not index:
        return {}
    rng = random.Random(seed)
    items = rng.sample(index, min(n_samples, len(index)))
    report = {}
    # bike_shared / bike_lane: cyclists in car lanes and in bike lanes (README Departures 20)
    groups = {"hdv": TYPE_HDV, "bike": TYPE_BIKE, "bike_shared": TYPE_BIKE, "bike_lane": TYPE_BIKE}
    for use_res in (False, True):
        acc = {g: {h: {"x": [], "v": []} for h in horizons} for g in groups}
        for start in range(0, len(items), 64):
            st, codes, tx, tv, tm, ya, yx = buffer.build_batch(items[start:start + 64], K)
            is_cav = (st.vtype == TYPE_CAV).unsqueeze(0).expand_as(tm)
            xs, vs, _ = model.rollout(st, codes, ya, yx, torch.full_like(st.x, BIG), use_glosa=False,
                                      use_residual=use_res, forced=(is_cav & tm, tx, tv))
            bl = st.bike_lane if st.bike_lane is not None else torch.zeros((st.x.shape[0], 1), dtype=torch.bool)
            where = {"hdv": True, "bike": True, "bike_shared": ~bl, "bike_lane": bl}
            for g, vtype in groups.items():
                for h in horizons:
                    m = tm[h - 1] & (st.vtype == vtype) & st.valid & where[g]
                    acc[g][h]["x"].append(((xs[h] - tx[h - 1]) ** 2)[m])
                    acc[g][h]["v"].append(((vs[h] - tv[h - 1]) ** 2)[m])

        def rmse(parts):
            n = sum(t.numel() for t in parts)
            return float(torch.cat(parts).mean().sqrt()) if n else float("nan")

        key = "backbone+residual" if use_res else "backbone"
        report[key] = {g: {f"{h * model.cfg.dt:g}s": {
            "pos_rmse": rmse(acc[g][h]["x"]), "speed_rmse": rmse(acc[g][h]["v"]),
            "n": int(sum(t.numel() for t in acc[g][h]["x"]))} for h in horizons} for g in groups}
    report["discharge"] = discharge_check(model, buffer)
    return report


@torch.no_grad()
def discharge_check(model, buffer, window_steps=20, min_queue=3):
    """Queue discharge in the first 10 s of green: SUMO vs world model (veh/h per lane).
    Vehicle queues only: a queue headed by a cyclist (a bike lane) is skipped."""
    sumo_rates, model_rates = [], []
    for frames in buffer.episodes:
        for t in range(1, len(frames) - window_steps):
            for lane in np.unique(frames[t]["lane"]):
                ids = [vid for vid in ModelBuffer.lane_members(frames[t], lane)
                       if frames[t]["x"][frames[t]["index"][vid]] < 0]
                if len(ids) < min_queue:
                    continue
                f_prev, f_now = frames[t - 1], frames[t]
                front = ids[0]
                if f_now["type"][f_now["index"][front]] == TYPE_BIKE:
                    continue
                if front not in f_prev["index"]:
                    continue
                if not (f_prev["code"][f_prev["index"][front]] == RED and f_now["code"][f_now["index"][front]] == GREEN):
                    continue
                stopped = [vid for vid in ids if f_now["v"][f_now["index"][vid]] < 0.1]
                if len(stopped) < min_queue:
                    continue
                st, codes, tx, tv, tm, ya, yx = buffer.build_batch([(buffer.episodes.index(frames), t, int(lane))],
                                                                   window_steps)
                is_cav = (st.vtype == TYPE_CAV).unsqueeze(0).expand_as(tm)
                xs, _, _ = model.rollout(st, codes, ya, yx, torch.full_like(st.x, BIG), use_glosa=False,
                                         forced=(is_cav & tm, tx, tv))
                before = st.valid & (st.x < 0)
                n_sumo = int((before & tm[-1] & (tx[-1] >= 0)).sum() + (before & ~tm[-1]).sum())
                n_model = int((before & (xs[-1] >= 0)).sum())
                seconds = window_steps * model.cfg.dt
                sumo_rates.append(n_sumo / seconds * 3600)
                model_rates.append(n_model / seconds * 3600)
    if not sumo_rates:
        return {"events": 0}
    return {"events": len(sumo_rates), "sumo_veh_per_h": float(np.mean(sumo_rates)),
            "model_veh_per_h": float(np.mean(model_rates))}

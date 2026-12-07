"""Joint lane-rollout world model (Sec. 4).

Every approach lane (car lanes, then bike lanes) is one row of a batch; road users in a row
are ordered front (index 0) to back, padded at the end. Positions x are front-bumper
positions relative to the stop line (x < 0 before the line). One call advances all rows
synchronously with the kinematics of Sec. 4.3; the rollout is written in torch so the same
code serves inference (no_grad) and the K-step residual training (Sec. 4.4).

Road-user types: CAVs follow the reference controller (IDM + GLOSA), HDVs IDM plus a learned
residual, cyclists (on bike lanes or in a car lane) the repo's cyclist model (M2SVCC Eq. 1-2,
as in environment/single_intersection.py) plus their own learned residual, with the
cyclists' own acceleration, braking and speed limits.
"""
from dataclasses import dataclass, replace

import torch
import torch.nn as nn

from ..upper.signal_plan import GREEN, YELLOW

TYPE_CAV, TYPE_HDV, TYPE_BIKE = 0, 1, 2
BIG = 1e4
STOP_HOLD = 0.01        # backstop: how far short of the stop line a road user is held on red [m]


@dataclass
class LaneState:
    x: torch.Tensor        # [B, N] position relative to stop line (front bumper)
    v: torch.Tensor        # [B, N]
    length: torch.Tensor   # [B, N]
    vtype: torch.Tensor    # [B, N] long
    valid: torch.Tensor    # [B, N] bool
    delay: torch.Tensor    # [B, N] delay as cfg.upper_delay: SUMO time loss, or waiting time
    # Yellow decision, as safety/cbf.py red_activation keeps it for the CAVs (None: not decided
    # yet, i.e. decided at the next step from the current state):
    held: torch.Tensor = None        # [B, N] bool: in red_regime since its light was last green
    committed: torch.Tensor = None   # [B, N] bool: could not stop at its yellow, let through
    # [B, 1] bool: the row is a bike lane (planner._lane_batch, ModelBuffer.build_batch); None = unknown.
    # With cfg.wm_bike_residual_shared_only its cyclists follow the physics model alone.
    bike_lane: torch.Tensor = None

    def clone(self):
        return LaneState(self.x.clone(), self.v.clone(), self.length, self.vtype, self.valid, self.delay.clone(),
                         self.held, self.committed, self.bike_lane)


def delay_gain(cfg, v_new, bike):
    """Delay a road user gains in one step that ends at speed v_new, as cfg.upper_delay counts
    it: SUMO time loss dt (1 - v / v_ideal), v_ideal = v_max or bike_v_max; or SUMO waiting
    time, dt while below 0.1 m/s."""
    dt = cfg.dt
    if cfg.upper_delay == "time_loss":
        v_ideal = torch.where(bike, torch.full_like(v_new, cfg.bike_v_max), torch.full_like(v_new, cfg.v_max))
        return dt * torch.clamp(1.0 - v_new / v_ideal, min=0.0)
    return torch.where(v_new < 0.1, torch.full_like(v_new, dt), torch.zeros_like(v_new))


class ResidualNet(nn.Module):
    N_FEATURES = 7          # features() without the leader type (cfg.wm_leader_type False)

    def __init__(self, hidden=64, scale=2.0, n_features=N_FEATURES):
        super().__init__()
        self.scale = scale
        self.net = nn.Sequential(nn.Linear(n_features, hidden), nn.Tanh(),
                                 nn.Linear(hidden, hidden), nn.Tanh(), nn.Linear(hidden, 1))
        nn.init.zeros_(self.net[-1].weight)   # start exactly at the physics backbone
        nn.init.zeros_(self.net[-1].bias)

    def forward(self, f):
        return self.scale * torch.tanh(self.net(f)).squeeze(-1)


class LaneWorldModel(nn.Module):
    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        # One HDV residual for both signal regimes; the regime is an input feature (see features()).
        # This replaces the methodology's separate T_red / T_green nets: it shares the
        # car-following correction common to both regimes instead of learning it twice.
        # cfg.wm_leader_type adds the "leader is a cyclist" input (README Departures 18).
        n_f = ResidualNet.N_FEATURES + int(cfg.wm_leader_type)
        self.res_hdv = ResidualNet(cfg.residual_hidden, cfg.residual_scale, n_f)
        self.res_bike = ResidualNet(cfg.residual_hidden, cfg.residual_scale, n_f)

    # ------------------------------------------------------------ components
    def _leaders(self, st, red, yield_active, yield_x):
        x, v, L, valid = st.x, st.v, st.length, st.valid
        B = x.shape[0]
        pad = torch.full((B, 1), BIG, dtype=x.dtype)
        x_lead = torch.cat([pad, x[:, :-1]], 1)
        L_lead = torch.cat([torch.zeros_like(pad), L[:, :-1]], 1)
        v_lead = torch.cat([torch.zeros_like(pad), v[:, :-1]], 1)
        valid_lead = torch.cat([torch.zeros((B, 1), dtype=torch.bool), valid[:, :-1]], 1) & valid
        gap_real = torch.where(valid_lead, x_lead - L_lead - x, torch.full_like(x, BIG))
        gap_stop = torch.where(red, -x, torch.full_like(x, BIG))
        gap_yield = torch.where(yield_active & (x < yield_x), yield_x - x, torch.full_like(x, BIG))
        gap_virtual = torch.minimum(gap_stop, gap_yield)
        gap = torch.minimum(gap_real, gap_virtual)
        virt = gap_virtual < gap_real
        v_l = torch.where(virt, torch.zeros_like(v), v_lead)
        has_l = gap < BIG / 2
        return gap, v_l, has_l, virt

    @staticmethod
    def _lead_type(st, has_l, virt):
        """(L_l, lead_bike): the length of each road user's real leader (the one ahead in its row)
        and whether that leader is a cyclist. With a virtual leader (red stop line, yield point) or
        none, L_l is the road user's own length and lead_bike False."""
        B = st.x.shape[0]
        L_ahead = torch.cat([st.length[:, :1], st.length[:, :-1]], 1)
        t_ahead = torch.cat([torch.full((B, 1), -1, dtype=st.vtype.dtype), st.vtype[:, :-1]], 1)
        real = has_l & ~virt
        return torch.where(real, L_ahead, st.length), real & (t_ahead == TYPE_BIKE)

    def _idm(self, v, gap, v_l, has_l):
        c = self.cfg
        s_star = c.idm_s0 + torch.relu(v * c.idm_T + v * (v - v_l) / (2 * (c.a_max * c.idm_b_comf) ** 0.5))
        inter = torch.where(has_l, (s_star / torch.clamp(gap, min=0.1)) ** 2, torch.zeros_like(v))
        return c.a_max * (1 - (torch.clamp(v, min=0) / c.idm_v0) ** c.idm_delta - inter)

    def _bike_model(self, v, gap, has_l, virt, length, lead_length=None):
        """The repo's cyclist model (M2SVCC Eq. 1-2, environment/single_intersection.py): desired
        speed k (d_c - d_min) from the centre distance d_c to the leader, capped at v_max, relaxed
        over bike_tau, plus the repulsion -A exp(-gap / B) / mass. No leader: accelerate to v_max.

        The repo's model has no signal response (its prediction only caps positions at the stop
        line). Here a red stop line or a pedestrian yield point is a standing leader, and the
        desired speed is also capped at sqrt(2 b_comf (gap - d_s)), the speed from which the
        cyclist can still stop there at bike_b_comf; with the following rule alone it would start
        braking only about 7 m before the line.

        lead_length (cfg.wm_leader_type): the real leader's length (_lead_type), so the centre
        distance is gap + (length + lead_length) / 2; None: gap + length, as if the leader were as
        long as the cyclist (the repo's model, written for cyclists following cyclists)."""
        c = self.cfg
        if lead_length is None:
            d_c = gap + length                               # centre distance for two equal lengths
        else:
            d_c = gap + 0.5 * (length + lead_length)
        v_des = torch.clamp(c.bike_k * (d_c - c.bike_dmin), min=0.0, max=c.bike_v_max)
        v_stop = torch.sqrt(2 * c.bike_b_comf * torch.clamp(gap - c.d_s, min=0.0))
        v_des = torch.where(virt, torch.minimum(v_des, v_stop), v_des)
        v_des = torch.where(has_l, v_des, torch.full_like(v, c.bike_v_max))
        repulse = torch.where(has_l, -c.bike_A * torch.exp(-torch.clamp(gap, min=0.0) / c.bike_B) / c.bike_mass,
                              torch.zeros_like(v))
        return (v_des - v) / c.bike_tau + repulse

    @staticmethod
    def features(st, gap, v_l, has_l, virt, red, v0, lead_bike=None):
        """Residual inputs. `red` (the red_regime flag) is the only signal information: without it
        a road user queued behind a real leader looks the same under red and green. lead_bike
        (cfg.wm_leader_type, _lead_type): the real leader is a cyclist, an eighth input."""
        parts = [
            st.v / v0,
            torch.clamp(gap, 0, 100) / 100,
            (st.v - v_l) / v0 * has_l,
            torch.clamp(st.x, -200, 50) / 100,
            has_l.float(),
            virt.float(),
            red.float(),
        ]
        if lead_bike is not None:
            parts.append(lead_bike.float())
        return torch.stack(parts, dim=-1)

    def regime(self, st, code):
        """(red, held, committed): red_regime this step and the yellow decision after it.

        The activation rule of Sec. 5.2, decided once per yellow, as safety/cbf.py red_activation
        applies it to the CAVs: a road user that cannot stop at a yellow step is committed (let
        through) unless it is already held; one in red_regime is held until it crosses or its
        light is green, even if it later comes too close to stop. red_regime is: before the line,
        not green, not committed. With no decision yet (st.held None) this is: red, or yellow and
        it can still stop.
        """
        crossed = st.x >= 0
        green = code == GREEN
        b = torch.where(st.vtype == TYPE_BIKE, torch.full_like(st.v, self.cfg.bike_b_max),
                        torch.full_like(st.v, self.cfg.b_max))
        can_stop = (-st.x) >= st.v ** 2 / (2 * b) + self.cfg.d_s
        reset = crossed | green
        none = torch.zeros_like(st.valid)
        held = (st.held if st.held is not None else none) & ~reset
        committed = (st.committed if st.committed is not None else none) & ~reset
        committed = committed | (~reset & (code == YELLOW) & ~can_stop & ~held)
        red = ~crossed & ~green & ~committed
        return red, held | red, committed

    def red_regime(self, st, code):
        """Lane red, or yellow it could stop for (Sec. 4.2, 5.2); see regime()."""
        return self.regime(st, code)[0]

    # ------------------------------------------------------------ dynamics
    def step(self, st, code, yield_active, yield_x, green_start, t_now,
             use_glosa=True, use_residual=True, forced=None):
        c = self.cfg
        dt = c.dt
        red, held, committed = self.regime(st, code)
        gap, v_l, has_l, virt = self._leaders(st, red, yield_active, yield_x)
        a_idm = self._idm(st.v, gap, v_l, has_l)

        # CAV reference controller: min(IDM car-following, GLOSA tracking toward the predicted
        # green start). While GLOSA is active it handles the stop line, so the IDM term only
        # follows real leaders and pedestrian yield points; the red hold below stays as a backstop.
        a_cav = a_idm
        if use_glosa:
            t_to_green = green_start - t_now
            need = (st.x < 0) & (t_to_green > 0)
            gap_cf, vl_cf, has_cf, _ = self._leaders(st, torch.zeros_like(red), yield_active, yield_x)
            a_cf = self._idm(st.v, gap_cf, vl_cf, has_cf)
            d = torch.clamp(-st.x - c.idm_s0, min=0)
            v_tgt = torch.clamp(d / torch.clamp(t_to_green, min=dt), max=c.idm_v0)
            a_cav = torch.where(need, torch.minimum(a_cf, (v_tgt - st.v) / c.glosa_tau), a_idm)

        if c.wm_leader_type:          # README Departures 18
            lead_len, lead_bike = self._lead_type(st, has_l, virt)
        else:
            lead_len, lead_bike = None, None
        a_hdv, a_bike = a_idm, self._bike_model(st.v, gap, has_l, virt, st.length, lead_len)
        if use_residual:
            f = self.features(st, gap, v_l, has_l, virt, red, c.idm_v0, lead_bike)
            a_hdv = a_hdv + self.res_hdv(f)
            r_bike = self.res_bike(f)
            if c.wm_bike_residual_shared_only and st.bike_lane is not None:    # README Departures 20
                r_bike = torch.where(st.bike_lane, torch.zeros_like(r_bike), r_bike)
            a_bike = a_bike + r_bike

        bike = st.vtype == TYPE_BIKE
        a = torch.where(st.vtype == TYPE_CAV, a_cav, torch.where(st.vtype == TYPE_HDV, a_hdv, a_bike))
        a = torch.where(bike, torch.clamp(a, -c.bike_b_max, c.bike_a_max), torch.clamp(a, -c.rollout_brake, c.a_max))
        a_eff = torch.maximum(a, -st.v / dt)               # stop inside the step, never reverse
        x_new = st.x + st.v * dt + 0.5 * a_eff * dt * dt
        v_new = torch.relu(st.v + a_eff * dt)
        v_new = torch.where(bike, torch.clamp(v_new, max=c.bike_v_max), v_new)
        # Stop-line backstop: in red_regime a road user never reaches the line. It is held
        # STOP_HOLD short of it (or where it is, if already closer) and stands there; still
        # before the line, it stays in red_regime the next step, so the hold lasts until green.
        # (Holding it on the line at its speed let it count as crossed the next step and drive
        # through on red.)
        hold = torch.maximum(st.x, torch.full_like(st.x, -STOP_HOLD))
        pinned = red & (x_new >= hold)
        x_new = torch.where(pinned, hold, x_new)
        v_new = torch.where(pinned, torch.zeros_like(v_new), v_new)

        if forced is not None:                              # teacher-forced road users (training)
            f_mask, f_x, f_v = forced
            x_new = torch.where(f_mask, f_x, x_new)
            v_new = torch.where(f_mask, f_v, v_new)

        # No overlap with the road user ahead: x_i <= x_{i-1} - L_{i-1}.
        Lv = st.length * st.valid
        cum_l = torch.cumsum(Lv, 1) - Lv
        z = torch.where(st.valid, x_new + cum_l, torch.full_like(x_new, -BIG))
        x_new = torch.where(st.valid, torch.cummin(z, 1).values - cum_l, st.x)
        v_new = torch.where(st.valid, v_new, st.v)
        gain = delay_gain(c, v_new, bike)
        if c.upper_delay == "time_loss":    # SUMO time loss: never reset
            delay = st.delay + gain
        else:                               # SUMO waiting time: reset on moving
            delay = torch.where(v_new < 0.1, st.delay + gain, torch.zeros_like(st.delay))
        return LaneState(x_new, v_new, st.length, st.vtype, st.valid, delay, held, committed, st.bike_lane)

    def red_distance(self, st, xs, vs, codes, T):
        """Meters each road user moves in red_regime over the first T steps of a rollout of st
        (xs, vs from rollout) -> [B, N]. The cap of lower/reward.py red_distance_credit. The
        yellow decision is replayed along the trajectory, as step() made it."""
        held, committed, red = st.held, st.committed, []
        for t in range(T):
            r, held, committed = self.regime(replace(st, x=xs[t], v=vs[t], held=held, committed=committed), codes[t])
            red.append(r)
        return ((xs[1:T + 1] - xs[:T]) * torch.stack(red).float()).sum(0)

    def new_delay(self, st, xs, vs, T):
        """Delay gained over the first T steps of a rollout of st (xs, vs from rollout) by the
        road users before the line, per row -> [B]. A step counts while the road user is before
        the line at its end, as SUMOEnv.new_delay_rates counts it (cfg.upper_delay_charge = "new")."""
        bike = (st.vtype == TYPE_BIKE).unsqueeze(0)
        before = st.valid.unsqueeze(0) & (xs[1:T + 1] < 0)
        gain = delay_gain(self.cfg, vs[1:T + 1], bike.expand_as(before))
        return torch.where(before, gain, torch.zeros_like(gain)).sum((0, 2))

    def rollout(self, st, codes, yield_active, yield_x, green_start, t0=0.0,
                use_glosa=True, use_residual=True, forced=None):
        """Roll T = codes.shape[0] steps. Returns trajectories x, v [T+1, B, N] and the final state."""
        xs, vs = [st.x], [st.v]
        for t in range(codes.shape[0]):
            f = None if forced is None else (forced[0][t], forced[1][t], forced[2][t])
            st = self.step(st, codes[t], yield_active[t], yield_x, green_start, t0 + t * self.cfg.dt,
                           use_glosa, use_residual, f)
            xs.append(st.x)
            vs.append(st.v)
        return torch.stack(xs), torch.stack(vs), st

"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = map(float, state)
    lr = wheelbase / 2.0
    beta = math.atan(lr / wheelbase * math.tan(steer))
    return np.array([x + v * math.cos(yaw + beta) * dt,
                     y + v * math.sin(yaw + beta) * dt,
                     yaw + v / lr * math.sin(beta) * dt,
                     max(0.0, v + accel * dt)])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    return math.inf if steer == 0 else wheelbase / math.tan(steer)
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    g = np.asarray(blocked, bool); H, W = g.shape
    if not (0 <= start[0] < H and 0 <= start[1] < W and 0 <= goal[0] < H and 0 <= goal[1] < W): return None
    if g[start] or g[goal]: return None
    moves = [(dr, dc, math.hypot(dr, dc)) for dr in (-1,0,1) for dc in (-1,0,1) if dr or dc]
    pq=[(0.0, 0.0, start)]; came={}; cost={start:0.0}
    while pq:
        _, dcur, cur = heapq.heappop(pq)
        if dcur != cost.get(cur): continue
        if cur == goal:
            out=[cur]
            while out[-1] != start: out.append(came[out[-1]])
            return out[::-1]
        for dr,dc,w in moves:
            nxt=(cur[0]+dr,cur[1]+dc)
            if not (0<=nxt[0]<H and 0<=nxt[1]<W) or g[nxt]: continue
            if dr and dc and (g[cur[0],nxt[1]] or g[nxt[0],cur[1]]): continue
            nd=dcur+w
            if nd < cost.get(nxt, math.inf):
                cost[nxt]=nd; came[nxt]=cur
                h=math.hypot(goal[0]-nxt[0], goal[1]-nxt[1])
                heapq.heappush(pq,(nd+h,nd,nxt))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    g = np.asarray(env.grid, bool)
    path = None
    for m in [margin_cells + 1, margin_cells, 0]:
        bg = inflate(g, m)
        a = tuple(env.cell_of(env.start[0], env.start[1])); b = tuple(env.cell_of(env.goal[0], env.goal[1]))
        bg[a] = bg[b] = False
        path = astar(bg, a, b)
        if path is not None: break
    if path is None: return None
    scale = float(getattr(env, "cell", spacing))
    pts = np.array([(c[1] + .5, c[0] + .5) for c in path]) * scale
    pts[0] = np.asarray(env.start[:2], float)
    pts[-1] = np.asarray(env.goal[:2], float)
    return resample(fillet(pts, radius, lambda x,y,h: env.pose_free(x,y,h)), spacing)
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    T=float(T); t=np.arange(0.0,T,dt); t=np.append(t,T)
    A=np.array([[1,0,0,0,0,0],[0,1,0,0,0,0],[0,0,2,0,0,0],
                [1,T,T*T,T**3,T**4,T**5],[0,1,2*T,3*T*T,4*T**3,5*T**4],
                [0,0,2,6*T,12*T*T,20*T**3]],float)
    c=np.linalg.solve(A,np.array([d0,d_dot0,0,d1,0,0],float))
    d=sum(c[i]*t**i for i in range(6)); s=s0+v*t
    x,y,_=road.to_xy(s,d); jerk=sum((6*c[3]+24*c[4]*t+60*c[5]*t*t)**2)*dt
    return {'t':t,'s':s,'d':d,'xy':np.stack([x,y],1),'jerk_cost':float(jerk),'coeffs':c}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D=abs(float(D));
    if D == 0: return 0.0
    return max(math.sqrt(10*D/(math.sqrt(3)*a_lat_max)), (60*D/j_lat_max)**(1/3))
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integ, prev = state; integ += err*dt
    integ=max(-i_limit,min(i_limit,integ)); der=0.0 if prev is None else (err-prev)/dt
    u=max(-limit,min(limit,kp*err+ki*integ+kd*der)); return float(u),(integ,err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x,y,yaw=map(float,pose); dx,dy=np.asarray(target,float)-[x,y]
    lx=math.cos(yaw)*dx+math.sin(yaw)*dy; ly=-math.sin(yaw)*dx+math.cos(yaw)*dy; l2=lx*lx+ly*ly
    return 0.0 if l2<1e-6 else math.atan2(2*wheelbase*ly,l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x,y,yaw=map(float,pose); fa=np.array([x+wheelbase/2*math.cos(yaw),y+wheelbase/2*math.sin(yaw)])
    p=np.asarray(path_xy); i=int(np.argmin(np.sum((p-fa)**2,axis=1))); q=p[i]
    tangent=np.array([math.cos(path_yaw[i]),math.sin(path_yaw[i])])
    # Positive e means the front axle is left of the path.  Using
    # (front_axle - path_point) gives the required sign convention.
    e=float(np.cross(tangent,fa-q))
    return _wrap(float(path_yaw[i])-yaw)+math.atan2(-k*e,v+k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        s, d, yaw_err = (float(q) for q in obs["frenet"]); v=float(obs["ego"][3])
        if self.lane_d is None: self.lane_d = min(range(self.road.lanes), key=lambda i: abs(self.road.lane_d(i)-d)); self.lane_d=float(self.road.lane_d(self.lane_d))
        vref=curve_speed(self.road,s,self.v_set)
        accel,self.pid=pid_step(self.pid,vref-v,obs.get("dt",0.05),self.kp_v,self.ki_v,limit=2.0,i_limit=10.0)
        if self.law == "stanley":
            x,y=float(obs["ego"][0]),float(obs["ego"][1]); yaw=float(obs["ego"][2])
            ss=s+np.arange(-5,80,.5); xs,ys,hy=self.road.to_xy(ss,np.full_like(ss,self.lane_d))
            steer=stanley((x,y,yaw),v,np.c_[xs,ys],hy,k=self.k)
            if self.ff: steer += math.atan(WHEELBASE*float(self.road.curvature_at(s)))
        else:
            ld=max(self.ld_min,self.ld_gain*max(v,1.0)); x,y,_=self.road.to_xy(s+ld,self.lane_d)
            steer=pure_pursuit(obs["ego"][:3],(x,y))
        return float(np.clip(steer,-MAX_STEER,MAX_STEER)),float(accel)


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        if self.plan is None:
            return float(lane_d)
        tt = float(t) - float(self.plan["t0"])
        if tt >= float(self.plan["T"]):
            return float(self.plan["d1"])
        c = self.plan["coeffs"]
        tt = max(0.0, tt)
        return float(sum(c[i] * tt ** i for i in range(6)))

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        now = float(obs["t"])
        if self.target is None:
            self.target = int(self.road.lane_index(d))
        if self.plan is not None and now - self.plan["t0"] >= self.plan["T"]:
            self.plan = None
            self.cooldown = 1.0
        self.cooldown = max(0.0, self.cooldown - 0.05)
        desired = self.target
        if self.plan is None and self.cooldown <= 0.0:
            if self.blocked_ahead(float(self.road.lane_d(self.target)), s, v, acts):
                # Prefer passing on the left, then use the right lane if possible.
                for cand in (self.target + 1, self.target - 1):
                    if self.lane_is_safe(cand, s, d, v, acts):
                        desired = cand
                        break
            elif self.target > 0 and self.lane_is_safe(self.target - 1, s, d, v, acts):
                desired = self.target - 1
            if desired != self.target:
                d1 = float(self.road.lane_d(desired))
                T = max(self.t_lc, min_duration(d1 - d, 2.0, 4.0))
                self.plan = quintic_lane_change(self.road, s, d, 0.0, d1, max(v, 1.0), T, dt=0.05)
                self.plan.update({"t0": now, "T": T, "d1": d1})
                self.target = desired
                self.cooldown = T
        return self.target

    def __call__(self, obs):
        s, d, _ = (float(q) for q in obs["frenet"])
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        acts = self.perceive(obs)
        self._decide(obs, s, d, v, acts)
        lane_d = float(self.road.lane_d(self.target))
        dt = 0.05
        # Track a short, time-parameterised section of the planned Frenet path.
        # Keep the reference ahead of the vehicle.  Including a long section
        # behind it can make the nearest-point Stanley projection jump back to
        # the old lane during a lane change.
        ss = s + np.arange(0.0, 65.0, 0.5)
        if self.plan is None:
            ds = np.full_like(ss, lane_d)
        else:
            ds = np.array([self._d_ref(float(obs["t"]) + (q - s) / max(v, 1.0), lane_d) for q in ss])
        xs, ys, hy = self.road.to_xy(ss, ds)
        stanley_cmd = stanley((x, y, yaw), v, np.c_[xs, ys], hy,
                              k=self.k_lat, k_soft=self.k_soft)
        # A look-ahead command damps the very aggressive nearest-point
        # correction that can occur while the quintic is moving laterally.
        look = max(7.0, 0.45 * max(v, 1.0))
        d_look = self._d_ref(float(obs["t"]) + look / max(v, 1.0), lane_d)
        tx, ty, _ = self.road.to_xy(s + look, d_look)
        pp_cmd = pure_pursuit((x, y, yaw), (float(tx), float(ty)))
        steer = 0.35 * stanley_cmd + 0.65 * pp_cmd
        # The sampled reference already carries the road heading/curvature;
        # adding a second feed-forward term here would double-count bends.
        # ACC must follow the lane we are actually driving in.  Passing every
        # lane here makes a car in the adjacent passing lane look like a lead
        # vehicle and can unnecessarily brake the ego car until timeout.
        self.accel = self.speed_command(s, d, v, [lane_d], acts, self.accel, dt=dt)
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), float(self.accel), {"lane": int(self.target), "d_ref": self._d_ref(float(obs["t"]), lane_d)}


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    n = int(horizon)
    kap = np.broadcast_to(np.asarray(kappa, float), (n,))
    # Roll out the linear model and construct the affine mapping
    # [e_y[1:], e_psi[1:]] = base + G u.
    def rollout(u):
        ey, ep = float(e_y), float(e_psi)
        out_y, out_p = [], []
        for j in range(n):
            ey = ey + v * dt * ep
            ep = ep + (v * dt / wheelbase) * float(u[j]) - v * kap[j] * dt
            out_y.append(ey); out_p.append(ep)
        return np.asarray(out_y), np.asarray(out_p)
    z = np.zeros(n); by, bp = rollout(z)
    G_y = np.zeros((n, n)); G_p = np.zeros((n, n))
    gain = v * dt / wheelbase
    for j in range(n):
        ey = ep = 0.0
        for i in range(j, n):
            ey += v * dt * ep
            ep += gain if i == j else 0.0
            G_y[i, j] = ey; G_p[i, j] = ep
    target = float(ref)
    H = q_y * (G_y.T @ G_y) + q_psi * (G_p.T @ G_p) + r * np.eye(n)
    g = q_y * (G_y.T @ (by - target)) + q_psi * (G_p.T @ bp)
    if n:
        D = np.zeros((n, n)); D[0, 0] = 1.0
        if n > 1: D[1:] = np.diff(np.eye(n), axis=0)
        off = np.zeros(n); off[0] = -float(steer_prev)
        H += r_rate * (D.T @ D)
        g += r_rate * (D.T @ off)
    u = np.asarray(warm, float).copy() if warm is not None and len(warm) == n else np.full(n, steer_prev)
    lam = max(float(np.linalg.eigvalsh(H).max()), 1e-9)
    for _ in range(int(iters)):
        u -= (H @ u + g) / lam
        u = np.clip(u, -max_steer, max_steer)
        prev = float(steer_prev)
        for j in range(n):
            u[j] = np.clip(u[j], prev - max_rate * dt, prev + max_rate * dt)
            prev = u[j]
    ey, ep = rollout(u)
    cost = float(q_y * np.sum((ey - target) ** 2) + q_psi * np.sum(ep ** 2) + r * np.sum(u ** 2))
    if n > 1: cost += float(r_rate * np.sum(np.diff(np.r_[steer_prev, u]) ** 2))
    return float(u[0]), {"u": u, "e_y": np.r_[e_y, ey], "e_psi": np.r_[e_psi, ep], "cost": cost}


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    v = max(float(v), 0.0)
    steer0 = float(steer)
    if v > 1e-9:
        lim = math.atan2(a_lat_max * wheelbase, v * v)
        steer = float(np.clip(steer0, -lim, lim))
    lat_clamped = abs(steer - steer0) > 1e-12
    ttc = math.inf
    brake = False
    if gap is not None and v > v_lead:
        closing = v - float(v_lead)
        ttc = float(gap) / closing if closing > 0 else math.inf
        if ttc < ttc_min:
            required = -(closing * closing) / (2.0 * max(float(gap) - d0, 0.5))
            if required < accel:
                accel = required
                brake = True
    return float(steer), float(accel), {"lat_clamped": lat_clamped, "ttc": ttc, "brake": brake}

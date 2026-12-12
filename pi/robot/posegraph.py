"""Offline drift correction of mapping sessions (semantic stage 5, 2026-11-13): a small 2D pose graph, numpy only (the
Pi's system Python, which robotd runs on, has no scipy). docs/house-graph.md, Drift correction.

Nodes: keyframe poses along each session's trail (every pg_kf_step_mm driven, at each start and end of a pivot, at
every place), the unknown anchor tag poses, and (pg_cam_yaw) one camera yaw offset. The home tag is fixed at the
origin facing +x: it is the home frame.

Edges:
  odometry   between consecutive keyframes of one trail: the raw dead reckoning (the recorded trail with every POSE SET
             taken back out), in the first keyframe's frame. Sigma along and across from the distance driven, heading
             from the distance, the rotation (pivots and panoramas cost more) and the time.
  sighting   every tag sighting at its frame time: distance and bearing at any range (camera CAMERA_AHEAD_MM ahead of
             the pose point), and the tag's own angle (tpose theta) only within robot/posefilter.py anchor_max_mm for
             the tag's size, where the filter trusts it. Sightings of one tag from one keyframe count at most
             pg_group_cap times between them (ten a second from a car standing still are one view, not ten).
Robust: Cauchy weights (scale pg_cauchy in sigmas) by reweighting at every step, so a flipped tag angle or a bad
distance does not drag the solution. Solved by Levenberg-Marquardt on the dense normal equations (a 40 m session is
about 300 keyframes: under a second on the Pi 5). Uncertainty: the inverse of the information matrix at the solution,
scaled up by the residuals' chi-square per degree of freedom when that is over 1.

Angles in degrees outside this module, radians inside. A pose is (x, y, h): mm, mm, heading CCW from the home x axis.
"""

import math

import numpy as np

from robot.tags import CAMERA_AHEAD_MM


def wrapr(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def wrapd(a):
    return (a + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- SE(2) on (x, y, h radians)
def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrapr(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def between(a, b):
    """b in a's frame."""
    return compose(inverse(a), b)


def rad_pose(p):
    return (float(p[0]), float(p[1]), math.radians(float(p[2])))


# ---------------------------------------------------------------- one trail
class Trail:
    """One session's trail as raw dead reckoning: the pose rows with every POSE SET (the recorded fix rows) taken back
    out, so consecutive rows differ only by what the wheels and the gyro measured. rec[i] is the recorded pose (home
    frame, filter-corrected), raw[i] the dead reckoning from rec[0]."""

    def __init__(self, name, rows, fixes):
        rows = sorted(rows, key=lambda r: r["t"])
        fixes = sorted((f for f in fixes if f.get("before") and f.get("after")), key=lambda f: f["t"])
        self.name = name
        self.t = np.array([r["t"] for r in rows], dtype=np.int64)
        self.rec = [rad_pose((r["x"], r["y"], r["h"])) for r in rows]
        self.raw = [self.rec[0]] if rows else []
        self.dist = [0.0]                           # raw path length at each row
        self.rot = [0.0]                            # raw absolute rotation (rad) at each row
        fi = 0
        for i in range(1, len(rows)):
            cur = self.rec[i - 1]
            rel = (0.0, 0.0, 0.0)
            while fi < len(fixes) and fixes[fi]["t"] <= rows[i]["t"]:
                f = fixes[fi]
                fi += 1
                if f["t"] < rows[i - 1]["t"]:
                    continue
                rel = compose(rel, between(cur, rad_pose(f["before"])))
                cur = rad_pose(f["after"])
            rel = compose(rel, between(cur, self.rec[i]))
            self.raw.append(compose(self.raw[-1], rel))
            self.dist.append(self.dist[-1] + math.hypot(rel[0], rel[1]))
            self.rot.append(self.rot[-1] + abs(rel[2]))

    def __len__(self):
        return len(self.t)

    def index_at(self, t):
        """(i, frac): t between rows i and i + 1, or None outside the trail."""
        if not len(self.t) or t < self.t[0] or t > self.t[-1]:
            return None
        i = int(np.searchsorted(self.t, t, side="right")) - 1
        i = min(max(i, 0), len(self.t) - 1)
        if i == len(self.t) - 1:
            return i, 0.0
        span = self.t[i + 1] - self.t[i]
        return i, (0.0 if span <= 0 else float(t - self.t[i]) / span)

    def raw_at(self, t):
        got = self.index_at(t)
        if got is None:
            return None
        i, f = got
        if f == 0.0:
            return self.raw[i]
        a, b = self.raw[i], self.raw[i + 1]
        return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), wrapr(a[2] + f * wrapr(b[2] - a[2])))

    def keyframes(self, cfg, force_t=()):
        """Row indices of the keyframes: the first and last rows, every pg_kf_step_mm driven, every pg_kf_turn_deg
        turned, where turning starts or stops (a pivot's start and end), and the rows nearest each forced time (the
        places)."""
        n = len(self.t)
        if n == 0:
            return []
        step, turn = cfg["pg_kf_step_mm"], math.radians(cfg["pg_kf_turn_deg"])
        forced = set()
        for t in force_t:
            got = self.index_at(t)
            if got is not None:
                forced.add(got[0] + (1 if got[1] > 0.5 else 0))
        kf, last, mode = [0], 0, None
        for i in range(1, n):
            dd = self.dist[i] - self.dist[i - 1]
            dr = self.rot[i] - self.rot[i - 1]
            m = "turn" if dr > math.radians(0.3) and dd < 5 else "move" if dd > 2 else "still"
            sd, sr = self.dist[i] - self.dist[last], self.rot[i] - self.rot[last]
            change = (mode is not None and m != "still" and mode != "still" and m != mode
                      and (sd >= 50 or sr >= math.radians(5)))
            if i in forced or sd >= step or sr >= turn or change:
                if i - 1 > last and change:
                    kf.append(i - 1)                # the end of the previous kind of motion
                kf.append(i)
                last = i
            if m != "still":
                mode = m
        if kf[-1] != n - 1:
            kf.append(n - 1)
        return sorted(set(kf))


# ---------------------------------------------------------------- the problem
class Problem:
    """Variables: 3 per keyframe (all trails), 3 per unknown tag, and the camera yaw when solved. Built by add_trail,
    add_sightings, then solve()."""

    def __init__(self, cfg, home_id, tag_ids, tag_sizes=None, solve_cam_yaw=None):
        from robot.posefilter import anchor_max_mm
        self.cfg = cfg
        self.home_id = home_id
        self.tag_ids = [i for i in tag_ids if i != home_id]
        self.theta_max = {i: anchor_max_mm((tag_sizes or {}).get(i)) for i in [home_id] + self.tag_ids}
        self.solve_yaw = cfg["pg_cam_yaw"] if solve_cam_yaw is None else solve_cam_yaw
        self.trails, self.kf = [], []               # kf: [(trail no, row index)]
        self.kf_of = []                             # per trail: its keyframe rows and their variable numbers
        self.x0 = []
        self.odo = []                               # (a, b, z(3), sigma(3))
        self.sight = []                             # dicts
        self.tag_var = {}
        self.tag_prior = {}
        self.yaw_var = None

    # -- building
    def add_trail(self, trail, force_t=()):
        rows = trail.keyframes(self.cfg, force_t)
        base = len(self.kf)
        self.trails.append(trail)
        self.kf_of.append((rows, list(range(base, base + len(rows)))))
        for r in rows:
            self.kf.append((len(self.trails) - 1, r))
            self.x0.extend(trail.rec[r])
        c = self.cfg
        for j in range(1, len(rows)):
            a, b = rows[j - 1], rows[j]
            z = between(trail.raw[a], trail.raw[b])
            d = trail.dist[b] - trail.dist[a]
            rot = trail.rot[b] - trail.rot[a]
            dt = (trail.t[b] - trail.t[a]) / 60000.0
            s_al = math.hypot(c["pg_along_frac"] * d, 3.0)
            s_lat = math.hypot(c["pg_lat_frac"] * d, 3.0)
            s_h = math.sqrt((c["pg_deg_per_m"] * d / 1000) ** 2 + (c["pg_turn_frac"] * math.degrees(rot)) ** 2
                            + (c["pg_deg_per_min"] * dt) ** 2 + 0.05 ** 2)
            self.odo.append((base + j - 1, base + j, z, (s_al, s_lat, math.radians(s_h)), d, math.degrees(rot)))
        return rows

    def add_sightings(self, ti, rows):
        """Sighting rows (mapping.py sightings.jsonl) of trail ti. Rows of tags not in the problem are skipped."""
        trail = self.trails[ti]
        kf_rows, kf_vars = self.kf_of[ti]
        kr = np.array(kf_rows)
        out = []
        for s in rows:
            tid = s["id"]
            if tid != self.home_id and tid not in self.tag_ids:
                continue
            p = trail.raw_at(s["t"])
            if p is None:
                continue
            got = trail.index_at(s["t"])
            k = int(np.searchsorted(kr, got[0], side="right")) - 1
            k = max(k, 0)
            off = between(trail.raw[kf_rows[k]], p)
            theta = s["tpose"][2] if s.get("tpose") else None
            out.append({"trail": ti, "kv": kf_vars[k], "off": off, "tag": tid, "t": s["t"], "dist": float(s["dist"]),
                        "brg": math.radians(s["brg"]), "theta": None if theta is None else math.radians(theta),
                        "use_theta": theta is not None and s["dist"] <= self.theta_max.get(tid, 0)})
        self.sight.extend(out)
        return len(out)

    def init_tags(self, guesses):
        """guesses: {tag id: (x, y, heading deg or None)}: the start values (robot/housegraph.py estimates)."""
        for tid in self.tag_ids:
            g = guesses.get(tid)
            if g is None:
                continue
            self.tag_var[tid] = len(self.x0)
            h = g[2]
            if h is None:                       # face the side it was seen from
                cams = [self._cam0(s) for s in self.sight if s["tag"] == tid]
                h = math.degrees(math.atan2(np.mean([c[1] for c in cams]) - g[1], np.mean([c[0] for c in cams]) - g[0])) \
                    if cams else 0.0
            self.x0.extend((float(g[0]), float(g[1]), math.radians(h)))
            self.tag_prior[tid] = math.radians(h)
        self.sight = [s for s in self.sight if s["tag"] == self.home_id or s["tag"] in self.tag_var]
        self.yaw_var = None
        if self.solve_yaw:
            self.yaw_var = len(self.x0)
            self.x0.append(0.0)

    def _cam0(self, s):
        k = self.x0[3 * s["kv"]: 3 * s["kv"] + 3]
        p = compose(k, s["off"])
        return p[0] + CAMERA_AHEAD_MM * math.cos(p[2]), p[1] + CAMERA_AHEAD_MM * math.sin(p[2])

    # -- the group cap: sightings of one tag from one keyframe share pg_group_cap views
    def _group_w(self):
        n = {}
        for s in self.sight:
            n[(s["kv"], s["tag"])] = n.get((s["kv"], s["tag"]), 0) + 1
        cap = self.cfg["pg_group_cap"]
        return np.array([min(1.0, cap / n[(s["kv"], s["tag"])]) for s in self.sight])

    # -- residuals and Jacobians, vectorized
    def linearize(self, x):
        """Whitened residual blocks: list of (kind, r (m x k), idx (m x v), J (m x k x v), w_base (m)). idx -1: no
        variable (a fixed tag)."""
        blocks = []
        # odometry
        if self.odo:
            A = np.array([o[0] for o in self.odo])
            B = np.array([o[1] for o in self.odo])
            Z = np.array([o[2] for o in self.odo])
            S = np.array([o[3] for o in self.odo])
            xa, ya, ha = x[3 * A], x[3 * A + 1], x[3 * A + 2]
            xb, yb, hb = x[3 * B], x[3 * B + 1], x[3 * B + 2]
            c, s = np.cos(ha), np.sin(ha)
            dx, dy = xb - xa, yb - ya
            px, py = c * dx + s * dy, -s * dx + c * dy
            r = np.stack([px - Z[:, 0], py - Z[:, 1], wrapr(hb - ha - Z[:, 2])], 1) / S
            idx = np.stack([3 * A, 3 * A + 1, 3 * A + 2, 3 * B, 3 * B + 1, 3 * B + 2], 1)
            J = np.zeros((len(A), 3, 6))
            J[:, 0, 0], J[:, 0, 1], J[:, 0, 2], J[:, 0, 3], J[:, 0, 4] = -c, -s, py, c, s
            J[:, 1, 0], J[:, 1, 1], J[:, 1, 2], J[:, 1, 3], J[:, 1, 4] = s, -c, -px, -s, c
            J[:, 2, 2], J[:, 2, 5] = -1, 1
            J /= S[:, :, None]
            blocks.append(("odo", r, idx, J, np.ones(len(A))))
        if self.sight:
            n = len(self.sight)
            K = np.array([s["kv"] for s in self.sight])
            O = np.array([s["off"] for s in self.sight])
            xk, yk, hk = x[3 * K], x[3 * K + 1], x[3 * K + 2]
            c, s = np.cos(hk), np.sin(hk)
            px = xk + c * O[:, 0] - s * O[:, 1]
            py = yk + s * O[:, 0] + c * O[:, 1]
            ph = hk + O[:, 2]
            a = CAMERA_AHEAD_MM
            cx, cy = px + a * np.cos(ph), py + a * np.sin(ph)
            dcx_dh = -s * O[:, 0] - c * O[:, 1] - a * np.sin(ph)
            dcy_dh = c * O[:, 0] - s * O[:, 1] + a * np.cos(ph)
            tv = np.array([self.tag_var.get(s_["tag"], -1) for s_ in self.sight])
            fixed = tv < 0
            tx = np.where(fixed, 0.0, x[np.where(fixed, 0, tv)])
            ty = np.where(fixed, 0.0, x[np.where(fixed, 0, tv) + 1])
            tf = np.where(fixed, 0.0, x[np.where(fixed, 0, tv) + 2])
            yaw = x[self.yaw_var] if self.yaw_var is not None else 0.0
            vx, vy = tx - cx, ty - cy
            d = np.hypot(vx, vy)
            d = np.maximum(d, 1.0)
            ux, uy = vx / d, vy / d
            nx, ny = -vy / d ** 2, vx / d ** 2
            dist = np.array([s_["dist"] for s_ in self.sight])
            brg = np.array([s_["brg"] for s_ in self.sight])
            c_ = self.cfg
            sd = np.hypot(c_["pg_dist_frac"] * dist, c_["pg_dist_mm"])
            sb = np.full(n, math.radians(c_["pg_brg_deg"]))
            r = np.stack([(d - dist) / sd, wrapr(np.arctan2(vy, vx) - ph - yaw - brg) / sb], 1)
            yv = self.yaw_var if self.yaw_var is not None else -1
            idx = np.stack([3 * K, 3 * K + 1, 3 * K + 2, np.where(fixed, -1, tv), np.where(fixed, -1, tv + 1),
                            np.full(n, yv)], 1)
            J = np.zeros((n, 2, 6))
            J[:, 0, 0], J[:, 0, 1], J[:, 0, 2] = -ux, -uy, -(ux * dcx_dh + uy * dcy_dh)
            J[:, 0, 3], J[:, 0, 4] = ux, uy
            J[:, 1, 0], J[:, 1, 1], J[:, 1, 2] = -nx, -ny, -(nx * dcx_dh + ny * dcy_dh) - 1
            J[:, 1, 3], J[:, 1, 4], J[:, 1, 5] = nx, ny, -1
            J[:, 0] /= sd[:, None]
            J[:, 1] /= sb[:, None]
            gw = self._group_w()
            blocks.append(("rb", r, idx, J, gw))
            m = np.array([s_["use_theta"] for s_ in self.sight])
            if m.any():
                th = np.array([s_["theta"] if s_["use_theta"] else 0.0 for s_ in self.sight])[m]
                st = np.radians(np.maximum(c_["pg_theta_deg_per_m"] * dist[m] / 1000, 1.0))
                rt = (wrapr(ph[m] + yaw - tf[m] - th) / st)[:, None]
                idt = np.stack([3 * K[m] + 2, np.where(fixed[m], -1, tv[m] + 2), np.full(m.sum(), yv)], 1)
                Jt = np.zeros((m.sum(), 1, 3))
                Jt[:, 0, 0], Jt[:, 0, 1], Jt[:, 0, 2] = 1, -1, 1
                Jt[:, 0] /= st[:, None]
                blocks.append(("theta", rt, idt, Jt, gw[m]))
        # priors: each trail's first keyframe (weak), tag faces (weak), the camera yaw
        pr_idx, pr_r, pr_j = [], [], []
        for rows, vars_ in self.kf_of:
            v = vars_[0]
            for k, sig in ((0, 1e4), (1, 1e4), (2, math.pi)):
                pr_idx.append(3 * v + k)
                pr_r.append((x[3 * v + k] - self.x0[3 * v + k]) / sig if k < 2 else wrapr(x[3 * v + 2] - self.x0[3 * v + 2]) / sig)
                pr_j.append(1 / sig)
        for tid, v in self.tag_var.items():
            for k in (0, 1):                    # position: a 100 m prior, only so a tag no sighting fixes stays solvable
                pr_idx.append(v + k)
                pr_r.append((x[v + k] - self.x0[v + k]) / 1e5)
                pr_j.append(1e-5)
            sig = math.radians(self.cfg["pg_face_prior_deg"])
            pr_idx.append(v + 2)
            pr_r.append(wrapr(x[v + 2] - self.tag_prior[tid]) / sig)
            pr_j.append(1 / sig)
        if self.yaw_var is not None:
            sig = math.radians(self.cfg["pg_cam_yaw_prior_deg"])
            pr_idx.append(self.yaw_var)
            pr_r.append(x[self.yaw_var] / sig)
            pr_j.append(1 / sig)
        if pr_idx:
            blocks.append(("prior", np.array(pr_r)[:, None], np.array(pr_idx)[:, None],
                           np.array(pr_j)[:, None, None], np.ones(len(pr_idx))))
        return blocks

    def robust_w(self, blocks):
        c = self.cfg["pg_cauchy"]
        out = []
        for kind, r, idx, J, wb in blocks:
            if kind in ("rb", "theta"):
                e2 = np.sum(r ** 2, 1)
                out.append(wb / (1 + e2 / c ** 2))
            else:
                out.append(wb)
        return out

    @staticmethod
    def cost(blocks, ws):
        return float(sum(np.sum(w * np.sum(r ** 2, 1)) for (_, r, _, _, _), w in zip(blocks, ws)))

    def normal(self, blocks, ws, nvar):
        H = np.zeros((nvar + 1, nvar + 1))          # the last row and column collect the fixed (-1) entries
        g = np.zeros(nvar + 1)
        for (kind, r, idx, J, _), w in zip(blocks, ws):
            ii = np.where(idx < 0, nvar, idx)
            JtJ = np.einsum("mkv,mku->mvu", J, J) * w[:, None, None]
            Jtr = np.einsum("mkv,mk->mv", J, r) * w[:, None]
            np.add.at(H, (ii[:, :, None], ii[:, None, :]), JtJ)
            np.add.at(g, ii, Jtr)
        return H[:nvar, :nvar], g[:nvar]

    @staticmethod
    def structured_solve(H, g, nk, want_cov=False):
        """Solve H dx = g where the first nk variables are keyframes (3 each, in trail order) and the rest the tags and
        the camera yaw. The keyframe block is block-tridiagonal (odometry joins only neighbours; a sighting touches one
        keyframe), so it is eliminated by a block Thomas pass and the few tag variables solved on the Schur
        complement: linear in the trail length (a dense solve of a 40 m session took 0.3 s, this about 20 ms).
        want_cov: also the tags' covariance block (the inverse of the Schur complement)."""
        n = len(g)
        nb = nk // 3
        A_idx = [slice(3 * i, 3 * i + 3) for i in range(nb)]
        B = H[:nk, nk:]
        R = np.concatenate([g[:nk, None], B], 1)            # A^-1 [g_a, B] in one pass
        Dp, Rp, U = [None] * nb, [None] * nb, [None] * nb
        for i in range(nb):
            Di = H[A_idx[i], A_idx[i]]
            Ri = R[A_idx[i]]
            if i:
                L = H[A_idx[i], A_idx[i - 1]]
                M = L @ np.linalg.inv(Dp[i - 1])
                Di = Di - M @ U[i - 1]
                Ri = Ri - M @ Rp[i - 1]
            Dp[i], Rp[i] = Di, Ri
            U[i] = H[A_idx[i], A_idx[i + 1]] if i + 1 < nb else None
        X = np.zeros_like(R)
        for i in range(nb - 1, -1, -1):
            rhs = Rp[i] if i + 1 == nb else Rp[i] - U[i] @ X[A_idx[i + 1]]
            X[A_idx[i]] = np.linalg.solve(Dp[i], rhs)
        Aig, AiB = X[:, 0], X[:, 1:]
        if n == nk:
            return Aig, None
        S = H[nk:, nk:] - B.T @ AiB
        xc = np.linalg.solve(S, g[nk:] - B.T @ Aig)
        xa = Aig - AiB @ xc
        cov = np.linalg.inv(S) if want_cov else None
        return np.concatenate([xa, xc]), cov

    def solve(self, iters=60, tol=1e-6):
        """Levenberg-Marquardt with the Cauchy weights redone at every step. Returns the result dict."""
        x = np.array(self.x0, dtype=float)
        nvar = len(x)
        self.nk = 3 * len(self.kf)
        lam = 1e-3
        blocks = self.linearize(x)
        ws = self.robust_w(blocks)
        cost0 = cost = self.cost(blocks, ws)
        it = 0
        for it in range(1, iters + 1):
            H, g = self.normal(blocks, ws, nvar)
            D = np.diag(H).copy()
            D[D <= 0] = 1e-9
            improved = False
            for _ in range(10):
                try:
                    dx, _ = self.structured_solve(H + lam * np.diag(D), -g, self.nk)
                except np.linalg.LinAlgError:
                    lam *= 10
                    continue
                xn = x + dx
                bn = self.linearize(xn)
                cn = self.cost(bn, ws)                  # the same weights: a fair comparison
                if cn < cost:
                    x, blocks, improved = xn, bn, True
                    lam = max(lam / 3, 1e-7)
                    break
                lam *= 10
            ws = self.robust_w(blocks)
            new = self.cost(blocks, ws)
            if not improved or abs(cost - new) <= tol * max(cost, 1.0):
                cost = new
                break
            cost = new
        H, g = self.normal(blocks, ws, nvar)
        _, cov = self.structured_solve(H, g, self.nk, want_cov=True)
        if cov is None:
            cov = np.zeros((0, 0))
        m = sum(r.size for _, r, _, _, _ in blocks)
        dof = max(1, m - nvar)
        chi2 = self.cost(blocks, ws)
        scale = max(1.0, chi2 / dof)
        self.x, self.blocks, self.ws, self.cov = x, blocks, ws, cov * scale
        return {"iterations": it, "cost_start": round(cost0, 1), "cost_end": round(chi2, 1), "dof": dof,
                "chi2_per_dof": round(chi2 / dof, 3), "cov_scale": round(scale, 3), "variables": nvar,
                "keyframes": len(self.kf), "odometry_edges": len(self.odo), "sightings": len(self.sight),
                "theta_sightings": int(sum(s["use_theta"] for s in self.sight))}

    # -- results
    def kf_pose(self, v, x=None):
        x = self.x if x is None else x
        return (x[3 * v], x[3 * v + 1], x[3 * v + 2])

    def tag_result(self, tid):
        v = self.tag_var[tid]
        C = self.cov[v - self.nk:v - self.nk + 3, v - self.nk:v - self.nk + 3]
        ev = np.linalg.eigvalsh(C[:2, :2])
        n = [s for s in self.sight if s["tag"] == tid]
        nt = [s for s in n if s["use_theta"]]
        w_rb = self._weights_of("rb", tid)
        return {"x_mm": round(float(self.x[v])), "y_mm": round(float(self.x[v + 1])),
                "heading_deg": round(math.degrees(wrapr(self.x[v + 2])), 1),
                "sd_x_mm": round(math.sqrt(max(C[0, 0], 0)), 1), "sd_y_mm": round(math.sqrt(max(C[1, 1], 0)), 1),
                "sd_mm": round(math.sqrt(max(ev[-1], 0)), 1),       # the long axis of the 1-sigma ellipse
                "sd_heading_deg": round(math.degrees(math.sqrt(max(C[2, 2], 0))), 2),
                "cov_xy": [[round(float(C[0, 0]), 1), round(float(C[0, 1]), 1)], [round(float(C[1, 0]), 1),
                                                                                  round(float(C[1, 1]), 1)]],
                "n": len(n), "n_heading": len(nt), "nearest_mm": round(min((s["dist"] for s in n), default=0)),
                "downweighted": int(sum(1 for w in w_rb if w < 0.5)),
                "heading_measured": bool(nt)}

    def _weights_of(self, kind, tid):
        for (k, r, idx, J, wb), w in zip(self.blocks, self.ws):
            if k == kind:
                if kind == "rb":
                    sel = np.array([s["tag"] == tid for s in self.sight])
                else:
                    sel = np.array([s["tag"] == tid for s in self.sight if s["use_theta"]])
                rob = 1 / (1 + np.sum(r ** 2, 1) / self.cfg["pg_cauchy"] ** 2)
                return rob[sel] if sel.size else []
        return []

    def cam_yaw(self):
        if self.yaw_var is None:
            return None
        v = self.yaw_var
        c = self.cov[v - self.nk, v - self.nk]
        return {"deg": round(math.degrees(self.x[v]), 2), "sd_deg": round(math.degrees(math.sqrt(max(c, 0))), 2)}

    def residuals(self):
        """One row per sighting: tag, t, dist, the distance and bearing residuals (mm, deg), the angle's (deg, when
        used), and the robust weight of each."""
        rb = th = None
        for (k, r, idx, J, wb), w in zip(self.blocks, self.ws):
            if k == "rb":
                rb = (r, 1 / (1 + np.sum(r ** 2, 1) / self.cfg["pg_cauchy"] ** 2))
            if k == "theta":
                th = (r, 1 / (1 + np.sum(r ** 2, 1) / self.cfg["pg_cauchy"] ** 2))
        out, j = [], 0
        c = self.cfg
        for i, s in enumerate(self.sight):
            sd = math.hypot(c["pg_dist_frac"] * s["dist"], c["pg_dist_mm"])
            row = {"trail": self.trails[s["trail"]].name, "t": int(s["t"]), "tag": s["tag"], "dist": round(s["dist"]),
                   "res_dist_mm": round(float(rb[0][i, 0]) * sd, 1),
                   "res_brg_deg": round(float(rb[0][i, 1]) * c["pg_brg_deg"], 2), "w": round(float(rb[1][i]), 3)}
            if s["use_theta"]:
                st = max(c["pg_theta_deg_per_m"] * s["dist"] / 1000, 1.0)
                row["res_theta_deg"] = round(float(th[0][j, 0]) * st, 2)
                row["w_theta"] = round(float(th[1][j]), 3)
                j += 1
            out.append(row)
        return out

    def corrected_trail(self, ti):
        """The corrected pose of every row of trail ti: each row's raw offset from the keyframes either side, put on
        their corrected poses and blended by the distance (the time while turning) between them."""
        trail = self.trails[ti]
        rows, vars_ = self.kf_of[ti]
        kr = np.array(rows)
        out = []
        for i in range(len(trail)):
            j = min(max(int(np.searchsorted(kr, i, side="right")) - 1, 0), len(rows) - 1)
            a, va = rows[j], vars_[j]
            pa = compose(self.kf_pose(va), between(trail.raw[a], trail.raw[i]))
            if j + 1 >= len(rows) or i == a:
                out.append(pa)
                continue
            b, vb = rows[j + 1], vars_[j + 1]
            pb = compose(self.kf_pose(vb), between(trail.raw[b], trail.raw[i]))
            span = trail.dist[b] - trail.dist[a]
            f = ((trail.dist[i] - trail.dist[a]) / span if span > 20 else
                 float(trail.t[i] - trail.t[a]) / max(1, int(trail.t[b] - trail.t[a])))
            out.append((pa[0] + f * (pb[0] - pa[0]), pa[1] + f * (pb[1] - pa[1]), wrapr(pa[2] + f * wrapr(pb[2] - pa[2]))))
        return out

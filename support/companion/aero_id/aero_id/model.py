"""Tailsitter model: actuation + phi-theory aero + elevon freestream, with the structure of
tailsitterGlobalPhi.py (tailsitter_id.global_phi), fitted from sufficient statistics.

tailsitterGlobalPhi.py fits everything at once with LBFGS. Its model is linear in all parameters
except phi (in eta), the elevon zero angles d0 and the wind. Here:

- **Linear part** (fixed wind, phi, d0): weighted least squares from Gram matrices, no samples
  needed. The actuation part is the linear superset of GlobalPhi's: per rotor w^2 and w^2 d (this
  absorbs d0 and GlobalPhi's sum/difference structure), servo rate and acceleration (GlobalPhi
  cxdd, cydd, cmdd, cmddd, cndd), rotor acceleration (cnwd) and rotor gyroscopic terms, the IMU
  offset r, and the rigid body with known mass and inertia (target I Odot + O x I O). Aero: the 14
  Phi coefficients of GlobalPhi (incl. the couplings Cyu, Czv) and Ce_m, Ce_n of tailsitter_id.aero_fit.
- **Wind speed Vw and phi**: the statistics are kept for every point of a grid (Vw x phi). The
  airspeed is v - Vw n, with the wind direction n given (see pipeline.Estimator). A solve fits every
  grid point, takes the one with the least weighted residual, refines it with a parabola per axis
  and interpolates the statistics there (Lagrange, 3 points per axis).
- **d0** enters only the elevon freestream terms. Their regressor is split into a part with d and
  a part eta w that is multiplied by d0, so d0 is chosen at solve time: given, or 'auto' from the
  pitch actuation (d0_m = -k_m / kd_m, which assumes no pitch moment from thrust alone, as
  GlobalPhi's default exclusion of cmww).

Every output row is weighted with 1/RMS of its residual (first pass with 1/std of the output,
then fixed over the grid, so costs are comparable, as aero_fit.fit_aero_outer). The rows are in
force/moment units, as aero_fit.
"""

from dataclasses import dataclass, field

import numpy as np

from .phases import PHASES

# --- aero model, as tailsitter_id/aero_fit.py (keep in sync) ----------------------------------------

PHI_NAMES = ["Cxu", "Czu", "Cyv", "Czw", "Cmu", "Clv", "Cnv", "Cmw", "Clp", "Cnp", "Cmq", "Cnr", "Cyu", "Czv"]
AERO_NAMES = PHI_NAMES + ["Ce_m", "Ce_n"]
N_PHI = len(PHI_NAMES)
# (row, col) in Phi of each of the Phi coefficients (mirrored to (col, row))
PHI_ENTRIES = {
    "Cxu": (0, 0), "Czu": (0, 2), "Cyv": (1, 1), "Czw": (2, 2), "Cmu": (0, 4), "Clv": (1, 3),
    "Cnv": (1, 5), "Cmw": (2, 4), "Clp": (3, 3), "Cnp": (3, 5), "Cmq": (4, 4), "Cnr": (5, 5),
    "Cyu": (0, 1), "Czv": (1, 2),
}
N_AERO = len(AERO_NAMES)


def phi_matrix(theta):
    Phi = np.zeros((6, 6))
    for k, name in enumerate(PHI_NAMES):
        i, j = PHI_ENTRIES[name]
        Phi[i, j] = Phi[j, i] = theta[k]
    return Phi


def quat_rotate_inv(q, v):
    """Inertial vectors v (N,3) to body, q (N,4) scalar first, body -> inertial."""
    qv = -q[:, 1:]
    tmp = 2. * np.cross(qv, v)
    return v + q[:, :1] * tmp + np.cross(qv, tmp)


# --- actuation and statistics --------------------------------------------------------------------------

ROWS = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]

# actuation terms per output row (see _terms())
_W2 = ["w2_0", "w2_1", "w2d_0", "w2d_1"]
ROW_TERMS = {
    0: _W2 + ["dd_0", "dd_1"],
    1: _W2 + ["dd_0", "dd_1"],
    2: _W2,
    3: _W2 + ["wdot_0", "wdot_1", "qw_0", "qw_1"],
    4: _W2 + ["dd_0", "dd_1", "ddd_0", "ddd_1", "wdot_0", "wdot_1", "pw_0", "pw_1", "rw_0", "rw_1"],
    5: _W2 + ["dd_0", "dd_1", "ddd_0", "ddd_1", "wdot_0", "wdot_1", "qw_0", "qw_1"],
}
R_IMU_NAMES = ["r_imu_x", "r_imu_y", "r_imu_z"]

# raw aero columns: the Phi entries, elevon parts with d (My, Mz) and the eta*w part multiplied by d0
N_AERO_RAW = N_PHI + 3
_CE_M_A, _CE_N_A, _E_B = N_PHI, N_PHI + 1, N_PHI + 2
_CE_M, _CE_N = N_PHI, N_PHI + 1  # effective elevon columns (index into AERO_NAMES)


def act_param_names(imu_offset=True):
    names = [f"{ROWS[r]}_{t}" for r in range(6) for t in ROW_TERMS[r]]
    return names + (R_IMU_NAMES if imu_offset else [])


def _aero_raw_cols(r):
    cols = [k for k, name in enumerate(PHI_NAMES) if r in PHI_ENTRIES[name]]
    if r == 4:
        cols += [_CE_M_A, _E_B]
    elif r == 5:
        cols += [_CE_N_A, _E_B]
    return cols


def _aero_eff_cols(r):
    cols = [k for k, name in enumerate(PHI_NAMES) if r in PHI_ENTRIES[name]]
    if r == 4:
        cols += [_CE_M]
    elif r == 5:
        cols += [_CE_N]
    return cols


def _skew(v):
    S = np.zeros(v.shape[:-1] + (3, 3))
    S[..., 0, 1], S[..., 0, 2] = -v[..., 2], v[..., 1]
    S[..., 1, 0], S[..., 1, 2] = v[..., 2], -v[..., 0]
    S[..., 2, 0], S[..., 2, 1] = -v[..., 1], v[..., 0]
    return S


def _terms(s):
    w, d, O = s['w'], s['d'], s['O']
    T = {}
    for m in range(2):
        T[f"w2_{m}"] = w[:, m] ** 2
        T[f"w2d_{m}"] = w[:, m] ** 2 * d[:, m]
        T[f"dd_{m}"] = s['dd'][:, m]
        T[f"ddd_{m}"] = s['ddd'][:, m]
        T[f"wdot_{m}"] = s['wdot'][:, m]
        T[f"pw_{m}"] = O[:, 0] * w[:, m]
        T[f"qw_{m}"] = O[:, 1] * w[:, m]
        T[f"rw_{m}"] = O[:, 2] * w[:, m]
    return T


def parse_grid(text):
    """'a:b:step' (inclusive), 'v1,v2,...' or a single value -> sorted array."""
    text = str(text).strip()
    if ":" in text:
        a, b, st = (float(x) for x in text.split(":"))
        n = int(np.floor((b - a) / st + 1e-9)) + 1
        return a + st * np.arange(n)
    return np.array(sorted(float(x) for x in text.split(",") if x.strip()))


def wind_dir_from_deg(from_deg):
    """Onboard estimator angle (where the wind comes FROM, NED, deg) -> unit vector the air moves TO."""
    a = np.radians(from_deg)
    return np.array([-np.cos(a), -np.sin(a), 0.])


@dataclass
class FitConfig:
    phases: set = field(default_factory=lambda: set(PHASES) - {"other"})
    wind_speeds: np.ndarray = field(default_factory=lambda: parse_grid("0:8:0.5"))  # grid (m/s)
    phi_grid: np.ndarray = field(default_factory=lambda: parse_grid("0:0.8:0.2"))
    d0: object = "auto"                 # 'auto' or (d0_0, d0_1) in rad
    imu_offset: bool = True
    elevon_freestream: bool = True
    mass: float = 0.564
    inertia: tuple = (5.73e-3, 1.35e-3, 5.43e-3)


class Statistics:
    """Gram blocks per phase, grid point and output row.

    Per row r the vector u = [actuation terms (+ r_imu for forces), y, 1] does not depend on the
    grid (block Gff); the raw aero columns a(g) do (blocks Gaf(g) = a u^T, Gaa(g) = a a^T).
    """

    def __init__(self, cfg: FitConfig, wind_dir=None):
        self.cfg = cfg
        self.Vw = np.asarray(cfg.wind_speeds, dtype=float)
        self.phis = np.asarray(cfg.phi_grid, dtype=float)
        self.G = len(self.Vw) * len(self.phis)
        self.wind_dir = None if wind_dir is None else np.asarray(wind_dir, dtype=float)
        P = len(PHASES)
        self.kf = [len(ROW_TERMS[r]) + (3 if (r < 3 and cfg.imu_offset) else 0) + 2 for r in range(6)]
        self.ka = [len(_aero_raw_cols(r)) for r in range(6)]
        self.Gff = [np.zeros((P, k, k)) for k in self.kf]
        self.Gaf = [np.zeros((P, self.G, ka, kf)) for ka, kf in zip(self.ka, self.kf)]
        self.Gaa = [np.zeros((P, self.G, ka, ka)) for ka in self.ka]
        self.count = np.zeros(P, dtype=np.int64)
        self.n_total = 0

    # --- accumulation ----------------------------------------------------------------------------

    def fixed_vectors(self, s):
        """[actuation terms, (r_imu), y, 1] per row, (N, kf_r) each."""
        cfg = self.cfg
        n = len(s['O'])
        T = _terms(s)
        I = np.asarray(cfg.inertia)
        O = s['O']
        y_mom = s['Odot'] * I + np.cross(O, O * I)  # I Odot + O x I O
        y = np.hstack((cfg.mass * s['acc'], y_mom))
        if cfg.imu_offset:
            R = cfg.mass * (_skew(s['Odot']) + _skew(O) @ _skew(O))  # m (Odot x r + O x (O x r)) = R r
        out = []
        for r in range(6):
            cols = [T[t] for t in ROW_TERMS[r]]
            u = np.column_stack(cols)
            if r < 3 and cfg.imu_offset:
                u = np.hstack((u, R[:, r, :]))
            out.append(np.hstack((u, y[:, r:r + 1], np.ones((n, 1)))))
        return out

    def aero_raw(self, s, wind_dir):
        """Raw aero regressors on the grid: (G, N, N_AERO_RAW)."""
        q = s['q'] / np.maximum(np.linalg.norm(s['q'], axis=1, keepdims=True), 1e-9)
        vB0 = quat_rotate_inv(q, s['v'])
        n = len(vB0)
        if wind_dir is None:
            nB = np.zeros_like(vB0)
        else:
            nB = quat_rotate_inv(q, np.broadcast_to(wind_dir, vB0.shape).copy())
        vB = vB0[None] - self.Vw[:, None, None] * nB[None]        # (Nv, N, 3)
        O = s['O']
        V2 = np.sum(vB ** 2, axis=2)                                # (Nv, N)
        eta = np.sqrt(V2[:, None, :] + self.phis[None, :, None] * np.sum(O ** 2, axis=1)[None, None])  # (Nv, Nphi, N)
        eta = eta.reshape(self.G, n)
        vBg = np.repeat(vB, len(self.phis), axis=0)                 # (G, N, 3)
        etaB = np.concatenate((vBg, np.broadcast_to(O, vBg.shape)), axis=2)
        # the Phi columns differ per row (-eta etaB_j in row i, -eta etaB_i in row j): see rows_aero()
        A = np.zeros((self.G, n, N_AERO_RAW))
        self._eta, self._etaB = eta, etaB
        d = s['d']
        wv = vBg[:, :, 2]
        if self.cfg.elevon_freestream:
            A[:, :, _CE_M_A] = -eta * wv * (d[:, 0] + d[:, 1])[None]
            A[:, :, _CE_N_A] = -eta * wv * (d[:, 0] - d[:, 1])[None]
            A[:, :, _E_B] = eta * wv
        return A

    def rows_aero(self, A_raw, r):
        """(G, N, ka_r) raw aero columns of row r."""
        eta, etaB = self._eta, self._etaB
        out = []
        for k in _aero_raw_cols(r):
            if k < N_PHI:
                i, j = PHI_ENTRIES[AERO_NAMES[k]]
                other = j if r == i else i
                out.append(-eta * etaB[:, :, other])
            else:
                out.append(A_raw[:, :, k])
        return np.stack(out, axis=2)

    def add(self, labels, s, wind_dir=None):
        valid = labels >= 0
        if not valid.any():
            return
        idx = np.flatnonzero(valid)
        lab = labels[idx]
        s = {k: v[idx] for k, v in s.items()}
        U = self.fixed_vectors(s)
        A_raw = self.aero_raw(s, self.wind_dir if wind_dir is None else wind_dir)
        rows_a = [self.rows_aero(A_raw, r) for r in range(6)]
        for p in np.unique(lab):
            sel = lab == p
            for r in range(6):
                u = U[r][sel]
                a = rows_a[r][:, sel, :]
                self.Gff[r][p] += u.T @ u
                self.Gaf[r][p] += a.transpose(0, 2, 1) @ u[None]
                self.Gaa[r][p] += a.transpose(0, 2, 1) @ a
            self.count[p] += sel.sum()
        self.n_total += len(idx)

    # --- solve -----------------------------------------------------------------------------------

    def _sum_phases(self, phases):
        ps = [PHASES.index(p) for p in PHASES if p in phases and self.count[PHASES.index(p)]]
        Gff = [sum((g[p] for p in ps), np.zeros(g.shape[1:])) for g in self.Gff]
        Gaf = [sum((g[p] for p in ps), np.zeros(g.shape[1:])) for g in self.Gaf]
        Gaa = [sum((g[p] for p in ps), np.zeros(g.shape[1:])) for g in self.Gaa]
        return Gff, Gaf, Gaa, ps

    def _row_gram(self, r, Gff, Gaf_g, Gaa_g, d0):
        """Effective Gram of row r over [act (row terms, r_imu), aero eff, y, 1], for a batch of grid
        points: Gaf_g (B, ka, kf), Gaa_g (B, ka, ka) -> (B, n, n)."""
        kf, ka = self.kf[r], self.ka[r]
        nact = kf - 2
        B = Gaf_g.shape[0]
        # raw order: act, aero raw, y, 1
        G = np.zeros((B, kf + ka, kf + ka))
        f = np.r_[0:nact, nact + ka, nact + ka + 1]          # positions of the fixed entries
        a = np.arange(nact, nact + ka)
        G[:, f[:, None], f[None, :]] = Gff
        G[:, a[:, None], f[None, :]] = Gaf_g
        G[:, f[:, None], a[None, :]] = Gaf_g.transpose(0, 2, 1)
        G[:, a[:, None], a[None, :]] = Gaa_g
        # raw aero -> effective aero (elevon: a + s b)
        raw = _aero_raw_cols(r)
        eff = _aero_eff_cols(r)
        T = np.zeros((kf + len(eff), kf + ka))
        T[:nact, :nact] = np.eye(nact)
        for e, k in enumerate(eff):
            if k < N_PHI:
                T[nact + e, nact + raw.index(k)] = 1.
            else:
                T[nact + e, nact + raw.index(_CE_M_A if k == _CE_M else _CE_N_A)] = 1.
                if self.cfg.elevon_freestream:
                    s = (d0[0] + d0[1]) if k == _CE_M else (d0[0] - d0[1])
                    T[nact + e, nact + raw.index(_E_B)] = s
        T[-2, -2] = T[-1, -1] = 1.
        return T @ G @ T.T

    def _layout(self):
        """Global parameter index of each effective column of each row."""
        names = act_param_names(self.cfg.imu_offset)
        n_act = len(names)
        rimu = [names.index(n) for n in R_IMU_NAMES] if self.cfg.imu_offset else []
        idx, k = [], 0
        for r in range(6):
            nt = len(ROW_TERMS[r])
            cols = list(range(k, k + nt))
            k += nt
            if r < 3:
                cols += rimu
            cols += [n_act + c for c in _aero_eff_cols(r)]
            idx.append(np.array(cols))
        return idx, n_act + N_AERO, names

    def _solve_batch(self, grams, wts, layout, n_par, final=False):
        """grams: per row (B, n, n). Returns theta (B, P), Hinv (B, P, P) or None, sse (B, 6), mean (B, 6)."""
        B = grams[0].shape[0]
        H = np.zeros((B, n_par, n_par))
        b = np.zeros((B, n_par))
        for r, G in enumerate(grams):
            ix = layout[r]
            nx = len(ix)
            H[:, ix[:, None], ix[None, :]] += wts[r] ** 2 * G[:, :nx, :nx]
            b[:, ix] += wts[r] ** 2 * G[:, :nx, nx]
        dg = np.diagonal(H, axis1=1, axis2=2)
        ok = np.all(dg > 0, axis=0)
        th = np.full((B, n_par), np.nan)
        Hinv = None
        s = 1. / np.sqrt(dg[:, ok])
        Hs = H[:, ok][:, :, ok] * s[:, :, None] * s[:, None, :]
        if final:
            Hs_inv = np.linalg.pinv(Hs, rcond=1e-12, hermitian=True)
            th[:, ok] = np.einsum('bij,bj->bi', Hs_inv, b[:, ok] * s) * s
            Hinv = np.full((B, n_par, n_par), np.nan)
            Hinv[:, ok[:, None] & ok[None, :]] = (Hs_inv * s[:, :, None] * s[:, None, :]).reshape(B, -1)
        else:
            th[:, ok] = np.linalg.solve(Hs + 1e-12 * np.eye(Hs.shape[1]), (b[:, ok] * s)[..., None])[..., 0] * s
        th0 = np.nan_to_num(th)
        sse = np.zeros((B, 6))
        mean = np.zeros((B, 6))
        for r, G in enumerate(grams):
            ix = layout[r]
            nx = len(ix)
            c = np.concatenate((-th0[:, ix], np.ones((B, 1))), axis=1)
            sse[:, r] = np.einsum('bi,bij,bj->b', c, G[:, :nx + 1, :nx + 1], c)
            mean[:, r] = np.einsum('bi,bi->b', c, G[:, :nx + 1, nx + 1])
        return th, Hinv, sse, mean

    def scan(self, phases=None, weights=None):
        """Weighted residual over the grid: (cost (Nv, Nphi), weights, N). Weights default to 1/RMS of
        the residual at the grid centre (after a first pass with 1/std of the outputs)."""
        cfg = self.cfg
        phases = cfg.phases if phases is None else phases
        Gff, Gaf, Gaa, ps = self._sum_phases(phases)
        N = int(sum(self.count[p] for p in ps))
        if N < 50:
            return None, None, N
        layout, n_par, _ = self._layout()
        d0 = np.zeros(2) if isinstance(cfg.d0, str) else np.asarray(cfg.d0, dtype=float)
        if weights is None:
            g_mid = (len(self.Vw) // 2) * len(self.phis) + len(self.phis) // 2
            Gs = [self._row_gram(r, Gff[r], Gaf[r][g_mid:g_mid + 1], Gaa[r][g_mid:g_mid + 1], d0) for r in range(6)]
            sd = np.array([np.sqrt(max(G[0, -2, -2] / N - (G[0, -2, -1] / N) ** 2, 0.)) for G in Gs])
            w1 = np.where(sd > 0, 1. / np.where(sd > 0, sd, 1.), 0.)
            _, _, sse, _ = self._solve_batch(Gs, w1, layout, n_par)
            rms = np.sqrt(np.maximum(sse[0], 0.) / N)
            weights = np.where(rms > 0, 1. / np.where(rms > 0, rms, 1.), 0.)
        grams = [self._row_gram(r, Gff[r], Gaf[r], Gaa[r], d0) for r in range(6)]
        _, _, sse, _ = self._solve_batch(grams, weights, layout, n_par)
        cost = (sse * weights ** 2).sum(axis=1).reshape(len(self.Vw), len(self.phis))
        return cost, weights, N

    def solve(self, phases=None, wind_dir=None, wind_source=None, weights=None):
        """Fit at the best grid point (refined: parabola per axis, statistics interpolated there).
        Returns a FitResult, or None with too few samples."""
        cfg = self.cfg
        phases = cfg.phases if phases is None else phases
        C, wts, N = self.scan(phases, weights)
        if C is None:
            return None
        Gff, Gaf, Gaa, ps = self._sum_phases(phases)
        layout, n_par, act_names = self._layout()
        nv, nphi = len(self.Vw), len(self.phis)
        iv, ip = np.unravel_index(int(np.argmin(C)), C.shape)
        Vw_hat, curv_v = _refine(self.Vw, C[:, ip], iv)
        phi_hat, curv_p = _refine(self.phis, C[iv, :], ip)
        # statistics at (Vw_hat, phi_hat): Lagrange interpolation over 3 nodes per axis
        wgrid = np.zeros((nv, nphi))
        for (jv, cv) in _lagrange(self.Vw, iv, Vw_hat):
            for (jp, cp) in _lagrange(self.phis, ip, phi_hat):
                wgrid[jv, jp] += cv * cp
        wflat = wgrid.ravel()
        Gaf_i = [np.tensordot(wflat, g, axes=(0, 0))[None] for g in Gaf]
        Gaa_i = [np.tensordot(wflat, g, axes=(0, 0))[None] for g in Gaa]
        # d0: given, or from the pitch actuation (iterated)
        d0 = np.zeros(2) if isinstance(cfg.d0, str) else np.asarray(cfg.d0, dtype=float)
        d0_src = "config"
        for it in range(3 if isinstance(cfg.d0, str) else 1):
            grams = [self._row_gram(r, Gff[r], Gaf_i[r], Gaa_i[r], d0) for r in range(6)]
            th, Hinv, sse, mean = self._solve_batch(grams, wts, layout, n_par, final=True)
            th, Hinv, sse, mean = th[0], Hinv[0], sse[0], mean[0]
            if isinstance(cfg.d0, str):
                d0_new = _d0_from_pitch(th, act_names)
                if d0_new is None:
                    d0_src = "auto failed, 0"
                    break
                d0, d0_src = d0_new, "auto (pitch actuation)"
        grams = [self._row_gram(r, Gff[r], Gaf_i[r], Gaa_i[r], d0) for r in range(6)]
        n_obs = 6 * N
        n_ident = int(np.isfinite(th).sum())
        ee = max(float(np.sum(wts ** 2 * sse)), 0.)
        s2 = ee / max(n_obs - n_ident, 1)
        th_std = np.sqrt(np.clip(np.diag(Hinv) * s2, 0., None))
        var = np.array([G[0, -2, -2] / N - (G[0, -2, -1] / N) ** 2 for G in grams])
        r2 = np.where(var > 0, 1. - (sse / N - (mean / N) ** 2) / np.where(var > 0, var, 1.), np.nan)
        Vw_std = np.sqrt(2. * s2 / curv_v) if curv_v and curv_v > 0 else np.nan
        phi_std = np.sqrt(2. * s2 / curv_p) if curv_p and curv_p > 0 else np.nan
        n_act = len(act_names)
        thA = th[n_act:]
        wdir = self.wind_dir if wind_dir is None else wind_dir
        return FitResult(
            phases=[PHASES[p] for p in ps], n=N, counts={PHASES[p]: int(self.count[p]) for p in range(len(PHASES))},
            act_names=act_names, theta_act=th[:n_act], theta_act_std=th_std[:n_act],
            theta_aero=thA, theta_aero_std=th_std[n_act:], Phi=phi_matrix(np.nan_to_num(thA)),
            wind_dir=None if wdir is None else [float(v) for v in wdir], wind_source=wind_source,
            wind_speed=float(Vw_hat), wind_speed_std=float(Vw_std),
            wind=None if wdir is None else [float(Vw_hat * v) for v in wdir],
            phi=float(phi_hat), phi_std=float(phi_std), d0=[float(v) for v in d0], d0_source=d0_src,
            r2=r2, weights=wts, cost=ee / N, cost_grid=(C / N), grid_Vw=self.Vw, grid_phi=self.phis,
            mass=cfg.mass, inertia=tuple(cfg.inertia))


def _refine(x, c, i):
    """Parabola through the minimum node and its neighbours: (vertex, second derivative)."""
    n = len(x)
    if n < 3:
        return float(x[i]), None
    j = min(max(i, 1), n - 2)
    xs, cs = x[j - 1:j + 2], c[j - 1:j + 2]
    a2, a1, _ = np.polyfit(xs, cs, 2)
    if a2 <= 0:
        return float(x[i]), None
    v = -a1 / (2 * a2)
    return float(np.clip(v, x[0], x[-1])), 2. * a2


def _lagrange(x, i, v):
    """[(node index, weight)] of the quadratic (or lower) Lagrange interpolation at v."""
    n = len(x)
    if n == 1:
        return [(0, 1.)]
    if n == 2:
        t = (v - x[0]) / (x[1] - x[0])
        return [(0, 1. - t), (1, t)]
    j = min(max(i, 1), n - 2)
    nodes = [j - 1, j, j + 1]
    out = []
    for a in nodes:
        w = 1.
        for b in nodes:
            if b != a:
                w *= (v - x[b]) / (x[a] - x[b])
        out.append((a, w))
    return out


def _d0_from_pitch(th, names):
    try:
        k = [th[names.index(f"My_w2_{m}")] for m in range(2)]
        kd = [th[names.index(f"My_w2d_{m}")] for m in range(2)]
    except ValueError:
        return None
    if not all(np.isfinite(k + kd)) or min(abs(v) for v in kd) == 0:
        return None
    d0 = np.array([-k[m] / kd[m] for m in range(2)])
    if np.any(np.abs(d0) > 1.):
        return None
    return d0


@dataclass
class FitResult:
    phases: list
    n: int
    counts: dict
    act_names: list
    theta_act: np.ndarray
    theta_act_std: np.ndarray
    theta_aero: np.ndarray
    theta_aero_std: np.ndarray
    Phi: np.ndarray
    wind_dir: list
    wind_source: str
    wind_speed: float
    wind_speed_std: float
    wind: list
    phi: float
    phi_std: float
    d0: list
    d0_source: str
    r2: np.ndarray
    weights: np.ndarray
    cost: float
    cost_grid: np.ndarray
    grid_Vw: np.ndarray
    grid_phi: np.ndarray
    mass: float
    inertia: tuple
    onboard_from_deg: float = None  # latest valid onboard wind estimate (from, deg), for comparison

    def to_dict(self):
        f = lambda a: [None if not np.isfinite(v) else float(v) for v in np.ravel(a)]
        g = lambda v: f([v])[0]
        return dict(
            phases=self.phases, samples=dict(used=self.n, per_phase=self.counts),
            actuation=dict(zip(self.act_names, f(self.theta_act))),
            actuation_std=dict(zip(self.act_names, f(self.theta_act_std))),
            aero=dict(zip(AERO_NAMES, f(self.theta_aero))), aero_std=dict(zip(AERO_NAMES, f(self.theta_aero_std))),
            Phi=[f(r) for r in self.Phi], phi=g(self.phi), phi_std=g(self.phi_std),
            wind_dir=self.wind_dir, wind_source=self.wind_source, wind_speed=g(self.wind_speed),
            wind_speed_std=g(self.wind_speed_std), wind=self.wind, d0=self.d0, d0_source=self.d0_source,
            r2=dict(zip(ROWS, f(self.r2))), cost=g(self.cost),
            cost_grid=dict(Vw=f(self.grid_Vw), phi=f(self.grid_phi), cost=[f(r) for r in self.cost_grid]),
            mass=self.mass, inertia=list(self.inertia), onboard_from_deg=self.onboard_from_deg)

    def summary(self):
        a = dict(zip(AERO_NAMES, self.theta_aero))
        sd = dict(zip(AERO_NAMES, self.theta_aero_std))
        wd = "unknown" if self.wind_dir is None else "(" + ", ".join(f"{v:+.2f}" for v in self.wind_dir) + ")"
        lines = [f"fit from {'+'.join(self.phases) or '-'} ({self.n} samples)",
                 f"  wind speed {self.wind_speed:.2f} +- {self.wind_speed_std:.2f} m/s along {wd} ({self.wind_source}), "
                 f"phi {self.phi:.3f} +- {self.phi_std:.3f}, d0 {self.d0[0]:+.3f} {self.d0[1]:+.3f} ({self.d0_source})",
                 f"  lift: Cxu (Phi 0,0) {a['Cxu']:+.4e} +- {sd['Cxu']:.1e}, Czu (Phi 2,0) {a['Czu']:+.4e} +- {sd['Czu']:.1e}",
                 "  aero: " + ", ".join(f"{n} {v:+.3e}" if np.isfinite(v) else f"{n} -" for n, v in a.items()),
                 "  R^2: " + ", ".join(f"{l} {v:.3f}" if np.isfinite(v) else f"{l} -" for l, v in zip(ROWS, self.r2))]
        return "\n".join(lines)

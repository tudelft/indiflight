"""Optional plots of a fit (`--plots DIR`), from the Estimator's sample buffer. Needs matplotlib, which
is imported only here: the fit itself stays numpy only.

Per fit (final, post or end) one set of PNGs in DIR/<kind>_<time>s_*.png:

- rows:          measured force/moment (target) and the model per output row over time, phases shaded,
                 R^2 of the fit and of both after a 2 Hz zero-phase low-pass.
- contributions: the model of each row split into its parts: rotors (w^2), elevon prop wash (w^2 d),
                 elevon freestream (Ce), Phi aero, the rest (servo/rotor dynamics, gyroscopic, IMU offset).
- airspeed:      ground speed, airspeed and its body components, angle of attack and the elevons with d0.
- residuals:     residual of each row against airspeed (binned mean and spread).
- cost:          the cost over the wind speed x phi grid with the chosen point.
"""

import os
from dataclasses import replace

import numpy as np

from .model import (AERO_NAMES, N_PHI, ROWS, Statistics, _aero_eff_cols, _aero_raw_cols, quat_rotate_inv,
                    _CE_M, _CE_M_A, _CE_N_A, _E_B)
from .phases import PHASES

UNITS = ["N", "N", "N", "Nm", "Nm", "Nm"]
GROUPS = ["rotors w^2", "elevon prop wash w^2 d", "elevon freestream Ce", "Phi aero", "other"]


def _group(name):
    if name[:3] in ("Fx_", "Fy_", "Fz_", "Mx_", "My_", "Mz_"):  # actuation term of a row
        name = name[3:]
    if name.startswith("w2d_"):
        return 1
    if name.startswith("w2_"):
        return 0
    if name == "Ce_m" or name == "Ce_n":
        return 2
    if name in AERO_NAMES:
        return 3
    return 4


def predict(est, res):
    """Per sample of the fit phases: time, labels, target y (N, 6), model (N, 6), contributions (N, 6, len(GROUPS)), airspeed
    in body axes (N, 3) and the signals. None if the buffer is empty."""
    labels, sig = est.samples()
    keep = np.isin(labels, [PHASES.index(p) for p in res.phases])  # the samples of the fit
    if not keep.any():
        return None
    labels = labels[keep]
    s = {k: np.asarray(v[keep], float) for k, v in sig.items()}
    cfg = replace(est.cfg, wind_speeds=np.array([res.wind_speed]), phi_grid=np.array([res.phi]))
    wdir = None if res.wind_dir is None else np.asarray(res.wind_dir, float)
    st = Statistics(cfg, wind_dir=wdir)
    layout, _, act_names = st._layout()
    theta = np.nan_to_num(np.concatenate((res.theta_act, res.theta_aero)))
    names = act_names + AERO_NAMES
    d0 = np.asarray(res.d0, float)
    n = len(labels)
    y = np.zeros((n, 6))
    model = np.zeros((n, 6))
    contrib = np.zeros((n, 6, len(GROUPS)))
    ch = 4096
    for a in range(0, n, ch):
        sc = {k: v[a:a + ch] for k, v in s.items()}
        U = st.fixed_vectors(sc)
        A_raw = st.aero_raw(sc, wdir)
        for r in range(6):
            nact = st.kf[r] - 2
            raw_cols = _aero_raw_cols(r)
            ar = st.rows_aero(A_raw, r)[0]
            eff = []
            for k in _aero_eff_cols(r):
                if k < N_PHI:
                    eff.append(ar[:, raw_cols.index(k)])
                else:  # elevon freestream: d part + d0 times the eta w part, as Statistics._row_gram()
                    sd = (d0[0] + d0[1]) if k == _CE_M else (d0[0] - d0[1])
                    eff.append(ar[:, raw_cols.index(_CE_M_A if k == _CE_M else _CE_N_A)]
                               + (sd * ar[:, raw_cols.index(_E_B)] if cfg.elevon_freestream else 0.))
            X = np.hstack((U[r][:, :nact], np.column_stack(eff) if eff else np.zeros((len(ar), 0))))
            ix = layout[r]
            parts = X * theta[ix][None]
            y[a:a + ch, r] = U[r][:, nact]
            model[a:a + ch, r] = parts.sum(axis=1)
            for j, gi in enumerate(ix):
                contrib[a:a + ch, r, _group(names[gi])] += parts[:, j]
    q = s['q'] / np.maximum(np.linalg.norm(s['q'], axis=1, keepdims=True), 1e-9)
    wind = np.zeros(3) if res.wind is None else np.asarray(res.wind, float)
    vB = quat_rotate_inv(q, s['v'] - wind[None])
    t = s['t'].copy() if 't' in s else np.arange(n) / (est.fs or 1.)
    calm = s.get('calm', np.zeros(n)) > 0.5
    if calm.any() and (~calm).any():  # primer samples (another log): put them just before the flight's
        t[calm] += np.nanmin(t[~calm]) - 5. - np.nanmax(t[calm])
    return dict(t=t, labels=labels.astype(int), y=y, model=model, contrib=contrib, vB=vB, s=s)


def _lowpass(x, t, hz):
    """Zero-phase 2nd order Butterworth (forward-backward), per contiguous segment; numpy only."""
    if len(x) < 8:
        return x
    dt = np.median(np.diff(t))
    w = np.tan(np.pi * hz * dt)
    k = 1. / (1. + np.sqrt(2.) * w + w * w)
    b = np.array([w * w, 2 * w * w, w * w]) * k
    a1, a2 = 2. * (w * w - 1.) * k, (1. - np.sqrt(2.) * w + w * w) * k
    out = np.empty_like(x)
    seg = np.r_[0, np.flatnonzero(np.diff(t) > 5. * dt) + 1, len(t)]

    def run(u):
        o = np.empty_like(u)
        x1 = x2 = u[0]
        y1 = y2 = u[0]
        for i in range(len(u)):
            o[i] = b[0] * u[i] + b[1] * x1 + b[2] * x2 - a1 * y1 - a2 * y2
            x2, x1, y2, y1 = x1, u[i], y1, o[i]
        return o

    for i0, i1 in zip(seg[:-1], seg[1:]):
        out[i0:i1] = run(run(x[i0:i1])[::-1])[::-1]
    return out


def _r2(y, m):
    v = np.var(y)
    return 1. - np.var(y - m) / v if v > 0 else np.nan


def _shade(ax, t, labels):
    cmap = __import__("matplotlib").colormaps["tab10"]
    ch = np.flatnonzero(np.diff(labels) != 0) + 1
    for i0, i1 in zip(np.r_[0, ch], np.r_[ch, len(t)]):
        ax.axvspan(t[i0], t[i1 - 1], color=cmap(labels[i0] % 10), alpha=0.08, lw=0)


def _phase_legend(fig, labels):
    import matplotlib.patches as mp
    cmap = __import__("matplotlib").colormaps["tab10"]
    hs = [mp.Patch(color=cmap(p % 10), alpha=0.3, label=PHASES[p]) for p in np.unique(labels)]
    fig.legend(handles=hs, loc="upper right", ncol=len(hs), fontsize=8)


def save(est, res, out_dir, kind="final", lowpass_hz=2.):
    """Write the plots of the fit `res` (from `est`'s buffer) to out_dir/<kind>_*.png; returns the paths.
    out_dir None: show them in interactive windows instead (blocks until they are closed)."""
    import matplotlib
    if out_dir is not None:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    P = predict(est, res)
    if P is None:
        return []
    if out_dir is not None:
        os.makedirs(out_dir, exist_ok=True)
    t, lab, y, m, C, vB, s = (P[k] for k in ("t", "labels", "y", "model", "contrib", "vB", "s"))
    # time axis: gaps between phases/logs are kept (the samples are in buffer order)
    paths, figs = [], []

    def done(fig, name):
        if out_dir is None:
            fig.canvas.manager.set_window_title(f"aero_id {kind} {name}")
            figs.append(fig)
            return
        p = os.path.join(out_dir, f"{kind}_{name}.png")
        fig.savefig(p, dpi=110)
        plt.close(fig)
        paths.append(p)

    # rows
    fig, axs = plt.subplots(6, 1, figsize=(14, 15), sharex=True)
    for r, ax in enumerate(axs):
        yl, ml = _lowpass(y[:, r], t, lowpass_hz), _lowpass(m[:, r], t, lowpass_hz)
        _shade(ax, t, lab)
        ax.plot(t, y[:, r], ".", ms=1, color="0.6", label="target")
        ax.plot(t, yl, lw=0.8, color="k", label=f"target {lowpass_hz:g} Hz")
        ax.plot(t, m[:, r], lw=0.8, color="C3", label="model")
        ax.set_ylabel(f"{ROWS[r]} [{UNITS[r]}]")
        ax.set_title(f"{ROWS[r]}: R^2 {res.r2[r]:.3f} (fit), {_r2(yl, ml):.3f} (both {lowpass_hz:g} Hz low-passed)",
                     fontsize=9, loc="left")
    axs[0].legend(loc="upper left", fontsize=8, ncol=3)
    axs[-1].set_xlabel("time [s]")
    _phase_legend(fig, lab)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    done(fig, "rows")

    # contributions
    fig, axs = plt.subplots(6, 1, figsize=(14, 15), sharex=True)
    for r, ax in enumerate(axs):
        _shade(ax, t, lab)
        ax.plot(t, _lowpass(y[:, r], t, lowpass_hz), lw=1.2, color="k", label=f"target {lowpass_hz:g} Hz")
        for g in range(len(GROUPS)):
            if np.any(C[:, r, g]):
                ax.plot(t, C[:, r, g], lw=0.7, color=f"C{g}", label=GROUPS[g])
        ax.set_ylabel(f"{ROWS[r]} [{UNITS[r]}]")
        ax.legend(loc="upper left", fontsize=7, ncol=6)
    axs[0].set_title("model per part (each part includes its offset; their sum is the model)", fontsize=9, loc="left")
    axs[-1].set_xlabel("time [s]")
    fig.tight_layout()
    done(fig, "contributions")

    # airspeed, angle of attack, elevons
    V = np.linalg.norm(vB, axis=1)
    alpha = np.degrees(np.arctan2(vB[:, 0], -vB[:, 2]))  # wing normal x, thrust axis z: 0 in forward flight
    fig, axs = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
    for ax in axs:
        _shade(ax, t, lab)
    axs[0].plot(t, np.linalg.norm(s['v'], axis=1), lw=0.8, label="ground speed")
    axs[0].plot(t, V, lw=0.8, label="airspeed")
    axs[0].set_ylabel("[m/s]")
    axs[0].set_title(f"wind {res.wind_speed:.2f} m/s ({res.wind_source}), phi {res.phi:.3f}", fontsize=9, loc="left")
    for i, c in enumerate("uvw"):
        axs[1].plot(t, vB[:, i], lw=0.8, label=f"airspeed {c} (body)")
    axs[1].set_ylabel("[m/s]")
    axs[2].plot(t, np.where(V > 3., alpha, np.nan), lw=0.8, label="angle of attack (airspeed > 3 m/s)")
    axs[2].set_ylabel("[deg]")
    for i in range(2):
        axs[3].plot(t, np.degrees(s['d'][:, i]), lw=0.8, color=f"C{i}", label=f"elevon {i}")
        axs[3].axhline(np.degrees(res.d0[i]), color=f"C{i}", ls="--", lw=1., label=f"d0_{i} {np.degrees(res.d0[i]):+.1f} deg")
    axs[3].set_ylabel("[deg]")
    axs[3].set_title(f"d0 {res.d0_source}", fontsize=9, loc="left")
    for ax in axs:
        ax.legend(loc="upper left", fontsize=8, ncol=4)
    axs[-1].set_xlabel("time [s]")
    _phase_legend(fig, lab)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    done(fig, "airspeed")

    # residuals against airspeed
    fig, axs = plt.subplots(2, 3, figsize=(14, 8))
    edges = np.arange(0., max(np.nanmax(V), 1.) + 1., 1.)
    k = np.clip(np.digitize(V, edges) - 1, 0, len(edges) - 2)
    for r, ax in enumerate(axs.ravel()):
        e = y[:, r] - m[:, r]
        ax.plot(V, e, ".", ms=1, color="0.7")
        mid, mu, sd = [], [], []
        for i in range(len(edges) - 1):
            sel = k == i
            if sel.sum() > 20:
                mid.append(edges[i] + 0.5)
                mu.append(e[sel].mean())
                sd.append(e[sel].std())
        mid, mu, sd = map(np.array, (mid, mu, sd))
        if len(mid):
            ax.errorbar(mid, mu, sd, color="C3", lw=1, capsize=2)
        ax.axhline(0, color="k", lw=0.5)
        ax.set_title(f"{ROWS[r]} residual [{UNITS[r]}]", fontsize=9)
        ax.set_xlabel("airspeed [m/s]")
    fig.tight_layout()
    done(fig, "residuals")

    # cost grid
    cg = np.asarray(res.cost_grid, float)
    if cg.size > 1:
        fig, ax = plt.subplots(figsize=(7, 5))
        Vw, ph = np.asarray(res.grid_Vw, float), np.asarray(res.grid_phi, float)
        if cg.shape[0] > 1 and cg.shape[1] > 1:
            cs = ax.contourf(Vw, ph, cg.T, levels=20)
            fig.colorbar(cs, ax=ax, label="cost per sample")
            ax.set_ylabel("phi")
            ax.plot(res.wind_speed, res.phi, "r+", ms=12, mew=2)
        else:
            x = Vw if cg.shape[0] > 1 else ph
            ax.plot(x, cg.ravel(), ".-")
            ax.set_ylabel("cost per sample")
        ax.set_xlabel("wind speed [m/s]" if cg.shape[0] > 1 else "phi")
        ax.set_title("coarse grid", fontsize=9)
        fig.tight_layout()
        done(fig, "cost")
    if figs:
        # the time axes of all windows zoom and pan together (one axis per figure; within a figure they share x)
        tax = [f.axes[0] for f in figs if any(ax.get_xlabel() == "time [s]" for ax in f.axes)]
        busy = [False]

        def follow(ax):
            if busy[0]:
                return
            busy[0] = True
            for o in tax:
                if o is not ax:
                    o.set_xlim(ax.get_xlim())
                    o.figure.canvas.draw_idle()
            busy[0] = False

        for ax in tax:
            ax.callbacks.connect("xlim_changed", follow)
        plt.show()
    return paths

"""Causal 2nd order Butterworth low-pass and backward-difference derivative, sample by sample.

As indiflight_log_tools.signal_tools.Signal.filter('lowpass', 2, fc) followed by .dot(), except for the
time step: the filter state starts at steady state for the first sample (sosfilt_zi), the derivative is
the difference of consecutive filtered samples over the nominal time step 1/fs (the second derivative is
the same difference of the first). Each channel has its own cutoff.

Nominal, not the logged time step: the filter coefficients are for fs and treat the samples as evenly
spaced, but the blackbox rows are not (DarkO 2, 2026-12-03: median 4.48 ms, 3 % of the steps about 1.2 ms).
Dividing by such a short step made one-sample spikes of 4x in the rates and up to 16x in the servo
acceleration, in the regressors and in the target (I Odot) alike.

Optionally, channels first go through the firmware's PT2 (common/filter.c, pt2FilterGain): the
accelerometer is logged as accSmooth, already PT2-filtered onboard at acc_lpf_hz, so the other
channels get the same PT2 here. A discrete PT1 y += k (x - y) with k = dT / (RC + dT) delays slow
signals by RC at any dT, so this matches the onboard lag although the log rate is lower.
"""

import numpy as np


def butter2_lowpass(fc, fs):
    """(b0, b1, b2, a1, a2) of scipy.signal.butter(2, fc, fs=fs) (bilinear, prewarped)."""
    K = np.tan(np.pi * fc / fs)
    norm = 1. / (1. + np.sqrt(2.) * K + K * K)
    b0 = K * K * norm
    return b0, 2. * b0, b0, 2. * (K * K - 1.) * norm, (1. - np.sqrt(2.) * K + K * K) * norm


def pt2_gain(fc, fs):
    """k of the firmware's pt2FilterGain(fc, 1/fs); 1 (pass through) for fc <= 0."""
    if fc <= 0:
        return 1.
    rc = np.sqrt(2. ** 0.5 - 1.) / (2. * np.pi * fc)  # 1 / (2 pi fc * orderCutoffCorrection)
    return (1. / fs) / (rc + 1. / fs)


class FilterBank:
    def __init__(self, cutoffs_hz, fs, pt2_hz=None):
        """cutoffs_hz: Butterworth cutoff per channel; pt2_hz: firmware PT2 per channel before it (0: none)."""
        c = np.array([butter2_lowpass(fc, fs) for fc in cutoffs_hz]).T
        self.b0, self.b1, self.b2, self.a1, self.a2 = c
        self.n = len(cutoffs_hz)
        self.g = np.array([pt2_gain(f, fs) for f in (pt2_hz if pt2_hz is not None else [0.] * self.n)])
        self.fs = fs
        self.z1 = self.z2 = self.p1 = self.p2 = self.y_prev = self.t_prev = self.yd_prev = None

    def reset(self):
        self.z1 = None

    def run(self, t, x, second=False):
        """x (N, n) -> (y, ydot), or (y, ydot, yddot) with second=True, all (N, n).
        The derivatives of the first sample after a reset are 0."""
        N = len(t)
        y = np.empty((N, self.n))
        ydot = np.empty((N, self.n))
        yddot = np.empty((N, self.n))
        b0, b1, b2, a1, a2, g = self.b0, self.b1, self.b2, self.a1, self.a2, self.g
        z1, z2, p1, p2 = self.z1, self.z2, self.p1, self.p2
        yp, tp, ydp = self.y_prev, self.t_prev, self.yd_prev
        for k in range(N):
            xk = x[k]
            if z1 is None:  # steady state for xk
                p1 = p2 = xk
            p1 = p1 + g * (xk - p1)  # firmware PT2 (g = 1: pass through)
            p2 = p2 + g * (p1 - p2)
            xk = p2
            if z1 is None:
                z2 = (b2 - a2) * xk
                z1 = (b1 - a1) * xk + z2
                yp, tp, ydp = xk, None, 0. * xk
            yk = b0 * xk + z1
            z1 = b1 * xk - a1 * yk + z2
            z2 = b2 * xk - a2 * yk
            y[k] = yk
            if tp is None or t[k] <= tp:
                ydk = 0. * xk
                yddot[k] = 0.
            else:
                ydk = (yk - yp) * self.fs
                yddot[k] = (ydk - ydp) * self.fs
            ydot[k] = ydk
            yp, tp, ydp = yk, t[k], ydk
        self.z1, self.z2, self.p1, self.p2 = z1, z2, p1, p2
        self.y_prev, self.t_prev, self.yd_prev = yp, tp, ydp
        return (y, ydot, yddot) if second else (y, ydot)

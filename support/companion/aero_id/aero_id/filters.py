"""Causal 2nd order Butterworth low-pass and backward-difference derivative, sample by sample.

Same as indiflight_log_tools.signal_tools.Signal.filter('lowpass', 2, fc) followed by .dot():
the filter state starts at steady state for the first sample (sosfilt_zi), the derivative is
the difference of consecutive filtered samples over their time step (the second derivative is
the same difference of the first). Each channel has its own cutoff, so several banks (e.g.
actuation and aero of the two-stage fit) run in one loop.
"""

import numpy as np


def butter2_lowpass(fc, fs):
    """(b0, b1, b2, a1, a2) of scipy.signal.butter(2, fc, fs=fs) (bilinear, prewarped)."""
    K = np.tan(np.pi * fc / fs)
    norm = 1. / (1. + np.sqrt(2.) * K + K * K)
    b0 = K * K * norm
    return b0, 2. * b0, b0, 2. * (K * K - 1.) * norm, (1. - np.sqrt(2.) * K + K * K) * norm


class FilterBank:
    def __init__(self, cutoffs_hz, fs):
        c = np.array([butter2_lowpass(fc, fs) for fc in cutoffs_hz]).T
        self.b0, self.b1, self.b2, self.a1, self.a2 = c
        self.n = len(cutoffs_hz)
        self.fs = fs
        self.z1 = self.z2 = self.y_prev = self.t_prev = self.yd_prev = None

    def reset(self):
        self.z1 = None

    def run(self, t, x, second=False):
        """x (N, n) -> (y, ydot), or (y, ydot, yddot) with second=True, all (N, n).
        The derivatives of the first sample after a reset are 0."""
        N = len(t)
        y = np.empty((N, self.n))
        ydot = np.empty((N, self.n))
        yddot = np.empty((N, self.n))
        b0, b1, b2, a1, a2 = self.b0, self.b1, self.b2, self.a1, self.a2
        z1, z2, yp, tp, ydp = self.z1, self.z2, self.y_prev, self.t_prev, self.yd_prev
        for k in range(N):
            xk = x[k]
            if z1 is None:  # steady state for xk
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
                ydk = (yk - yp) / (t[k] - tp)
                yddot[k] = (ydk - ydp) / (t[k] - tp)
            ydot[k] = ydk
            yp, tp, ydp = yk, t[k], ydk
        self.z1, self.z2, self.y_prev, self.t_prev, self.yd_prev = z1, z2, yp, tp, ydp
        return (y, ydot, yddot) if second else (y, ydot)

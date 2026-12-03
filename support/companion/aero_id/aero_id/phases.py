"""Flight phases from the fc_phase and tt_active log fields, and the trigger for the final fit.

fc_phase (blackbox.c, blackboxFcPhase()):
  bits 0-2 throwState + 1, 3-5 learningQueryState + 1, 6-8 catapultState + 1,
  9 ARMED, 10 POSITION_MODE, 11 WAYPOINT_MODE, 12 LEARNER_MODE, 13 throwHoldsIdle()

Phases, in the order of a flight of support/simulation/windWaypointCampaign.py:
  launch     armed (after the throw) until the learner query starts probing
  probing    learner query DELAY/ACTIVE (the prober drives the actuators)
  recovery   after the probing until spin mode starts
  spin       trajectory tracker spin mode (tt_active): keyboard 9 or the TRAJECTORY switch sequence. The
             TRAJECTORY flag is not logged; the sequence starts 0.5 s after the switch, so passing through it
             (3-way selector OFF / TRAJECTORY / WAYPOINT) shows nowhere
  waypoints  WAYPOINT_MODE (the back and forth plan)
  other      anything after the first spin/waypoints that is none of these (hover in between, after)
Without a learner query, everything before the spin is 'launch'.

Without a throw (throw state IDLE, e.g. a ground takeoff flown by hand), samples less than
min_height above the height at arming are left out: on the ground the accelerometer measures the
ground reaction, not the model. The height at arming is pos[2] of the first armed sample of the
stream, if the craft is at rest there (speed below 0.3 m/s; the blackbox log starts at arming). If
the stream starts while the craft moves (late start), or without pos[2], nothing is left out.
"""

import numpy as np

PHASES = ("launch", "probing", "recovery", "spin", "waypoints", "other")
EXCLUDED = -1

THROW_THROWN = 4 + 1  # THROW_STATE_THROWN + 1
# the prober runs in LEARNING_QUERY_DELAY and _ACTIVE alike (learner.c, runLearningQueryStateMachine())
QUERY_PROBING = (1 + 1, 2 + 1)

ARMED_BIT = 1 << 9
WAYPOINT_BIT = 1 << 11
IDLE_HOLD_BIT = 1 << 13


def decode(fc_phase):
    p = int(fc_phase)
    return dict(throw=(p & 7) - 1, query=((p >> 3) & 7) - 1, catapult=((p >> 6) & 7) - 1,
                armed=bool(p & ARMED_BIT), position=bool(p & (1 << 10)), waypoint=bool(p & WAYPOINT_BIT),
                learner=bool(p & (1 << 12)), idle_hold=bool(p & IDLE_HOLD_BIT))


def parse_phase_list(text):
    names = [s.strip() for s in text.split(",") if s.strip()]
    if names == ["all"]:
        return set(PHASES)
    bad = [n for n in names if n not in PHASES]
    if bad:
        raise ValueError(f"unknown phases {bad}, choose from {PHASES} or 'all'")
    return set(names)


class PhaseTracker:
    """Labels samples with a phase index (into PHASES) or EXCLUDED, and finds the moment for the final fit.

    The final fit is due at the falling edge of WAYPOINT_MODE while armed: the plan is finished (the
    firmware switches the mode off and holds the last waypoint in position mode, pos_ctl.c
    updateWaypointMode()), or the pilot switched it off earlier (position mode arrests the motion).
    The samples after it are 'other' and not used by default, so nothing is gained by waiting.
    """

    def __init__(self, min_height=0.3):
        self.min_height = min_height
        self.reset()

    def reset(self):
        self.seen_probe = False
        self.seen_late = False  # spin or waypoints seen
        self.prev_wp = False
        self.has_fc_phase = None
        self.z_arm = None  # pos[2] (NED, m) at arming, for the ground check; NaN: no check this arming

    def label(self, t, fc_phase, tt_active, motor, speed, z=None):
        """Vectorised over a batch, but sequential in its state. Returns (labels (N,), trigger index or None).

        z: pos[2] (NED, m) or None/NaN, for the ground check of flights without a throw."""
        n = len(t)
        if z is None:
            z = np.full(n, np.nan)
        labels = np.full(n, EXCLUDED, dtype=int)
        trigger = None
        for k in range(n):
            p = int(fc_phase[k])
            armed = bool(p & ARMED_BIT) if self.has_fc_phase else bool(motor[k] > 0.)
            if not armed:
                self.prev_wp = False
                self.z_arm = None
                continue
            if self.z_arm is None:  # first armed sample: on the ground only if at rest
                self.z_arm = float(z[k]) if np.isfinite(z[k]) and speed[k] < 0.3 else np.nan
            throw = (p & 7)
            held = bool(p & IDLE_HOLD_BIT) or (0 < throw < THROW_THROWN)
            wp = bool(p & WAYPOINT_BIT)
            if self.prev_wp and not wp and trigger is None:
                trigger = k  # WAYPOINT_MODE ended: plan finished or switched off
            self.prev_wp = wp
            if held or not (motor[k] > 0.):
                continue
            # no throw (state IDLE, or no fc_phase): on the ground until min_height above the arming point
            if throw == 0 and self.min_height > 0 and np.isfinite(self.z_arm) and np.isfinite(z[k]) \
                    and self.z_arm - z[k] < self.min_height:
                continue
            query = (p >> 3) & 7
            if query in QUERY_PROBING:
                ph = 1
                self.seen_probe = True
            elif wp:
                ph = 4
                self.seen_late = True
            elif tt_active[k]:
                ph = 3
                self.seen_late = True
            elif not self.seen_late:
                ph = 2 if self.seen_probe else 0
            else:
                ph = 5
            labels[k] = ph
        return labels, trigger

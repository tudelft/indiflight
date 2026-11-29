"""Flight phases from the fc_phase and tt_active log fields, and the trigger for the final fit.

fc_phase (blackbox.c, blackboxFcPhase()):
  bits 0-2 throwState + 1, 3-5 learningQueryState + 1, 6-8 catapultState + 1,
  9 ARMED, 10 POSITION_MODE, 11 WAYPOINT_MODE, 12 LEARNER_MODE, 13 throwHoldsIdle()

Phases, in the order of a flight of support/simulation/windWaypointCampaign.py:
  launch     armed (after the throw) until the learner query starts probing
  probing    learner query DELAY/ACTIVE (the prober drives the actuators)
  recovery   after the probing until spin mode starts
  spin       trajectory tracker spin mode (tt_active)
  waypoints  WAYPOINT_MODE (the back and forth plan)
  other      anything after the first spin/waypoints that is none of these (hover in between, after)
Without a learner query, everything before the spin is 'launch'.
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

    The final fit is due when WAYPOINT_MODE went off after it was on (plan finished, or switched off),
    and the craft then hovered (speed and rate below thresholds) for hover_time seconds.
    """

    def __init__(self, hover_speed=0.5, hover_rate=0.5, hover_time=1.0):
        self.hover_speed = hover_speed
        self.hover_rate = hover_rate
        self.hover_time = hover_time
        self.reset()

    def reset(self):
        self.seen_probe = False
        self.seen_late = False  # spin or waypoints seen
        self.prev_wp = False
        self.wp_ended = False
        self.hover_since = None
        self.has_fc_phase = None

    def label(self, t, fc_phase, tt_active, motor, speed, rate):
        """Vectorised over a batch, but sequential in its state. Returns (labels (N,), trigger index or None)."""
        n = len(t)
        labels = np.full(n, EXCLUDED, dtype=int)
        trigger = None
        for k in range(n):
            p = int(fc_phase[k])
            armed = bool(p & ARMED_BIT) if self.has_fc_phase else bool(motor[k] > 0.)
            if not armed:
                if self.wp_ended and trigger is None:
                    trigger = k  # disarmed before the hover was detected: fit anyway
                self.wp_ended = False
                self.hover_since = None
                self.prev_wp = False
                continue
            throw = (p & 7)
            held = bool(p & IDLE_HOLD_BIT) or (0 < throw < THROW_THROWN)
            wp = bool(p & WAYPOINT_BIT)
            if self.prev_wp and not wp:
                self.wp_ended = True
                self.hover_since = None
            self.prev_wp = wp
            if self.wp_ended:
                if speed[k] < self.hover_speed and rate[k] < self.hover_rate:
                    if self.hover_since is None:
                        self.hover_since = t[k]
                    elif t[k] - self.hover_since >= self.hover_time and trigger is None:
                        trigger = k
                        self.wp_ended = False
                else:
                    self.hover_since = None
            if held or not (motor[k] > 0.):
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

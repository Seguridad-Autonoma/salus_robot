"""Pure GNSS acquisition and discrepancy policy; timestamps are supplied by caller.

The policy does not infer that publication implies EKF fusion.  A caller must
validate sensor quality and provide temporally compatible EKF predictions.
"""
from dataclasses import dataclass
from enum import Enum
import math

from .gnss_recapture_policy import angle_delta, good_fix


# Residual against the EKF prediction, never distance between successive fixes.
POSITION_REJECTION_M = 1.0


class State(str, Enum):
    WAIT_POSITION = 'WAIT_POSITION'
    WAIT_HEADING = 'WAIT_HEADING'
    ALIGNING = 'ALIGNING'
    TRACKING = 'TRACKING'
    DEGRADED = 'DEGRADED'
    RECOVERING = 'RECOVERING'
    FAULT = 'FAULT'


@dataclass(frozen=True)
class Decision:
    value: object
    reason: str
    state: State

    @property
    def accepted(self):
        return self.value is not None


class GnssInitializationPolicy:
    """Acquisition, conservative tracking and explicitly authorized recovery.

    Quality and age of the underlying fix and RTK must be checked by the
    adapter at the time of each measurement. Max GNSS speed is a conservative
    physical bound, not an estimate of the vehicle's current velocity.
    """
    def __init__(self, *, max_speed_mps=5.0, continuity_slack_m=0.3):
        if not (math.isfinite(max_speed_mps) and max_speed_mps > 0
                and math.isfinite(continuity_slack_m) and continuity_slack_m >= 0):
            raise ValueError('invalid continuity bounds')
        self.max_speed_mps = max_speed_mps
        self.continuity_slack_m = continuity_slack_m
        self.reset()

    def reset(self):
        self.state = State.WAIT_POSITION
        self.position_established = False
        self.heading_established = False
        self.good_positions = 0
        self._reset_alignment()
        self.last_position_stamp = None
        self.last_heading_stamp = None
        self.last_reverse_stamp = None
        self.last_accepted_heading = None
        self.route_heading_count = 0
        self.last_fix = None
        self.coherent_count = 0
        self.heading_rejections = 0
        self.discrepancy_count = 0
        self.stationary_count = 0
        self.last_position_error = None
        self.last_heading_error = None
        self.last_reason = 'initializing'
        self.fault_reason = None
        self.relocalizing = False
        self.acquisition_started = None
        self.acquisition_finished = None
        self.accepted_positions = self.rejected_positions = 0
        self.accepted_headings = self.rejected_headings = 0

    def _reset_alignment(self):
        self.alignment_count = 0
        self._pending_position = None
        self._pending_heading = None
        self._last_pair_stamp = 0.0

    def _discard_unpaired_position(self, stamp):
        # A complete 1 Hz pair can be older than the 0.6 s matching window.
        # Break the streak only when a position actually missed its course.
        if (self._pending_position is not None and self.last_accepted_heading is not None
                and stamp - self.last_accepted_heading > 0.6):
            self.alignment_count = 0
        self._pending_position = None

    def _try_alignment(self):
        """Consume each eligible position and course once, whichever arrived last."""
        position, heading = self._pending_position, self._pending_heading
        if position is None or heading is None:
            return
        if position - heading > 0.6:
            self.alignment_count = 0
            self._pending_heading = None
            return
        if heading - position > 0.15:
            self._discard_unpaired_position(heading)
            return
        self.state = State.ALIGNING
        if self.last_position_error > 0.5 or self.last_heading_error > math.radians(5):
            # A newer observation can still receive its own counterpart.
            if position <= heading:
                self._pending_position = None
            if heading <= position:
                self._pending_heading = None
            return
        self._pending_position = self._pending_heading = None
        # Do not reuse either GNSS epoch through the timestamp tolerance.
        self._last_pair_stamp = max(position, heading)
        self.alignment_count += 1
        if self.alignment_count >= 3:
            self.heading_established = True
            self.state = State.TRACKING
            self.relocalizing = False
            self.acquisition_finished = self._last_pair_stamp

    def lose_heading_confirmation(self):
        """Require new course evidence for admission after sensor interruption."""
        self.route_heading_count = 0
        self._reset_alignment()

    def observe_reverse(self, stamp):
        """Discard pending course samples but retain a confirmed chassis heading."""
        if not math.isfinite(stamp) or stamp <= 0:
            return
        self.last_reverse_stamp = max(stamp, self.last_reverse_stamp or 0.)
        self._reset_alignment()

    def route_ready(self, now):
        """Admission only. A bend or stop must not cancel an ongoing route."""
        return (self.state == State.TRACKING and self.heading_established
                and self.position_established and self.route_heading_count >= 3
                and self.last_accepted_heading is not None
                and self.last_accepted_heading <= now
                and self.last_position_stamp is not None
                and 0 <= now - self.last_position_stamp <= 1.)

    def fault(self, reason):
        if self.state != State.FAULT:
            self.fault_reason = reason
        self.state = State.FAULT
        self.relocalizing = False
        self.last_reason = self.fault_reason

    def check_standstill(self, stationary):
        if not stationary:
            self.stationary_count = 0
            if self.relocalizing and not self.position_established:
                self.fault('relocalization_standstill_lost')

    def _result(self, kind, value, reason):
        if self.state == State.FAULT:
            value, reason = None, self.fault_reason

        self.last_reason = reason
        name = ('accepted_' if value is not None else 'rejected_') + kind
        setattr(self, name, getattr(self, name) + 1)
        return Decision(value, reason, self.state)

    def reject_input(self, kind, reason):
        if kind not in ('positions', 'headings'):
            raise ValueError('unknown measurement kind')
        return self._result(kind, None, reason)

    def observe_health(self, now, *, stationary, quality, estimate_fresh, awaiting_renewal=False):
        """Apply watchdogs even when no new sensor message arrives."""
        self.check_standstill(stationary)
        if self.heading_established and not estimate_fresh:
            self.fault('estimate_timeout')
        if self.state in (State.TRACKING, State.RECOVERING) or self.relocalizing:
            position_current = self.last_position_stamp is not None and now-self.last_position_stamp <= 1.
            if not quality and awaiting_renewal and position_current and not self.relocalizing:
                # Withdraw trust immediately. Retain only historical consistency
                # until the next report proves continuity or resets the series.
                self.state = State.DEGRADED
                self.lose_heading_confirmation()
                self.last_reason = 'awaiting_float_renewal'
            elif not quality or not position_current:
                self.invalidate('gnss_or_rtk_timeout')

    def invalidate(self, reason='invalid_quality'):
        if self.relocalizing and not self.position_established:
            self.fault('relocalization_quality_lost')
        self.good_positions = 0
        self._reset_alignment()
        self.route_heading_count = 0
        self.coherent_count = 0
        self.heading_rejections = 0
        self.discrepancy_count = 0
        self.stationary_count = 0
        self.last_fix = None
        if self.state in (State.TRACKING, State.RECOVERING, State.DEGRADED):
            self.state = State.DEGRADED
        self.last_reason = self.fault_reason or reason

    def _record_fix(self, stamp, x, y):
        if self.last_fix is None:
            self.coherent_count = 1
        else:
            prev_t, prev_x, prev_y = self.last_fix
            dt = stamp - prev_t
            if (0 < dt <= 1.0 and math.hypot(x-prev_x, y-prev_y)
                    <= self.max_speed_mps * dt + self.continuity_slack_m):
                self.coherent_count += 1
            else:
                self.coherent_count = 1
        self.last_fix = (stamp, x, y)

    def position(self, stamp, x, y, predicted, variance_x, variance_y, *, quality=True,
                 stationary=False, provisional=False):
        if not math.isfinite(stamp) or stamp <= 0:
            return self._result('positions', None, 'invalid_timestamp')
        if self.last_position_stamp is not None and stamp <= self.last_position_stamp:
            return self._result('positions', None, 'non_monotonic_timestamp')
        if self.acquisition_started is None:
            self.acquisition_started = stamp
        if self.last_position_stamp is not None and stamp - self.last_position_stamp > 1.0:
            self.invalidate('position_timeout')
        self.last_position_stamp = stamp
        if not quality or not good_fix(variance_x, variance_y) or not all(map(math.isfinite, (x, y))):
            self.invalidate()
            return self._result('positions', None, 'invalid_quality')
        if provisional and (self.state != State.DEGRADED or not self.heading_established
                            or self.relocalizing):
            self.invalidate()
            return self._result('positions', None, 'invalid_quality')
        self.check_standstill(stationary)
        self._record_fix(stamp, x, y)
        if self.coherent_count == 1:
            self.good_positions = 0
            self._reset_alignment()
            if self.relocalizing and not self.position_established:
                self.fault('relocalization_discontinuity')
        self.stationary_count = min(self.coherent_count, self.stationary_count + 1) if stationary else 0
        if predicted is None or len(predicted) != 2 or not all(map(math.isfinite, predicted)):
            if provisional:
                self.invalidate('estimate_unavailable')
            self._reset_alignment()
            if self.state in (State.TRACKING, State.RECOVERING):
                self.state = State.DEGRADED
            return self._result('positions', None, 'estimate_unavailable')
        px, py = predicted
        error = math.hypot(x-px, y-py)
        self.last_position_error = error
        if error > 0.5:
            self.alignment_count = 0
        self.good_positions = min(3, self.good_positions + 1)
        if self.state == State.FAULT and not self.relocalizing:
            return self._result('positions', None, 'persistent_discrepancy')

        if self.state in (State.TRACKING, State.RECOVERING, State.DEGRADED):
            if error >= POSITION_REJECTION_M:
                self.good_positions = 0
                self.discrepancy_count = min(self.coherent_count, self.discrepancy_count + 1)
                if self.discrepancy_count >= 10:
                    self.fault('persistent_discrepancy')
                else:
                    self.state = State.RECOVERING
                return self._result('positions', None, 'persistent_discrepancy' if self.state == State.FAULT else 'position_discrepancy')
            self.discrepancy_count = 0
            if provisional:
                return self._result('positions', None, 'collecting_float_evidence')
            if self.good_positions < 3:
                return self._result('positions', None, 'waiting_for_valid_positions')
            self.state = State.RECOVERING if self.state != State.TRACKING or error > 0.5 else State.TRACKING
            if self.state == State.RECOVERING and error > 0.2:
                scale = 0.2 / error
                return self._result('positions', (px + scale*(x-px), py + scale*(y-py)), 'limited_recovery')
            self.state = State.TRACKING
            return self._result('positions', (x, y), 'accepted')

        if self.good_positions < 3:
            return self._result('positions', None, 'waiting_for_valid_positions')
        if not self.position_established and error <= 0.5:
            self.position_established = True
        if self.position_established and self.state == State.WAIT_POSITION:
            self.state = State.WAIT_HEADING
        if self.position_established and stamp > self._last_pair_stamp:
            self._discard_unpaired_position(stamp)
            self._pending_position = stamp
            self._try_alignment()
        return self._result('positions', (x, y), 'accepted_acquisition')

    def heading(self, stamp, measured, predicted, *, quality=True):
        if not math.isfinite(stamp) or stamp <= 0:
            return self._result('headings', None, 'invalid_timestamp')
        if self.state in (State.RECOVERING, State.DEGRADED):
            return self._result('headings', None, 'position_not_trusted')
        if self.last_reverse_stamp is not None and stamp <= self.last_reverse_stamp:
            return self._result('headings', None, 'pre_reverse_heading')
        if self.last_heading_stamp is not None and stamp <= self.last_heading_stamp:
            return self._result('headings', None, 'non_monotonic_timestamp')
        if self.last_heading_stamp is not None and stamp - self.last_heading_stamp > 1.0:
            self.heading_rejections = 0
            self.alignment_count = 0
        self.last_heading_stamp = stamp
        if not quality or not math.isfinite(measured):
            self.heading_rejections = 0
            self._reset_alignment()
            return self._result('headings', None, 'invalid_quality')
        if predicted is None or not math.isfinite(predicted):
            self.heading_rejections = 0
            self._reset_alignment()
            return self._result('headings', None, 'estimate_unavailable')
        self.last_heading_error = abs(angle_delta(measured, predicted))
        if self.state == State.FAULT and not self.relocalizing:
            return self._result('headings', None, 'persistent_discrepancy')
        if self.state in (State.TRACKING, State.RECOVERING, State.DEGRADED):
            if self.last_heading_error > math.radians(15):
                self.route_heading_count = 0
                self.heading_rejections += 1
                if self.heading_rejections >= 10:
                    self.fault('persistent_heading_discrepancy')
                return self._result('headings', None, 'heading_discrepancy')
            self.heading_rejections = 0
            measured = predicted + max(-math.radians(5), min(math.radians(5), angle_delta(measured, predicted)))
        else:
            if self.last_heading_error > math.radians(5):
                self.alignment_count = 0
            if stamp > self._last_pair_stamp:
                self._pending_heading = stamp
                self._try_alignment()
        self.last_accepted_heading = stamp
        if self.last_heading_error <= math.radians(5):
            self.route_heading_count = min(3, self.route_heading_count + 1)
        else:
            self.route_heading_count = 0
        return self._result('headings', angle_delta(measured, 0.0), 'accepted')

    def authorize_relocalization(self, *, now, stationary, quality):
        """Start re-alignment only after a stopped, fresh, coherent observation run."""
        if (self.state != State.FAULT or not stationary or not quality
                or self.last_fix is None or not 0 <= now-self.last_fix[0] <= 0.6
                or self.stationary_count < 10):
            return False
        self.position_established = False
        self.heading_established = False
        self.route_heading_count = 0
        self._reset_alignment()
        self.good_positions = 0
        self.state = State.WAIT_POSITION
        self.fault_reason = None
        self.heading_rejections = self.discrepancy_count = 0
        self.relocalizing = True
        return True

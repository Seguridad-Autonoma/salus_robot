"""Evaluation adapter for FLOAT positions. No publishers, launch or route authority."""
from copy import deepcopy
import math

from salus_interfaces.msg import GnssRtkStatus

from .float_position import FloatPosition, Sample, WheelTrace
from .gnss_initialization_policy import State
from .gnss_recapture_guard import stamp_s, yaw
from .gnss_recapture_policy import good_fix


def weak_position(message, decision):
    """Construct an XY-only measurement without retaining cross-correlations."""
    if not decision.accepted:
        return None
    out = deepcopy(message)
    out.pose.covariance = [0.] * 36
    out.pose.covariance[0] = out.pose.covariance[7] = decision.variance
    for i in (14, 21, 28, 35):
        out.pose.covariance[i] = 1e6
    return out


class FloatShadow:
    def __init__(self):
        self.trust = FloatPosition()
        self.local = None
        self.trace = WheelTrace()

    def drive(self, guard, message):
        stamp = message.stamp.sec+message.stamp.nanosec/1e9
        now = guard.now()
        if (not message.fresh or not message.speed_valid or message.reverse_requested
                or not guard.fresh(stamp, now, .3) or guard.imu_stamp is None
                or not guard.fresh(guard.imu_stamp, now, .3)):
            self.trace = WheelTrace()
            return
        self.trace.advance(stamp, message.speed_mps_measured, guard.yaw_rate)

    def evaluate(self, guard, message, *, fixed_accepted):
        """Run after strict on_position, using the unassisted EKF as reference."""
        now, stamp = guard.now(), stamp_s(message)
        rtk, fix = guard.rtk, guard.fix
        if (not isinstance(rtk, GnssRtkStatus) or guard.mode != 'active'
                or guard.pause_latched or guard.relocalization_in_progress
                or guard.policy.state == State.FAULT or guard.reverse_coasting):
            return self.trust.reject('invalid_context', revoke=True)
        d = guard.drive
        if rtk.fix_quality == rtk.RTK_FIXED:
            if (fixed_accepted and guard.policy.route_ready(now) and guard.quality(stamp, now)
                    and guard.policy.last_position_error <= .2 and guard.prediction(stamp, now)
                    and d is not None and d.fresh and d.speed_valid and not d.reverse_requested
                    and guard.fresh(d.stamp.sec+d.stamp.nanosec/1e9, now, .3)):
                p = message.pose.pose.position
                self.trace.start(stamp, (p.x, p.y), yaw(guard.estimate.pose.pose.orientation),
                                 d.speed_mps_measured)
                self.trust.fixed(stamp, rtk.source_id, rtk.received_count, rtk.crc_error_count)
                return self.trust.reject('strict_fixed')
            return self.trust.reject('unconfirmed_fixed', revoke=True)
        if rtk.fix_quality != rtk.RTK_FLOAT:
            return self.trust.reject('lost_source', revoke=True)
        pose = guard.prediction(stamp, now)
        if (pose is None or abs(stamp_s(guard.estimate)-stamp) > .12
                or fix is None or not guard.fresh(stamp_s(fix), now, .6)
                or abs(stamp_s(fix)-stamp) > .1 or fix.status.status < 0
                or not -90 <= fix.latitude <= 90 or not -180 <= fix.longitude <= 180
                or not good_fix(fix.position_covariance[0], fix.position_covariance[4])
                or message.header.frame_id != 'map'):
            return self.trust.reject('unmatched_position')
        local = self.local
        valid = (d is not None and d.fresh and d.speed_valid and not d.reverse_requested
                 and guard.fresh(d.stamp.sec+d.stamp.nanosec/1e9, now, .5)
                 and guard.imu_stamp is not None and guard.fresh(guard.imu_stamp, now, .5)
                 and local is not None and guard.fresh(stamp_s(local), now, .3)
                 and local.header.frame_id == 'odom' and local.child_frame_id == 'base_footprint'
                 and 0 <= d.speed_mps_measured <= 2.
                 and abs(local.twist.twist.linear.x-d.speed_mps_measured) <= .25
                 and abs(guard.yaw_rate) <= .1
                 and abs(local.twist.twist.angular.z-guard.yaw_rate) <= .08)
        # Compensate only the small time difference to the strict prediction.
        dt = stamp-stamp_s(guard.estimate)
        angle = yaw(pose.orientation)
        velocity = guard.estimate.twist.twist.linear
        dx = dt*(velocity.x*math.cos(angle)-velocity.y*math.sin(angle))
        dy = dt*(velocity.x*math.sin(angle)+velocity.y*math.cos(angle))
        p, c = message.pose.pose.position, message.pose.covariance
        sample = Sample(
            stamp=stamp, now=now, status_stamp=stamp_s(rtk), source=rtk.source_id,
            count=rtk.received_count, crc=rtk.crc_error_count, correction_age=rtk.correction_age_s,
            receiving=(rtk.corrections_fresh and rtk.acquisition_state == rtk.ACQUISITION_RECEIVING
                       and rtk.delivery_state == rtk.DELIVERY_DELIVERING),
            position=(p.x, p.y), reference=(pose.position.x+dx, pose.position.y+dy),
            variance=(c[0], c[7]), motion_valid=valid)
        return self.trust.with_trace(sample, self.trace)

"""First clearance retry is limited to the consolidated simulation."""
import pytest

from salus_navigation.route_recovery import (
    BlockedRecoveryPolicy, RecoveryAction, RecoveryObservation, RecoveryState,
)

CLEARANCE = "candidate_invalid:clearance_degraded"


def terminal(now, reason=CLEARANCE, **kwargs):
    return RecoveryObservation(now_s=now, nav_failure_code="NAV_ABORTED",
                               path_reason=reason, **kwargs)


def test_first_retry_keeps_persistence_brake_and_freshness():
    policy = BlockedRecoveryPolicy(short_clearance_retry=True)
    assert policy.observe(terminal(0)).state == RecoveryState.PENDING
    assert policy.observe(terminal(1.49)).state == RecoveryState.PENDING
    stop = policy.observe(terminal(1.5))
    assert stop.action == RecoveryAction.CANCEL_AND_BRAKE
    assert stop.wait_remaining_s == .5
    assert policy.observe(terminal(1.99)).state == RecoveryState.WAITING_RETRY
    assert policy.observe(terminal(2, costmap_fresh=False)).state == RecoveryState.WAITING_DATA
    retry = policy.observe(terminal(2.1))
    assert retry.action == RecoveryAction.BEGIN_RETRY and retry.attempt == 1
    assert policy.finish_retry(now_s=2.5, accepted=False, reason=CLEARANCE).wait_remaining_s == 5


@pytest.mark.parametrize("reason,collision", [
    (CLEARANCE, True), ("candidate_invalid:path_collision", False),
])
def test_other_stops_keep_normal_delay(reason, collision):
    policy = BlockedRecoveryPolicy(short_clearance_retry=True)
    policy.observe(terminal(0, reason, collision_stop=collision))
    stop = policy.observe(terminal(1.5, reason, collision_stop=collision))
    assert stop.action == RecoveryAction.CANCEL_AND_BRAKE
    assert stop.wait_remaining_s == 5


def test_no_terminal_result_no_retry():
    policy = BlockedRecoveryPolicy(short_clearance_retry=True)
    for now in (0, 2, 8):
        assert policy.observe(RecoveryObservation(now, path_reason=CLEARANCE)).state == RecoveryState.CLEAR


def test_default_keeps_full_delay():
    policy = BlockedRecoveryPolicy()
    policy.observe(terminal(0))
    assert policy.observe(terminal(1.5)).wait_remaining_s == 5

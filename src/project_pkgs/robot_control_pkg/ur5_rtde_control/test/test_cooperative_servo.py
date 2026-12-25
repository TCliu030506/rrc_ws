"""Check servo fault reporting without opening an RTDE connection."""

from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
import pytest

from ur5_rtde_control.cooperative_servo import ServoGuard


def running_guard():
    hw, logger = Mock(), Mock()
    hw.getActualTCPPose.return_value = [0.] * 6
    guard = ServoGuard(hw, hw, .03, 200., logger)
    for phase in ('approach', 'pre_contact', 'contact_settle', 'contact_scan'):
        guard.state(phase)
    msg = PoseStamped()
    msg.header.frame_id = 'base'
    msg.header.stamp.sec = 10
    msg.pose.orientation.w = 1.
    guard.accept(msg, 10., 20.)
    guard.tick(10., 20.)
    assert guard.status == 'running'
    logger.error.assert_not_called()
    return guard, hw, logger


@pytest.mark.parametrize('result, expected, status', [
    (True, 'true', 'fault:servoL rejected'),
    (False, 'false', 'fault:servoStop returned false'),
    (RuntimeError('stop timeout'), "RuntimeError('stop timeout')",
     'fault:servoStop failed stop timeout'),
])
def test_log_first_fault_once_even_when_stop_fails(result, expected, status):
    guard, hw, logger = running_guard()
    hw.servoL.return_value = False
    hw.servoStop.side_effect = [result]
    guard.tick(10.002, 20.002)
    guard.state('fault')
    guard.stop('shutdown')
    hw.servoStop.assert_called_once()
    logger.error.assert_called_once()
    log = logger.error.call_args.args[0]
    assert "phase=contact_scan first_reason='fault:servoL rejected'" in log
    assert 'servoStop=' + expected in log
    assert 'ValueError: servoL rejected' in log
    assert guard.status == status


def test_log_command_error_before_first_servo_command():
    hw, logger = Mock(), Mock()
    guard = ServoGuard(hw, hw, .03, 200., logger)
    guard.accept(PoseStamped(), 10., 20.)
    hw.servoStop.assert_not_called()
    logger.error.assert_called_once()
    log = logger.error.call_args.args[0]
    assert 'unarmed, wrong frame or stale command' in log
    assert 'servoStop=not_attempted' in log


def test_log_state_fault_without_exception():
    guard, hw, logger = running_guard()
    hw.servoStop.return_value = True
    guard.state('fault')
    logger.error.assert_called_once()
    assert "first_reason='fault:unexpected or fault state fault'" in logger.error.call_args.args[0]


def test_clean_finish_does_not_log_fault():
    guard, hw, logger = running_guard()
    hw.servoStop.return_value = True
    guard.state('retract')
    guard.state('finished')
    assert guard.status == 'finished'
    hw.servoStop.assert_called_once()
    logger.error.assert_not_called()

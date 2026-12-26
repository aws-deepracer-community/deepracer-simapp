import math

import pytest

from markov.agent_ctrl.utils import (calculate_ackermann_action,
                                     send_action_by_controller)
from markov.log_handler.deepracer_exceptions import GenericRolloutException


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def test_calculate_ackermann_action_turns_left_and_right():
    left_velocities, left_steering = calculate_ackermann_action(
        math.radians(20), 10.0, 0.163974, 0.159202, 0.1621)
    right_velocities, right_steering = calculate_ackermann_action(
        math.radians(-20), 10.0, 0.163974, 0.159202, 0.1621)

    assert left_steering['left_steering_hinge_position_controller'] > \
        left_steering['right_steering_hinge_position_controller'] > 0
    assert right_steering['right_steering_hinge_position_controller'] < \
        right_steering['left_steering_hinge_position_controller'] < 0
    assert left_velocities['left_rear_wheel_velocity_controller'] < \
        left_velocities['right_rear_wheel_velocity_controller']
    assert right_velocities['left_rear_wheel_velocity_controller'] > \
        right_velocities['right_rear_wheel_velocity_controller']
    assert left_velocities['left_front_wheel_velocity_controller'] > \
        left_velocities['left_rear_wheel_velocity_controller']
    assert right_velocities['right_front_wheel_velocity_controller'] > \
        right_velocities['right_rear_wheel_velocity_controller']


def test_send_action_by_controller_matches_namespaced_topics_and_message_type():
    publisher = FakePublisher()
    publishers = {
        '/racecar_1/left_rear_wheel_velocity_controller/commands': publisher
    }

    send_action_by_controller(
        publishers, {'left_rear_wheel_velocity_controller': 12.5})

    assert len(publisher.messages) == 1
    assert publisher.messages[0].data == [12.5]


def test_send_action_by_controller_reports_missing_topic():
    with pytest.raises(GenericRolloutException, match='Expected one publisher'):
        send_action_by_controller({}, {'left_rear_wheel_velocity_controller': 1.0})

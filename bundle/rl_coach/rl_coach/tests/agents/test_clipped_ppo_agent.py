from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from rl_coach.agents.clipped_ppo_agent import ClippedPPOAgent
from rl_coach.agents.policy_optimization_agent import PolicyGradientRescaler
from rl_coach.core_types import Batch, Transition


def _fill_advantages(num_transitions, chunk_size):
    """Runs fill_advantages on a fake agent, returns the forward pass sizes and the values stored on the batch"""
    forward_pass_sizes = []

    def predict(inputs):
        observations = inputs['observation']
        forward_pass_sizes.append(len(observations))
        return [observations.sum(axis=1, keepdims=True), np.zeros((len(observations), 2))]

    agent = MagicMock()
    agent.ap.algorithm.state_value_prediction_chunk_size = chunk_size
    agent.ap.network_wrappers = {'main': SimpleNamespace(input_embedders_parameters={'observation': None})}
    agent.networks = {'main': SimpleNamespace(online_network=SimpleNamespace(predict=predict))}
    agent.policy_gradient_rescaler = PolicyGradientRescaler.GAE
    agent.get_general_advantage_estimation_values = \
        lambda rewards, values: (rewards - values[:-1], np.expand_dims(values[:-1], -1))

    transitions = [Transition(state={'observation': np.array([i, 2.0 * i])}, action=0, reward=float(i % 3),
                              game_over=(i % 4 == 3 or i == num_transitions - 1))
                   for i in range(num_transitions)]
    for transition in transitions:
        transition.n_step_discounted_rewards = transition.reward
    batch = Batch(transitions)
    ClippedPPOAgent.fill_advantages(agent, batch)
    return forward_pass_sizes, batch.info('gae_based_value_target'), batch.info('advantage')


@pytest.mark.unit_test
@pytest.mark.parametrize("disabled_chunk_size", [None, 0])
def test_fill_advantages_predicts_state_values_in_chunks(disabled_chunk_size):
    single_pass_sizes, expected_value_targets, expected_advantages = _fill_advantages(9, disabled_chunk_size)
    assert single_pass_sizes == [9]

    chunked_sizes, value_targets, advantages = _fill_advantages(9, chunk_size=4)

    assert chunked_sizes == [4, 4, 1]
    np.testing.assert_array_equal(value_targets, expected_value_targets)
    np.testing.assert_array_equal(advantages, expected_advantages)

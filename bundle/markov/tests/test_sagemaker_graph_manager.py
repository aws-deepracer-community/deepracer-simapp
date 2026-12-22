#################################################################################
#   Copyright Amazon.com, Inc. or its affiliates. All Rights Reserved.          #
#                                                                               #
#   Licensed under the Apache License, Version 2.0 (the "License").             #
#   You may not use this file except in compliance with the License.            #
#   You may obtain a copy of the License at                                     #
#                                                                               #
#       http://www.apache.org/licenses/LICENSE-2.0                              #
#                                                                               #
#   Unless required by applicable law or agreed to in writing, software         #
#   distributed under the License is distributed on an "AS IS" BASIS,           #
#   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.    #
#   See the License for the specific language governing permissions and         #
#   limitations under the License.                                              #
#################################################################################

"""Tests for markov/sagemaker_graph_manager.py"""

import pytest

from markov.boto.s3.constants import TrainingAlgorithm
from markov.constants import HyperParameterKeys
from markov.sagemaker_graph_manager import get_updated_hyper_parameters

CHUNK_SIZE_KEY = HyperParameterKeys.STATE_VALUE_PREDICTION_CHUNK_SIZE.value


@pytest.mark.sagemaker
@pytest.mark.parametrize("hp_dict", [{}, {CHUNK_SIZE_KEY: None}, {CHUNK_SIZE_KEY: 0}, {CHUNK_SIZE_KEY: "0"}])
def test_state_value_prediction_chunk_size_is_not_reported_when_disabled(hp_dict):
    params = get_updated_hyper_parameters(hp_dict, TrainingAlgorithm.CLIPPED_PPO.value)
    assert CHUNK_SIZE_KEY not in params


@pytest.mark.sagemaker
@pytest.mark.parametrize("value", [512, "512"])
def test_state_value_prediction_chunk_size_is_reported_when_enabled(value):
    params = get_updated_hyper_parameters({CHUNK_SIZE_KEY: value}, TrainingAlgorithm.CLIPPED_PPO.value)
    assert params[CHUNK_SIZE_KEY] == 512

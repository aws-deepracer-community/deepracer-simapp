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

""" The script takes care of testing the functionality of logger.py
"""
import pytest
import logging
from markov.log_handler.logger import Logger

@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_get_logger():
    """The test function checks if the Logger is instantiated properly.
    """
    log = Logger(__name__, logging.INFO).get_logger()
    assert isinstance(log, logging.Logger)

@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_repeated_construction_keeps_one_handler(capsys):
    """Constructing a Logger again for the same name must not add another handler,
    and the latest level applies.
    """
    name = __name__ + ".repeated"
    for _ in range(3):
        Logger(name, logging.INFO)
    log = Logger(name, logging.ERROR).get_logger()
    assert len(log.handlers) == 1
    assert log.handlers[0].level == logging.ERROR

    log.propagate = False
    log.warning("hidden")
    log.error("shown")
    assert capsys.readouterr().err == "shown\n"

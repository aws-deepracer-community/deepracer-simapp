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

"""Tests for the optional hyperparameters download, which evaluation uses to read the stack size
a model was trained with."""

import json
import unittest.mock as mock

import botocore
import pytest

from markov.boto.s3.files import hyperparameters
from markov.boto.s3.files.hyperparameters import Hyperparameters

S3_KEY = "prefix/ip/hyperparameters.json"
NOT_FOUND = botocore.exceptions.ClientError({"Error": {"Code": "404", "Message": "Not Found"}}, "HeadObject")


@pytest.fixture
def make_hyperparameters(tmp_path):
    """A Hyperparameters whose S3 holds the given content, or no hyperparameters file when it is None."""
    def make(content):
        def download_file(bucket, s3_key, local_path):
            if content is None:
                raise NOT_FOUND
            with open(local_path, "w") as local_file:
                local_file.write(json.dumps(content))

        s3_client = mock.MagicMock()
        s3_client.download_file.side_effect = download_file
        # a listing by prefix also returns other keys that start with the file's key
        s3_client.list_objects_v2.return_value = {"Contents": [{"Key": S3_KEY + ".bak"}] + (
            [] if content is None else [{"Key": S3_KEY}])}
        with mock.patch.object(hyperparameters, "S3Client", return_value=s3_client):
            return Hyperparameters(bucket="bucket", s3_key=S3_KEY,
                                   local_path=str(tmp_path / "agent" / "hyperparameters.json"))
    return make


@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_optional_hyperparameters_are_read_when_the_file_exists(make_hyperparameters):
    assert make_hyperparameters({"stack_size": 5}).get_hyperparameters_dict(optional=True) == {"stack_size": 5}


@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_optional_hyperparameters_are_empty_when_the_file_is_missing(make_hyperparameters):
    """A model without a hyperparameters file, as before this file was read, keeps the defaults."""
    assert make_hyperparameters(None).get_hyperparameters_dict(optional=True) == {}


@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_required_hyperparameters_still_exit_when_the_file_is_missing(make_hyperparameters):
    with mock.patch.object(hyperparameters, "log_and_exit", side_effect=SystemExit) as log_and_exit:
        with pytest.raises(SystemExit):
            make_hyperparameters(None).get_hyperparameters_dict()
    log_and_exit.assert_called_once()

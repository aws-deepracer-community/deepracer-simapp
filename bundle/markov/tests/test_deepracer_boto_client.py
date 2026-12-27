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

"""Tests for the reuse of the boto client between calls of a DeepRacerBotoClient."""

import unittest.mock as mock

import pytest

from markov.boto import deepracer_boto_client
from markov.boto.deepracer_boto_client import DeepRacerBotoClient
from markov.boto.firehose.firehose_client import FirehoseClient
from markov.boto.s3.s3_client import S3Client


@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_s3_calls_share_one_boto_client():
    with mock.patch.object(deepracer_boto_client.boto3, "Session") as session:
        s3_client = S3Client()
        s3_client.list_objects_v2(bucket="bucket", prefix="prefix")
        s3_client.download_file(bucket="bucket", s3_key="key", local_path="path")
        s3_client.paginate(bucket="bucket", prefix="prefix")
    assert session.return_value.client.call_count == 1


@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_firehose_calls_share_one_boto_client():
    with mock.patch.object(deepracer_boto_client.boto3, "Session") as session:
        firehose_client = FirehoseClient()
        firehose_client.put_record(delivery_stream_name="stream", record={})
        firehose_client.put_record(delivery_stream_name="stream", record={})
    assert session.return_value.client.call_count == 1


@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_given_session_creates_one_boto_client():
    """A caller's session, such as the refreshed_session used for SQS, is used once."""
    session = mock.MagicMock()
    client = DeepRacerBotoClient(boto_client_name="sqs", session=session)
    assert client.get_client() is client.get_client()
    assert session.client.call_count == 1


@pytest.mark.robomaker
@pytest.mark.sagemaker
def test_failed_client_creation_is_retried():
    boto_client = mock.MagicMock()
    with mock.patch.object(deepracer_boto_client.boto3, "Session") as session:
        session.return_value.client.side_effect = [RuntimeError("no credentials yet"), boto_client]
        client = DeepRacerBotoClient(boto_client_name="s3", max_retry_attempts=0)
        with pytest.raises(RuntimeError):
            client.get_client()
        assert client.get_client() is boto_client

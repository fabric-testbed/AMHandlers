"""A handler must answer every request with (result, unit).

The authority waits for that answer. A handler that raises or returns None leaves the unit
waiting, and a failure reported under the wrong target is processed as a different operation.
"""
import logging
import pickle
import threading
from unittest import mock

import pytest
from fabric_cf.actor.core.common.constants import Constants
from fim.slivers.network_node import NodeSliver

from fabric_am.handlers.al2s_handler import Al2sHandler
from fabric_am.handlers.net_handler import NetHandler
from fabric_am.handlers.oess_handler import OessHandler
from fabric_am.handlers.vm_handler import VMHandler


def make(handler_class):
    return handler_class(logging.getLogger("test"), {}, threading.Lock())


def assert_failed(answer, *, unit, target: str):
    result, returned_unit = answer
    assert returned_unit is unit
    assert result[Constants.PROPERTY_TARGET_NAME] == target
    assert result[Constants.PROPERTY_TARGET_RESULT_CODE] == Constants.RESULT_CODE_EXCEPTION
    assert result[Constants.PROPERTY_ACTION_SEQUENCE_NUMBER] == 0
    assert result[Constants.PROPERTY_EXCEPTION_MESSAGE]
    # The result is sent back from the worker process.
    pickle.dumps(result)
    return result


def assert_names_the_poa(result, *, operation, poa_id="poa-1"):
    # The authority looks the POA up by this id; without it the request gets no answer.
    assert result[Constants.PROPERTY_POA_INFO] == {"operation": operation, "poa_id": poa_id,
                                                   "code": Constants.RESULT_CODE_EXCEPTION}


@pytest.mark.parametrize("handler_class", [NetHandler, Al2sHandler, OessHandler])
def test_unsupported_poa_is_answered_as_a_failed_poa(handler_class):
    unit = mock.MagicMock()
    answer = make(handler_class).poa(unit, {"operation": "reboot", "poa_id": "poa-1"})
    result = assert_failed(answer, unit=unit, target=Constants.TARGET_POA)
    assert "not supported" in result[Constants.PROPERTY_EXCEPTION_MESSAGE]
    assert_names_the_poa(result, operation="reboot")


def test_unsupported_oess_modify_is_answered_as_a_failed_modify():
    unit = mock.MagicMock()
    answer = make(OessHandler).modify(unit)
    result = assert_failed(answer, unit=unit, target=Constants.TARGET_MODIFY)
    assert "not supported" in result[Constants.PROPERTY_EXCEPTION_MESSAGE]


def test_vm_poa_with_an_unsupported_operation_is_answered_as_a_failed_poa():
    unit = mock.MagicMock()
    unit.get_sliver.return_value = NodeSliver()
    answer = make(VMHandler).poa(unit, {"operation": "no-such-operation", "poa_id": "poa-1"})
    # Reported under delete, this failure would be processed as a failed delete of the VM.
    result = assert_failed(answer, unit=unit, target=Constants.TARGET_POA)
    assert_names_the_poa(result, operation="no-such-operation")


def test_vm_poa_for_a_unit_without_a_sliver_is_answered_as_a_failed_poa():
    unit = mock.MagicMock()
    unit.get_sliver.return_value = None
    answer = make(VMHandler).poa(unit, {"operation": "reboot", "poa_id": "poa-1"})
    result = assert_failed(answer, unit=unit, target=Constants.TARGET_POA)
    assert_names_the_poa(result, operation="reboot")


def test_vm_poa_without_data_is_still_answered():
    unit = mock.MagicMock()
    unit.get_sliver.return_value = NodeSliver()
    result = assert_failed(make(VMHandler).poa(unit, None), unit=unit, target=Constants.TARGET_POA)
    assert_names_the_poa(result, operation=None, poa_id=None)

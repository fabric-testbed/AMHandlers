"""GHSA-29qx-3cjq-jm47: POA inputs that reach a shell on the worker must be validated."""
import pytest

from fabric_am.handlers.vm_handler import VMHandler, VmHandlerException


@pytest.mark.parametrize("value, expected", [
    ([{"vcpu": "0", "cpu": "12"}], [{"vcpu": "0", "cpu": "12"}]),
    ([{"vcpu": 1, "cpu": "0-3,^2"}], [{"vcpu": "1", "cpu": "0-3,^2"}]),
])
def test_vcpu_cpu_map_valid(value, expected):
    assert VMHandler.validate_vcpu_cpu_map(vcpu_cpu_map=value) == expected


@pytest.mark.parametrize("value", [
    [{"vcpu": "0", "cpu": "0; touch /tmp/PWNED ; echo INJECTED"}],
    [{"vcpu": "0`id`", "cpu": "1"}],
    [{"vcpu": "0-1", "cpu": "1"}],
    [{"vcpu": True, "cpu": "1"}],
    [{"vcpu": "0"}],
    ["0:1"],
    [],
    None,
])
def test_vcpu_cpu_map_rejected(value):
    with pytest.raises(VmHandlerException):
        VMHandler.validate_vcpu_cpu_map(vcpu_cpu_map=value)


def test_node_set_valid():
    assert VMHandler.validate_node_set(node_set=["0", 1]) == ["0", "1"]


@pytest.mark.parametrize("value", [["0", "1; touch /tmp/PWNED2"], ["$(id)"], ["0\n1"], [], "0", None])
def test_node_set_rejected(value):
    with pytest.raises(VmHandlerException):
        VMHandler.validate_node_set(node_set=value)


@pytest.mark.parametrize("value, expected", [
    (["0000:25:00.0", "e1:00.1"], ["0000:25:00.0", "e1:00.1"]),
    ("25:00.0", ["25:00.0"]),
])
def test_bdf_valid(value, expected):
    assert VMHandler.validate_bdf_list(bdf=value) == expected


@pytest.mark.parametrize("value", [["25:00.$(id)"], ["x`id`"], ["0000:25:00.8"], ["::"], [None], [], None])
def test_bdf_rejected(value):
    with pytest.raises(VmHandlerException):
        VMHandler.validate_bdf_list(bdf=value)

"""
The VM handler runs head-node and worker playbooks with the Python set in its config
(ansible.ansible_python_interpreter), and playbooks on a VM with the Python Ansible discovers there.

Since playbook runs moved to Utils.execute_ansible, the configured Python was never passed on, and
Ansible picked its own on the workers. ansible-core 2.20 picks /usr/local/bin/python3.9 where it
exists, which on the FABRIC workers had neither libvirt nor lxml, so libvirt operations and FPGA
provisioning failed.
"""
import inspect
import logging
import subprocess
import sys
import threading
from unittest import mock

from fabric_am.handlers import vm_handler
from fabric_am.handlers.vm_handler import VMHandler
from fabric_am.util import utils
from fabric_am.util.utils import Utils

CONFIGURED = "/usr/bin/python3.6"


def _with_config(config: dict) -> VMHandler:
    handler = VMHandler(logging.getLogger("test"), {}, threading.Lock())
    handler.get_config = lambda: config
    return handler


def run(handler: VMHandler, inventory_path):
    with mock.patch.object(Utils, "execute_ansible", return_value={"ok": True}) as execute:
        result = handler._VMHandler__execute_ansible(inventory_path=inventory_path, playbook_path="pb.yml",
                                                     extra_vars={"a": 1}, logger=logging.getLogger("test"))
    assert result == {"ok": True}
    return execute.call_args.kwargs


def test_head_node_and_worker_plays_use_the_configured_python():
    handler = _with_config({"ansible": {"ansible_python_interpreter": CONFIGURED}})
    kwargs = run(handler, inventory_path="/etc/fabric/actor/playbooks/inventory")
    assert kwargs["ansible_python_interpreter"] == CONFIGURED
    assert kwargs["inventory_path"] == "/etc/fabric/actor/playbooks/inventory"
    assert kwargs["playbook_path"] == "pb.yml"
    assert kwargs["extra_vars"] == {"a": 1}


def test_vm_plays_let_ansible_discover_the_python():
    handler = _with_config({"ansible": {"ansible_python_interpreter": CONFIGURED}})
    assert run(handler, inventory_path=None)["ansible_python_interpreter"] is None


def test_no_configured_python_lets_ansible_discover_it():
    for config in ({}, {"ansible": None}, {"ansible": {}}, {"ansible": {"ansible_python_interpreter": ""}}):
        handler = _with_config(config)
        assert run(handler, inventory_path="inventory")["ansible_python_interpreter"] is None, config


def test_every_vm_handler_playbook_run_goes_through_the_wrapper():
    """A direct Utils.execute_ansible call would skip the configured Python again."""
    source = inspect.getsource(vm_handler)
    assert source.count("Utils.execute_ansible(") == 1
    assert "self.__execute_ansible(" in source


def test_execute_ansible_passes_the_python_to_the_helper():
    with mock.patch.object(utils, "AnsibleHelper") as helper:
        helper.return_value.get_result_callback.return_value.get_json_result_ok.return_value = {}
        Utils.execute_ansible(inventory_path="inventory", playbook_path="pb.yml", extra_vars={},
                              logger=logging.getLogger("test"), ansible_python_interpreter=CONFIGURED)
    assert helper.call_args.kwargs["ansible_python_interpreter"] == CONFIGURED


def test_dsa_deprecation_warning_is_not_printed():
    """cryptography 51 deprecates DSA, which ansible-core imports when its SSH agent module loads."""
    probe = "import ansible._internal._ssh._ssh_agent"
    without = subprocess.run([sys.executable, "-c", probe], capture_output=True, text=True)
    with_helper = subprocess.run([sys.executable, "-c", f"import fabric_am.util.ansible_helper\n{probe}"],
                                 capture_output=True, text=True)
    assert with_helper.returncode == 0, with_helper.stderr
    assert "DSA is deprecated" not in with_helper.stderr
    if "DSA is deprecated" not in without.stderr:
        import pytest
        pytest.skip("this cryptography / ansible-core combination does not raise the warning")

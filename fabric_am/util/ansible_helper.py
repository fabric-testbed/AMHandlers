#!/usr/bin/env python3
# MIT License
#
# Copyright (c) 2020 FABRIC Testbed
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#
#
# Author: Komal Thareja (kthare10@renci.org)
# Create a callback plugin so we can capture the output
import os
import traceback
import warnings
from enum import Enum
from typing import Tuple, List

# cryptography 51 deprecates DSA, and ansible-core (2.22 included) still imports its DSA classes when the
# SSH agent module loads. Every handler process would print the CryptographyDeprecationWarning once to the
# container's console. Set before Ansible is imported, so it applies to every playbook run in this process.
warnings.filterwarnings("ignore", message="DSA is deprecated")

from ansible import context
from ansible.executor.playbook_executor import PlaybookExecutor
from ansible.inventory.manager import InventoryManager
from ansible.parsing.dataloader import DataLoader
from ansible.plugins.callback import CallbackBase
from ansible.plugins.loader import init_plugin_loader
from ansible.utils.context_objects import CLIArgs
from ansible.vars.manager import VariableManager


class PlaybookException(Exception):
    """
    Playbook Exception
    """
    pass


# init_plugin_loader() configures process wide state; track it so it runs once
_plugin_loader_initialized = False


def to_ansible_native(value):
    """
    Coerce a value into a type ansible can tag with origin/trust metadata.

    Since ansible-core 2.19 every variable value is tagged when the playbook is
    loaded, and anything that is not a native YAML/JSON type fails with
    "<class 'x'> is not taggable". Sliver attributes such as management_ip are
    ipaddress.IPv4Address/IPv6Address objects, so stringify anything exotic.

    Ansible tags by exact type, so subclasses (IntEnum/StrEnum members, str
    subclasses, OrderedDict, ...) are rebuilt as their plain counterparts
    rather than passed through.
    @param value value to coerce
    @return value built only from str/bool/int/float/None/list/dict
    """
    if value is None or type(value) in (str, bool, int, float):
        return value
    if isinstance(value, Enum):
        return to_ansible_native(value.value)
    if isinstance(value, dict):
        return {str(k): to_ansible_native(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set)):
        return [to_ansible_native(v) for v in value]
    # subclasses of the native scalars: rebuild as the exact base type
    if isinstance(value, bool):
        return bool(value)
    if isinstance(value, int):
        return int(value)
    if isinstance(value, float):
        return float(value)
    return str(value)


class ResultsCollectorJSONCallback(CallbackBase):
    """A callback plugin used for performing an action as results come in.

    If you want to collect all results into a single object for processing at
    the end of the execution, look into utilizing the ``json`` callback plugin
    or writing your own custom callback plugin.
    """

    def __init__(self, *args, logger=None, **kwargs):
        super(ResultsCollectorJSONCallback, self).__init__(*args, **kwargs)
        self.host_ok = {}
        self.host_unreachable = {}
        self.host_failed = {}
        self.logger = logger

    def v2_runner_on_unreachable(self, result):
        """
        Store the result in an instance attribute for retrieval later
        @param result result
        """
        host = result._host
        if host is not None:
            self.host_unreachable[host.get_name()] = result

    def v2_runner_on_ok(self, result, *args, **kwargs):
        """
        Store the result in an instance attribute for retrieval later
        @param result result
        """
        host = result._host
        if host is not None:
            self.host_ok[host.get_name()] = result

    def v2_runner_on_failed(self, result, *args, **kwargs):
        """
        Store the result in an instance attribute for retrieval later
        @param result result
        """
        host = result._host
        if host is not None:
            ignore_errors = result._task.ignore_errors if hasattr(result._task, 'ignore_errors') else False
            if ignore_errors:
                if self.logger is not None:
                    self.logger.debug(f"Task '{result._task.get_name()}' failed but ignore_errors is enabled.")
            else:
                self.host_failed[host.get_name()] = result

    def __get_json_result(self, host_result_map: dict, host: str = None):
        """
        Get Json Result for a host
        @param host host
        @param host_result_map map containing host results
        """
        if host is None:
            if host_result_map is not None and len(host_result_map) > 0:
                result = next(iter(host_result_map.values()))
                return result._result
        else:
            result = host_result_map.get(host, None)
            if result is not None:
                return result._result
        return None

    def get_json_result_ok(self, host: str = None):
        """
        Get Json OK Result for a host
        @param host host
        """
        return self.__get_json_result(host=host, host_result_map=self.host_ok)

    def get_json_result_unreachable(self, host: str = None):
        """
        Get Json Unreachable Result for a host
        @param host host
        """
        return self.__get_json_result(host=host, host_result_map=self.host_unreachable)

    def get_json_result_failed(self, host: str = None):
        """
        Get Json Failed Result for a host
        @param host host
        """
        return self.__get_json_result(host=host, host_result_map=self.host_failed)

    def is_failed_or_unreachable(self) -> Tuple[bool, str]:
        status = False
        msg = None
        if len(self.host_failed) > 0 or len(self.host_unreachable) > 0:
            status = True
            result = self.get_json_result_failed()
            if result is not None:
                msg = result.get('json')
                if msg is None:
                    msg = result.get('msg', None)
            else:
                result = self.get_json_result_unreachable()
                if result is not None:
                    msg = result.get('msg', None)

        return status, msg

    def dump_all(self, host_result_map: dict, logger):
        if host_result_map is not None and len(host_result_map) > 0:
            for result in host_result_map.values():
                logger.info(self._dump_results(result=result._result))

    def dump_all_failed(self, logger):
        self.dump_all(host_result_map=self.host_failed, logger=logger)

    def dump_all_ok(self, logger):
        self.dump_all(host_result_map=self.host_ok, logger=logger)

    def dump_all_unreachable(self, logger):
        self.dump_all(host_result_map=self.host_unreachable, logger=logger)


class AnsibleHelper:
    """
    Helper class to invoke the Ansible Playbook
    """
    def __init__(self, inventory_path: str, logger, sources: str = None, ansible_python_interpreter: str = None):
        self.results_callback = ResultsCollectorJSONCallback(logger=logger)
        self.loader = DataLoader()
        if sources is None:
            self.inventory = InventoryManager(loader=self.loader, sources=[inventory_path])
        else:
            self.inventory = InventoryManager(loader=self.loader, sources=sources)
        self.variable_manager = VariableManager(loader=self.loader, inventory=self.inventory)
        self.logger = logger
        self.ansible_python_interpreter = ansible_python_interpreter

    def add_vars(self, host: str, var_name: str, value: str):
        """
        Set environment variables needed by the playbook
        @param host host
        @param var_name variable name
        @param value value
        """
        self.variable_manager.set_host_variable(host=host, varname=var_name,
                                                value=to_ansible_native(value))

    def run_playbook(self, playbook_path: str, private_key_file: str = None, user: str = None):
        """
        Run a playbook
        @param playbook_path path for the playbook
        @param private_key_file SSH private key file
        @param user Username
        @raises Exception in case of failure
        """
        if not os.path.exists(playbook_path):
            raise PlaybookException("Playbook not found")

        cli_args = {
            'connection': 'ssh', 'tags': {}, 'listtags': False, 'listtasks': False,
            'listhosts': False, 'syntax': False, 'module_path': None, 'forks': 100,
            'private_key_file': private_key_file, 'ssh_common_args': None,
            'ssh_extra_args': '-o StrictHostKeyChecking=no', 'sftp_extra_args': None,
            'timeout': 60, 'scp_extra_args': None, 'become': False, 'become_method': 'sudo',
            'become_user': 'root', 'verbosity': 0, 'check': False, 'start_at_task': None,
        }
        if user is not None:
            cli_args['user'] = user
        context.CLIARGS = CLIArgs(cli_args)

        passwords = {}

        # Initialize the Ansible collection/plugin loader so that built-in
        # collections (ansible.builtin) are discoverable when using the
        # Python API directly (required since ansible-core 2.15+). This is
        # process wide and only needs doing once; calling it per playbook run
        # emits an "AnsibleCollectionFinder has already been configured"
        # UserWarning on every invocation.
        global _plugin_loader_initialized
        if not _plugin_loader_initialized:
            init_plugin_loader()
            _plugin_loader_initialized = True

        if self.ansible_python_interpreter is not None and self.ansible_python_interpreter != '':
            self.variable_manager._extra_vars['ansible_python_interpreter'] = self.ansible_python_interpreter

        pbex = PlaybookExecutor(playbooks=[playbook_path], inventory=self.inventory,
                                variable_manager=self.variable_manager,
                                loader=self.loader, passwords=passwords)

        # In ansible-core 2.20+, callbacks are dispatched through the
        # _callback_plugins list and send_callback() only invokes methods
        # listed in each plugin's _implemented_callback_methods frozenset.
        # Manually instantiated callbacks must call _init_callback_methods()
        # to populate that set (the plugin loader does this automatically).
        self.results_callback._init_callback_methods()

        # Register our collector *before* load_callbacks(), which returns early
        # when _callback_plugins is already populated. That keeps ansible from
        # loading its 'default' stdout callback, which would otherwise write the
        # full PLAY/TASK/skipping/PLAY RECAP output to the container's stdout on
        # every playbook run. Results are collected by our callback and logged by
        # the caller instead. _stdout_callback_name is not used anywhere else in
        # TaskQueueManager, so leaving it unresolved is safe.
        pbex._tqm._callback_plugins.append(self.results_callback)
        pbex._tqm.load_callbacks()

        try:
            results = pbex.run()
            self.logger.debug(f"Playbook result: {results}")

            status, msg = self.results_callback.is_failed_or_unreachable()
            if status:
                raise PlaybookException(f"Playbook has failed tasks: {msg}")
        finally:
            self.logger.debug("OK:")
            self.results_callback.dump_all_ok(logger=self.logger)
            self.logger.debug("Failed:")
            self.results_callback.dump_all_failed(logger=self.logger)
            self.logger.debug("Unreachable:")
            self.results_callback.dump_all_unreachable(logger=self.logger)
            pbex._tqm.cleanup()
            if self.loader is not None:
                self.loader.cleanup_all_tmp_files()

    def get_result_callback(self):
        """
        Fetch the Result Callback which contains all the results
        @return result callback
        """
        return self.results_callback

    def set_extra_vars(self, extra_vars: dict):
        """
        Set Extra Variables
        :param extra_vars: Extra variable dict
        :return:
        """
        self.variable_manager._extra_vars = to_ansible_native(extra_vars) if extra_vars else {}

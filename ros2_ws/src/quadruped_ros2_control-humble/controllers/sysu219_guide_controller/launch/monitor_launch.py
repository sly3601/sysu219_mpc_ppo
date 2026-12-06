"""Start the optional desktop monitor independently of the controllers."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch.actions import ExecuteProcess, LogInfo


def cpu_monitor_actions():
    package = 'sysu219_guide_controller'
    prefix = Path(get_package_prefix(package))
    executable = prefix / 'lib' / package / 'sysu219_cpu_monitor'
    workspace = next((path.parent for path in (prefix, *prefix.parents)
                      if path.name == 'install'), None)
    if not executable.is_file() or not os.environ.get('DISPLAY') or workspace is None:
        return [LogInfo(msg='状态监视：无图形桌面或监视程序不可用，已跳过窗口。')]
    return [ExecuteProcess(
        cmd=[str(executable), '--workspace', str(workspace), '--launch-pid', str(os.getpid())],
        name='sysu219_cpu_monitor',
        output='log',
        sigterm_timeout='2',
        sigkill_timeout='2',
    )]

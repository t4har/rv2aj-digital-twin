"""Launch actions that undo the VS Code *snap* terminal environment.

A terminal opened in snap-packaged VS Code exports GTK_PATH and friends that point into
/snap, which makes RViz, Gazebo and other Qt/GTK tools crash with
`libpthread.so.0: undefined symbol: __libc_pthread_init`. These actions clear them for
the processes started by a launch file. They do nothing in a normal terminal.
"""
import os

from launch.actions import SetEnvironmentVariable, UnsetEnvironmentVariable

_SNAP_VARS = ['GTK_PATH', 'GTK_EXE_PREFIX', 'GIO_MODULE_DIR', 'GDK_PIXBUF_MODULE_FILE',
              'GDK_PIXBUF_MODULEDIR', 'GTK_IM_MODULE_FILE', 'LOCPATH', 'GSETTINGS_SCHEMA_DIR']


def snap_env_fix():
    # Clear any of these variables that point into /snap, whichever snap terminal set them.
    actions = [UnsetEnvironmentVariable(v) for v in _SNAP_VARS if '/snap/' in os.environ.get(v, '')]
    for var in ('XDG_DATA_DIRS', 'XDG_CONFIG_DIRS'):
        original = os.environ.get(f'{var}_VSCODE_SNAP_ORIG')
        if original is not None:
            actions.append(SetEnvironmentVariable(var, original))
    return actions

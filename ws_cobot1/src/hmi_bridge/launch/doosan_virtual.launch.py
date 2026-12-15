from pathlib import Path
from runpy import run_path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetLaunchConfiguration


def generate_launch_description():
    # The emulator is started separately with its port bound to loopback.
    upstream = Path(get_package_share_directory('m0609_rg2_bringup')) / 'launch' / 'bringup.launch.py'
    entities = run_path(str(upstream))['generate_launch_description']().entities
    config = {
        'host': '127.0.0.1', 'port': '12367', 'mode': 'virtual', 'model': 'm0609',
        'run_assembly': 'false',
    }
    return LaunchDescription([
        *(SetLaunchConfiguration(key, value) for key, value in config.items()),
        # Skip the original Docker cleanup command. Its exit handler starts the default emulator.
        *(entity for entity in entities if type(entity) is not ExecuteProcess),
    ])

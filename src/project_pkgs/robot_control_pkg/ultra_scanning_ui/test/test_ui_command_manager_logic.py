import pytest

from ultra_scanning_ui.ui_command_manager_logic import (
    command_for_flag,
    default_command_specs,
    managed_process_popen_kwargs,
)


@pytest.mark.parametrize("version", [4, 5])
def test_default_commands_cover_known_ui_buttons(version):
    specs = default_command_specs(version)

    assert command_for_flag(specs, 1) == [
        "ros2",
        "launch",
        "ultra_scanning_system",
        "ultra_scanning_hardware_init.launch.py",
        f"asm_version:={version}",
    ]
    assert command_for_flag(specs, 2) == [
        "ros2",
        "launch",
        "pointcloud_planner",
        "point_cloud_planning.launch.py",
        f"asm_version:={version}",
    ]
    assert command_for_flag(specs, 3) == [
        "ros2",
        "launch",
        "ultra_scanning_system",
        "ultra_scanning_motion.launch.py",
        f"asm_version:={version}",
    ]


def test_default_version_is_v4_and_unknown_versions_are_rejected():
    assert default_command_specs() == default_command_specs(4)
    with pytest.raises(ValueError):
        default_command_specs(6)


def test_unconfigured_buttons_have_no_command():
    specs = default_command_specs()

    assert command_for_flag(specs, 4) == []
    assert command_for_flag(specs, 99) == []


def test_managed_processes_start_in_new_session():
    assert managed_process_popen_kwargs() == {"start_new_session": True}

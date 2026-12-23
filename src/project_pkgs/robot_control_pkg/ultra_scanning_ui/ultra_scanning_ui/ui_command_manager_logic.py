"""Command mapping helpers for the UI command manager node."""

from dataclasses import dataclass


@dataclass(frozen=True)
class CommandSpec:
    """A command associated with one UI control flag."""

    flag: int
    name: str
    command: list[str]


def default_command_specs(asm_version: int = 4, asm_control: str = "legacy") -> list[CommandSpec]:
    """Return the built-in command mapping for the current UI buttons."""
    if asm_version not in (4, 5):
        raise ValueError("asm_version must be 4 or 5")
    if asm_control not in ("legacy", "cooperative") or (
        asm_control == "cooperative" and asm_version != 5
    ):
        raise ValueError("cooperative scanning requires ASM V5")
    mode = ["asm_control:=cooperative"] if asm_control == "cooperative" else []
    version_arg = f"asm_version:={asm_version}"
    return [
        CommandSpec(
            flag=1,
            name="system_init",
            command=[
                "ros2",
                "launch",
                "ultra_scanning_system",
                "ultra_scanning_hardware_init.launch.py",
                version_arg,
            ],
        ),
        CommandSpec(
            flag=2,
            name="plan_scan_path",
            command=[
                "ros2",
                "launch",
                "pointcloud_planner",
                "point_cloud_planning.launch.py",
                version_arg,
            ],
        ),
        CommandSpec(
            flag=3,
            name="motion_scan",
            command=[
                "ros2",
                "launch",
                "ultra_scanning_system",
                "ultra_scanning_motion.launch.py",
                version_arg,
                *mode,
            ],
        ),
        CommandSpec(flag=4, name="reconstruct_3d", command=[]),
    ]


def command_for_flag(specs: list[CommandSpec], flag: int) -> list[str]:
    """Return the command configured for a UI flag, or an empty list."""
    for spec in specs:
        if spec.flag == flag:
            return list(spec.command)
    return []


def name_for_flag(specs: list[CommandSpec], flag: int) -> str:
    """Return the readable command name configured for a UI flag."""
    for spec in specs:
        if spec.flag == flag:
            return spec.name
    return f"flag_{flag}"


def managed_process_popen_kwargs() -> dict[str, bool]:
    """Return Popen options for a managed process group."""
    return {"start_new_session": True}

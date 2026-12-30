"""Package the H723 six-axis build with the unassigned local job provider.
--desk accepts the USB-dispatched desk build instead."""

import argparse
from pathlib import Path

from package_readonly import package, verified_image


def symbols(elf, *, desk=False, native=False):
    table = elf.get_section_by_name(".symtab")
    names = {s.name.split(".")[0] for s in table.iter_symbols()}
    required = {
        "m6_can_monitor",
        "m6_monitor_timing_cycle",
        "m6_monitor_reopen",
        "m6_wrist_duration_ms",
        "m6_move_budget_ms",
        "m6_can_cycle",
        "m6_session_tick",
        "m6_joint_run",
        "m6_wrist_first_target",
        "m6_group_plan",
        "joint_thread",
        "lift_cycle",
        "m6_gravity_bare",
        "m6_path_in_cell",
        "shell_cmd_m6",
    }
    unexpected = {n for n in names if n.startswith("shell_cmd_")} - {
        "shell_cmd_m6",
        "shell_cmd_help",
    }
    unexpected |= names & {"cmd_jog", "jog_output", "write_timeout", "sys_reboot"}
    if desk:
        required |= {
            "m6_desk_submit",
            "m6_desk_take",
            "m6_desk_setup",
            "m6_desk_set_tool",
            "m6_can_control_handover",
            "m6_can_monitor_handover",
            "m6_can_control_release",
            "m6_desk_start",
        }
    if native:
        required |= {
            "control_dispatch",
            "mcu_base_app_data_event",
            "protocol_thread",
            "control_submit",
        }
    if not required <= names or unexpected:
        raise ValueError(f"Missing {required - names}, unexpected {unexpected}")
    jobs = table.get_symbol_by_name("m6_local_joint_job")
    if not jobs or len(jobs) != 1 or jobs[0]["st_info"]["bind"] != "STB_WEAK":
        raise ValueError("Unexpected local job provider")
    # This reviewed Cortex-M Thumb stub returns false without any other calls.
    job = jobs[0]
    section = elf.get_section(job["st_shndx"])
    start = (job["st_value"] & ~1) - section["sh_addr"]
    if section.data()[start : start + job["st_size"]] != bytes.fromhex("00207047"):
        raise ValueError("Recheck the local job stub before packaging")


def checked(build, *, desk=False):
    config = set((build / "zephyr/.config").read_text().splitlines())
    cache = set((build / "CMakeCache.txt").read_text().splitlines())
    native = desk and "M6_DESK_POS_VEL:BOOL=ON" in cache
    required = {
        'CONFIG_BOARD_TARGET="fk723m1_zgt6/stm32h723xx"',
        'CONFIG_MCU_BASE_APP_MODEL="MicroPivot-M6 Joint Control"'
        if native
        else 'CONFIG_CDC_ACM_SERIAL_PRODUCT_STRING="MicroPivot-M6 Joint Control"',
        "CONFIG_CAN=y",
        "CONFIG_MCU_COMM_TRANSPORT_USB_CDC=y"
        if native
        else "CONFIG_MCU_COMM_TRANSPORT_LOOPBACK=y",
        "CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER=y",
        "# CONFIG_MCU_OTA is not set",
        "# CONFIG_CAN_SHELL is not set",
    }
    if native:
        required |= {
            "CONFIG_USB_DEVICE_STACK_NEXT=y",
            "CONFIG_MCU_COMM_MAX_PAYLOAD=1024",
            "# CONFIG_CDC_ACM_SERIAL_INITIALIZE_AT_BOOT is not set",
            "# CONFIG_MCU_COMM_TRANSPORT_LOOPBACK is not set",
        }
    if (
        not required <= config
        or "M6_JOINT_PROGRAM:BOOL=ON"
        not in (build / "CMakeCache.txt").read_text().splitlines()
    ):
        raise ValueError("Expected the H723 joint build")
    if ("M6_DESK_MOVE:BOOL=ON" in cache) != desk:
        raise ValueError("Desk flag mismatch with the build cache")
    return verified_image(
        build,
        b"MicroPivot-M6 Joint Control",
        lambda elf: symbols(elf, desk=desk, native=native),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument(
        "--desk", action="store_true", help="accept the USB-desk actuation build"
    )
    args = parser.parse_args()
    package(checked(args.build, desk=args.desk), args.destination, 20, "m6-joint")

#!/usr/bin/env python3
"""Package the H723 v13 wrist commissioning image offline.

This build can energize the wrist drive. Configuration, symbol and protocol
checks catch mixed artifacts. They cannot prove that CAN output is confined to
ID 6. Review the transmit path and run the transport tests before deployment.
"""

import argparse
from pathlib import Path

from package_readonly import package, verify_load_segments


PRODUCT = "MicroPivot-M6 Wrist"
VERSION = 13
STEM = "m6-wrist-v13"


def wrist_symbols(elf):
    table = elf.get_section_by_name(".symtab")
    if table is None:
        raise ValueError("expected unstripped ELF")
    functions = set()
    shell = set()
    for symbol in table.iter_symbols():
        if symbol["st_shndx"] == "SHN_UNDEF":
            continue
        name = symbol.name.split(".")[0]
        if name.startswith("shell_cmd_"):
            shell.add(name)
        if symbol["st_info"]["type"] == "STT_FUNC":
            functions.add(name)
    required = {
        "cmd_m6",
        "wrist_command",
        "wrist_output",
        "dm_pack_setpoint",
        "read_axis",
        "write_timeout",
        "m6_dm_feedback",
        "m6_dm_query",
        "m6_dm_read_reply",
        "m6_lift_audit",
        "m6_plan",
        "m6_tool_parse",
        "m6_tool_model",
    }
    allowed = required | {
        "m6_gravity_bare",
        "m6_tool_json",
        "m6_tool_length",
        "dm_unpack_feedback",
        "dm_bits_float",
    }
    forbidden = {
        name
        for name in functions - allowed
        if name.startswith(
            (
                "m6_",
                "dm_",
                "j2_",
                "fixture_",
                "servo_",
                "motor_",
                "damiao_",
                "enable_drive",
                "enable_motor",
                "cmd_ota",
                "mcu_ota_",
            )
        )
        or name in {"control_loop", "cmd_fixture", "sys_reboot"}
        or "setpoint" in name
        or "actuator" in name
    }
    forbidden |= shell - {"shell_cmd_m6", "shell_cmd_help"}
    missing = (required - functions) | ({"shell_cmd_m6"} - shell)
    if forbidden or missing:
        raise ValueError(f"unexpected {sorted(forbidden)}, missing {sorted(missing)}")


def checked_wrist(build):
    cache = set((build / "CMakeCache.txt").read_text().splitlines())
    expected = {
        "M6_WRIST:BOOL=ON",
        "M6_COMMISSION:BOOL=ON",
        "M6_J2_FIXTURE:BOOL=OFF",
        "M6_READONLY:BOOL=OFF",
        "M6_TIMEOUT_SETUP:BOOL=OFF",
    }
    if not expected <= cache:
        raise ValueError("expected a dedicated M6_WRIST commissioning build")

    config = set((build / "zephyr/.config").read_text().splitlines())
    required = {
        'CONFIG_BOARD_TARGET="fk723m1_zgt6/stm32h723xx"',
        f'CONFIG_MCU_BASE_APP_MODEL="{PRODUCT}"',
        f'CONFIG_CDC_ACM_SERIAL_PRODUCT_STRING="{PRODUCT}"',
        "CONFIG_SOC_STM32H723XX=y",
        "CONFIG_CAN=y",
        "CONFIG_MCU_COMM_TRANSPORT_LOOPBACK=y",
        "CONFIG_MPU_STACK_GUARD=y",
        "CONFIG_ENTROPY_DEVICE_RANDOM_GENERATOR=y",
        "CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER=y",
        "# CONFIG_MCU_OTA is not set",
    }
    forbidden = {
        "CONFIG_CAN_SHELL=y",
        "CONFIG_MCU_OTA=y",
        "CONFIG_MCU_OTA_CAN=y",
        "CONFIG_MCU_COMM_TRANSPORT_CAN=y",
    }
    if not required <= config or forbidden & config:
        raise ValueError("unexpected wrist board, USB, OTA or CAN configuration")

    binary = (build / "zephyr/zephyr.bin").read_bytes()
    response = "M6_WRIST_RESPONSE:BOOL=ON" in cache
    if response != (b"nearest-p-pd24-v1" in binary):
        raise ValueError("wrist response profile and binary disagree")
    # GCC can merge literals or reference a suffix at an offset.
    tags = (
        b"wrist-v13",
        b"wrist-prepare",
        b"wrist-hold",
        b"wrist-result",
        b"wrist-check-off",
        b"bench-cycle19",
        b"timeout-status",
        b"lift-plan",
        b"set-timeout-100ms",
    )
    missing = [tag.decode() for tag in tags if tag not in binary]
    if missing:
        raise ValueError(f"missing wrist protocol strings {missing}")
    if not any(
        b'"' + field + b'":6' + delimiter in binary
        for field in (b"axis", b"wrist_id", b"wrist_axis", b"id")
        for delimiter in (b",", b"}")
    ):
        raise ValueError("expected a fixed ID 6 wrist capability")
    if any(
        tag in binary
        for tag in (
            b"j2_fixture",
            b"commission-v12",
            b"MicroPivot-M6 J2 Fixture",
            b"MicroPivot-M6 Read Only",
            b"MicroPivot-M6 Timeout Setup",
        )
    ):
        raise ValueError("mixed wrist application")
    return verify_load_segments(build, binary, PRODUCT.encode(), wrist_symbols)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    package(checked_wrist(args.build), args.destination, VERSION, STEM)

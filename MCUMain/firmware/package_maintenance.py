#!/usr/bin/env python3
"""Build a signed APP + manifest for the H723 maintenance image, offline only."""

import argparse
from pathlib import Path

from package_readonly import package, verify_load_segments

PRODUCT = "MicroPivot-M6 Timeout Setup"
COMMISSION = "MicroPivot-M6 Commission"


def maintenance_symbols(elf, *, commissioning=False):
    table = elf.get_section_by_name(".symtab")
    if table is None:
        raise ValueError("expected unstripped ELF")
    names = {
        s.name.split(".")[0]
        for s in table.iter_symbols()
        if s["st_info"]["type"] == "STT_FUNC"
    }
    required = {
        "cmd_m6",
        "read_axis",
        "write_timeout",
        "m6_lift_audit",
        "m6_dm_query",
        "m6_dm_read_reply",
        "m6_dm_feedback",
    }
    if commissioning:
        required.update({"m6_tool_parse", "m6_tool_model", "m6_plan"})
    allowed = required | {
        "m6_gravity_bare",
        "m6_tool_json",
        "m6_tool_length",
        "dm_unpack_feedback",
        "dm_bits_float",
    }
    blocked = {
        name
        for name in names - allowed
        if name.startswith(
            (
                "m6_",
                "dm_",
                "j2_",
                "fixture_",
                "motor_",
                "damiao_",
                "servo_",
                "enable_motor",
                "enable_drive",
            )
        )
        or name in {"control_loop", "cmd_fixture"}
        or "setpoint" in name
        or "actuator" in name
    }
    if blocked or not required <= names:
        raise ValueError(
            f"unexpected {sorted(blocked)}, missing {sorted(required - names)}"
        )


def checked_maintenance(build, *, commissioning=False):
    cache = set((build / "CMakeCache.txt").read_text().splitlines())
    config = set((build / "zephyr/.config").read_text().splitlines())
    product = COMMISSION if commissioning else PRODUCT
    if (
        not {
            "M6_J2_FIXTURE:BOOL=OFF",
            "M6_READONLY:BOOL=OFF",
            "M6_TIMEOUT_SETUP:BOOL=OFF" if commissioning else "M6_TIMEOUT_SETUP:BOOL=ON",
        }
        <= cache
    ):
        raise ValueError("requires a dedicated timeout setup build")
    if ("M6_COMMISSION:BOOL=ON" in cache) != commissioning:
        raise ValueError("wrong commissioning variant")
    required = {
        'CONFIG_BOARD_TARGET="fk723m1_zgt6/stm32h723xx"',
        f'CONFIG_MCU_BASE_APP_MODEL="{product}"',
        f'CONFIG_CDC_ACM_SERIAL_PRODUCT_STRING="{product}"',
        "CONFIG_SOC_STM32H723XX=y",
        "CONFIG_CAN=y",
        "CONFIG_MCU_COMM_TRANSPORT_LOOPBACK=y",
    }
    forbidden = {
        "CONFIG_CAN_SHELL=y",
        "CONFIG_MCU_COMM_TRANSPORT_CAN=y",
        "CONFIG_MCU_OTA_CAN=y",
    }
    if not required <= config or config & forbidden:
        raise ValueError("unexpected target or CAN transport")
    binary = (build / "zephyr/zephyr.bin").read_bytes()
    if not all(
        s in binary for s in (b"set-timeout-100ms", b"timeout_setup", b"lift-audit")
    ):
        raise ValueError("missing maintenance or audit support")
    if any(
        s in binary
        for s in (b"j2_fixture", b"disable_unconfirmed", b"MicroPivot-M6 Read Only")
    ):
        raise ValueError("mixed application")
    if commissioning and not all(
        name in binary
        for name in (b"commission-v12", b"bench-six", b"timeout-status", b"lift-plan")
    ):
        raise ValueError("missing v12 commissioning support")
    return verify_load_segments(
        build, binary, product.encode(),
        lambda elf: maintenance_symbols(elf, commissioning=commissioning),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--version", type=int, required=True)
    parser.add_argument("--commission", action="store_true", help="v12 telemetry plus volatile TIMEOUT")
    args = parser.parse_args()
    if args.commission and args.version != 12:
        parser.error("expected the v12 commissioning manifest")
    package(
        checked_maintenance(args.build, commissioning=args.commission),
        args.destination,
        args.version,
        "m6-commission" if args.commission else "m6-timeout-maintenance",
    )

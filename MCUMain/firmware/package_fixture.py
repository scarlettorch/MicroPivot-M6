#!/usr/bin/env python3
"""Offline-only packager for the distinct, physically actuating J2 fixture build."""

import argparse
from pathlib import Path

from package_readonly import package, verified_image


def fixture_symbols(elf):
    symbols = {
        s.name.split(".")[0] for s in elf.get_section_by_name(".symtab").iter_symbols()
    }
    required = {
        "cmd_fixture",
        "fixture_sample",
        "j2_output",
        "fixture_hold",
        "fixture_pack",
        "fixture_delta",
        "j2_permitted",
        "m6_dm_feedback",
    }
    forbidden = {
        "cmd_ota",
        "m6_command",
        "cmd_m6",
        "control_loop",
        "m6_dm_positions",
        "write_timeout",
        "setup_timeouts",
        "sys_reboot",
    }
    extra = {s for s in symbols if s.startswith("shell_cmd_")} - {
        "shell_cmd_m6",
        "shell_cmd_help",
    }
    if not required <= symbols or symbols & forbidden or extra:
        raise ValueError(
            f"unexpected build, absent {required - symbols}, forbidden {symbols & forbidden | extra}"
        )


def fixture(build, destination, version):
    required = {
        "M6_J2_FIXTURE:BOOL=ON",
        "M6_READONLY:BOOL=OFF",
        "M6_TIMEOUT_SETUP:BOOL=OFF",
    }
    if not required <= set((build / "CMakeCache.txt").read_text().splitlines()):
        raise ValueError("expected a dedicated fixture build")
    config = set((build / "zephyr/.config").read_text().splitlines())
    required = {
        'CONFIG_BOARD_TARGET="fk723m1_zgt6/stm32h723xx"',
        'CONFIG_MCU_BASE_APP_MODEL="MicroPivot-M6 J2 Fixture"',
        'CONFIG_CDC_ACM_SERIAL_PRODUCT_STRING="MicroPivot-M6 J2 Fixture"',
        "CONFIG_SOC_STM32H723XX=y",
        "CONFIG_CAN=y",
        "CONFIG_MPU_STACK_GUARD=y",
        "CONFIG_ENTROPY_DEVICE_RANDOM_GENERATOR=y",
    }
    forbidden = {
        "CONFIG_CAN_SHELL=y",
        "CONFIG_MCU_OTA=y",
        "CONFIG_MCU_COMM_TRANSPORT_CAN=y",
    }
    if not required <= config or forbidden & config:
        raise ValueError("unexpected board or service configuration")
    payload = verified_image(build, b"MicroPivot-M6 J2 Fixture", fixture_symbols)
    if b"j2_fixture" not in payload or b"disable_unconfirmed" not in payload:
        raise ValueError("wrong application")
    package(payload, destination, version, "M6-J2-FIXTURE-ACTUATING")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--version", type=int, required=True)
    args = parser.parse_args()
    fixture(args.build, args.destination, args.version)

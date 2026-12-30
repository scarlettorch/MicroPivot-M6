"""Build the H723 jog APP and manifest from the matching Zephyr ELF and BIN."""

import argparse
from pathlib import Path

from package_readonly import package, verify_load_segments


def symbols(elf, *, j6_check=False):
    names = {
        s.name.split(".")[0] for s in elf.get_section_by_name(".symtab").iter_symbols()
    }
    required = {
        "cmd_jog",
        "jog_pack",
        "jog_advance_init",
        "jog_advance_path",
        "jog_glide_init",
        "jog_output",
        "m6_path_in_cell",
        "wrist_renew",
        "read_axis",
        "write_timeout",
    }
    forbidden = {"wrist_output", "j2_output", "sys_reboot"}
    if j6_check:
        required.remove("write_timeout")
        required.add("jog_plan_init")
        forbidden.update({"write_timeout", "commission_timeout"})
    other = {n for n in names if n.startswith("shell_cmd_")} - {
        "shell_cmd_m6",
        "shell_cmd_help",
    }
    if not required <= names or other or names & forbidden:
        raise ValueError(
            f"Missing {required - names}, unexpected {other | (names & forbidden)}"
        )


def checked(build, *, j6_check=False):
    config = set((build / "zephyr/.config").read_text().splitlines())
    required = {
        'CONFIG_BOARD_TARGET="fk723m1_zgt6/stm32h723xx"',
        'CONFIG_CDC_ACM_SERIAL_PRODUCT_STRING="MicroPivot-M6 Jog"',
        "CONFIG_CAN=y",
        "CONFIG_MCU_COMM_TRANSPORT_LOOPBACK=y",
        "CONFIG_TIMER_HAS_64BIT_CYCLE_COUNTER=y",
        "# CONFIG_MCU_OTA is not set",
    }
    cache = set((build / "CMakeCache.txt").read_text().splitlines())
    if (
        not required <= config
        or "M6_JOG:BOOL=ON" not in cache
        or ("M6_J6_CHECK:BOOL=ON" in cache) != j6_check
    ):
        raise ValueError("Expected a dedicated H723 jog build")
    payload = (build / "zephyr/zephyr.bin").read_bytes()
    if j6_check:
        if not all(
            x in payload
            for x in (b"jog-v7", b"cable-test", b"j6_check", b"j6_limits_deg")
        ) or any(
            x in payload
            for x in (b"set-timeout-100ms", b"ack-fault", b"homestp ", b"prepare ")
        ):
            raise ValueError("Expected only the J6 cable check")
        return verify_load_segments(
            build,
            payload,
            b"MicroPivot-M6 Jog",
            lambda elf: symbols(elf, j6_check=True),
        )
    if not all(
        x in payload for x in (b"jog-v7", b"set-timeout-100ms", b"timeout-status")
    ):
        raise ValueError("Missing jog-v7 protocol")
    return verify_load_segments(build, payload, b"MicroPivot-M6 Jog", symbols)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--j6-check", action="store_true")
    args = parser.parse_args()
    package(
        checked(args.build, j6_check=args.j6_check),
        args.destination,
        20,
        "m6-j6-check" if args.j6_check else "m6-jog",
    )

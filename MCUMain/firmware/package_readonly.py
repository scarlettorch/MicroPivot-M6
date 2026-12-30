#!/usr/bin/env python3
"""Sign an H723 read-only build offline with the workspace development key.

From the workspace root, using its Zephyr Python environment:
    .venv/bin/python MicroPivot-M6/MCUMain/firmware/package_readonly.py \
        build-micropivot-m6-ro build-micropivot-m6-ro/flash-v9 --version 9

The symbol and configuration checks detect wrong builds. They cannot establish
what arbitrary machine code does or replace review of the CAN transmit path.
"""

import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from elftools.common.exceptions import ELFError
from elftools.elf.elffile import ELFFile
from intelhex import IntelHex, IntelHexError

WORKSPACE = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(WORKSPACE))
from mcu_ota.host import ota20  # noqa: E402

KEY = WORKSPACE / "bootloader/mcuboot/root-ec-p256.pem"
TARGET = ota20.TARGETS["stm32h723zg"]
APP = 0x08020000
SETTINGS = 0x080A0000
MANIFEST = 0x080FFF80
HEADER_SIZE = 128


def check_settings(build):
    cache = set((build / "CMakeCache.txt").read_text().splitlines())
    config = set((build / "zephyr/.config").read_text().splitlines())
    required = {
        'CONFIG_BOARD_TARGET="fk723m1_zgt6/stm32h723xx"',
        'CONFIG_MCU_BASE_APP_MODEL="MicroPivot-M6 Read Only"',
        'CONFIG_CDC_ACM_SERIAL_PRODUCT_STRING="MicroPivot-M6 Read Only"',
        "CONFIG_SOC_STM32H723XX=y",
        "CONFIG_CAN=y",
    }
    forbidden = {
        "CONFIG_CAN_SHELL=y",
        "CONFIG_MCU_OTA_CAN=y",
        "CONFIG_MCU_COMM_TRANSPORT_CAN=y",
    }
    if (
        "M6_J2_FIXTURE:BOOL=ON" in cache
        or not {"M6_READONLY:BOOL=ON", "M6_TIMEOUT_SETUP:BOOL=OFF"} <= cache
    ):
        raise ValueError("expected M6_READONLY=ON and M6_TIMEOUT_SETUP=OFF")
    if not required <= config or forbidden & config:
        raise ValueError("expected the MicroPivot-M6 H723 read-only configuration")


def check_symbols(elf, *, trip_check=False):
    table = elf.get_section_by_name(".symtab")
    if table is None:
        raise ValueError("need an unstripped zephyr.elf")
    names = {
        s.name.split(".")[0]
        for s in table.iter_symbols()
        if s["st_info"]["type"] == "STT_FUNC"
    }
    required = {
        "cmd_m6",
        "read_axis",
        "m6_dm_query",
        "m6_dm_read_reply",
        "m6_dm_feedback",
    }
    if trip_check:
        required.update({
            "m6_trip_audit", "m6_path_in_cell", "m6_preview_ascent",
            "m6_position_nearest", "m6_gravity_bare",
        })
    allowed = required | {
        "dm_unpack_feedback",
        "dm_bits_float",
        "dm_parse_milli",
        "m6_plan",
        "m6_tool_parse",
        "m6_tool_model",
        "m6_tool_json",
        "m6_tool_length",
    }
    blocked = {
        name
        for name in names - allowed
        if name.startswith(
            (
                "m6_",
                "dm_",
                "damiao_",
                "motor_",
                "servo_",
                "fixture_",
                "j2_",
                "enable_motor",
                "enable_drive",
            )
        )
        or name in {"setup_timeouts", "write_timeout", "setup_timeouts_checked"}
        or (not trip_check and name in {"timeout_check", "trip_check"})
        or name.startswith(("test_plant_", "wrist_"))
        or "setpoint" in name
        or "actuator" in name
    }
    if blocked or not required <= names:
        raise ValueError(
            f"unexpected functions {sorted(blocked)}, missing {sorted(required - names)}"
        )


def checked_payload(build):
    check_settings(build)
    cache = set((build / "CMakeCache.txt").read_text().splitlines())
    trip_check = "M6_TRIP_CHECK:BOOL=ON" in cache
    payload = verified_image(build, b"MicroPivot-M6 Read Only",
                             lambda elf: check_symbols(elf, trip_check=trip_check))
    if trip_check != (b"trip-check-ro" in payload):
        raise ValueError("read-only profile mismatch")
    return payload


def verified_image(build, product, validate_symbols):
    payload = (build / "zephyr/zephyr.bin").read_bytes()
    if b"set-timeout-100ms" in payload or b"timeout_setup" in payload:
        raise ValueError("maintenance command in application binary")
    return verify_load_segments(build, payload, product, validate_symbols)


def verify_load_segments(build, payload, product, validate_symbols):
    """Shared ELF integrity check after applying each build's command policy."""
    if not 8 <= len(payload) <= SETTINGS - APP or product not in payload:
        raise ValueError("invalid application binary")
    with (build / "zephyr/zephyr.elf").open("rb") as stream:
        elf = ELFFile(stream)
        if elf["e_machine"] != "EM_ARM" or elf["e_type"] != "ET_EXEC":
            raise ValueError("expected an ARM executable")
        validate_symbols(elf)
        # Reconstruct Zephyr's objcopy --gap-fill 0xff output so a stale BIN
        # cannot be signed using another ELF's symbol table.
        image = bytearray(b"\xff" * len(payload))
        end = 0
        for segment in elf.iter_segments("PT_LOAD"):
            if not segment["p_filesz"]:
                continue
            offset = segment["p_paddr"] - APP
            if offset < 0 or offset + segment["p_filesz"] > len(payload):
                raise ValueError("ELF load segment outside APP")
            for section in elf.iter_sections():
                if section["sh_type"] == "SHT_NOBITS" or not segment.section_in_segment(
                    section
                ):
                    continue
                start = offset + section["sh_addr"] - segment["p_vaddr"]
                image[start : start + section["sh_size"]] = section.data()
                end = max(end, start + section["sh_size"])
    if end != len(payload) or image != payload:
        raise ValueError("zephyr.bin does not match the inspected ELF")
    return payload


def app_hex(package, payload, path):
    if package[HEADER_SIZE:] != payload:
        raise ValueError("signed payload changed")
    regions = [(APP, payload), (MANIFEST, package[:HEADER_SIZE])]
    image = IntelHex()
    for start, data in regions:
        image.frombytes(data, offset=start)
    image.write_hex_file(str(path))
    saved = IntelHex(str(path))
    if saved.segments() != [(start, start + len(data)) for start, data in regions]:
        raise ValueError("HEX must contain only APP and manifest")
    for start, data in regions:
        if saved.tobinstr(start=start, size=len(data)) != data:
            raise ValueError(f"HEX mismatch at 0x{start:08x}")


def package_readonly(build, destination, version):
    payload = checked_payload(build)
    stem = "m6-trip-check-ro" if b"trip-check-ro" in payload else "m6-ro"
    package(payload, destination, version, stem)


def package(payload, destination, version, stem):
    if not 1 <= version <= 0xFFFFFFFF:
        raise ValueError("version must be a positive uint32")
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(
            f"choose a new destination directory, {destination} already exists"
        )
    if (
        TARGET.app_base,
        TARGET.app_end,
        TARGET.manifest_address,
        ota20.HEADER.size,
    ) != (
        APP,
        SETTINGS,
        MANIFEST,
        HEADER_SIZE,
    ):
        raise ValueError("unexpected H723 OTA20 layout")
    with TemporaryDirectory() as tmp:
        binary = Path(tmp) / "zephyr.bin"
        signed = Path(tmp) / (stem + ".ota20")
        sparse = Path(tmp) / ("app-manifest.hex" if stem == "m6-ro" else stem + ".hex")
        binary.write_bytes(payload)
        ota20.pack_image(binary, signed, KEY, version, TARGET)
        ota20.inspect_image(signed, KEY, TARGET)
        app_hex(signed.read_bytes(), payload, sparse)
        destination.mkdir()
        for staged in (signed, sparse):
            with (destination / staged.name).open("xb") as output:
                output.write(staged.read_bytes())
    print(
        f"Verified APP and manifest only, no boot or settings records. Saved in {destination}"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Package the MicroPivot-M6 H723 read-only build offline"
    )
    parser.add_argument("build", type=Path, help="Zephyr build directory")
    parser.add_argument(
        "destination",
        type=Path,
        help="new directory for m6-ro.ota20 and app-manifest.hex",
    )
    parser.add_argument(
        "--version", type=int, required=True, help="OTA20 image version"
    )
    args = parser.parse_args()
    try:
        package_readonly(args.build, args.destination, args.version)
    except (
        OSError,
        ValueError,
        ELFError,
        IntelHexError,
        ota20.OtaError,
        ota20.InvalidSignature,
    ) as exc:
        parser.error(str(exc) or type(exc).__name__)

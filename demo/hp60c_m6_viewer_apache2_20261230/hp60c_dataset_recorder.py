#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Desktop HP60C recorder for RGB training data and optional depth streams."""

import os
import sys


# The desktop image has a user-site NumPy version that is incompatible with
# Ubuntu's OpenCV. Restart before importing cv2 or numpy.
if os.environ.get("PYTHONNOUSERSITE") != "1":
    environment = os.environ.copy()
    environment["PYTHONNOUSERSITE"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], environment)

import argparse
import csv
import signal
import queue
import struct
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from camera_exposure import (add_exposure_arguments,validate_exposure_arguments,
                             configure_rgb_exposure,ExposureError)


SDK_HEADER = struct.Struct("<8sIIII")
FRAME_MAGIC = b"HP60FRM\0"
RGB_FRAME = 1
DEPTH_FRAME = 2
CALIBRATION_FRAME = 3


def on_off(value):
    normalized = value.lower()
    if normalized == "on":
        return True
    if normalized == "off":
        return False
    raise argparse.ArgumentTypeError("expected 'on' or 'off'")


def parse_args():
    base_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(
        description="Preview and record HP60C RGB/depth streams on a desktop PC."
    )
    parser.add_argument(
        "--bridge",
        default=str(base_dir / "hp60c_sdk_bridge"),
        help="x86_64 HP60C SDK bridge executable",
    )
    parser.add_argument(
        "--config",
        default=str(
            base_dir
            / "vendor/configurationfiles/hp60c_v2_00_20230704_configEncrypt.json"
        ),
    )
    parser.add_argument(
        "--output-dir",
        default="./hp60c_recordings",
        help="directory for MP4 files and metadata",
    )
    parser.add_argument(
        "--name",
        default="hp60c",
        help="recording name prefix",
    )
    parser.add_argument("--fps", type=float, default=25.0)
    add_exposure_arguments(parser)
    parser.add_argument("--depth-min", type=float, default=200.0)
    parser.add_argument("--depth-max", type=float, default=5000.0)
    parser.add_argument(
        "--save-depth",
        type=on_off,
        choices=(True, False),
        default=True,
        metavar="{on,off}",
        help="save colorized depth MP4 as well as RGB MP4",
    )
    parser.add_argument(
        "--save-raw-depth",
        type=on_off,
        choices=(True, False),
        default=False,
        metavar="{on,off}",
        help="save per-frame raw depth arrays as .npy files",
    )
    parser.add_argument(
        "--record-on-start",
        type=on_off,
        choices=(True, False),
        default=False,
        metavar="{on,off}",
        help="start recording immediately instead of waiting for Space",
    )
    parser.add_argument("--snapshot-dir", default="./hp60c_snapshots")
    return validate_exposure_arguments(parser,parser.parse_args())


def read_exact(pipe, size):
    data = bytearray()
    while len(data) < size:
        chunk = pipe.read(size - len(data))
        if not chunk:
            return None
        data.extend(chunk)
    return bytes(data)


def start_sdk(args):
    configure_rgb_exposure(args)
    read_fd, write_fd = os.pipe()
    process = subprocess.Popen(
        [args.bridge, args.config, str(write_fd)],
        pass_fds=(write_fd,),
    )
    os.close(write_fd)
    return process, os.fdopen(read_fd, "rb", buffering=0)


def stream_packets(pipe):
    while True:
        raw_header = read_exact(pipe, SDK_HEADER.size)
        if raw_header is None:
            return
        magic, frame_type, width, height, size = SDK_HEADER.unpack(raw_header)
        if magic != FRAME_MAGIC or size > 64 * 1024 * 1024:
            raise RuntimeError("invalid frame header from HP60C SDK bridge")
        payload = read_exact(pipe, size)
        if payload is None:
            return
        yield frame_type, width, height, payload


def depth_to_array(payload, width, height):
    pixels = width * height
    if len(payload) == pixels * 2:
        return np.frombuffer(payload, dtype="<u2").reshape(height, width).astype(
            np.float32
        )
    if len(payload) == pixels * 4:
        return np.frombuffer(payload, dtype="<f4").reshape(height, width) * 1000.0
    raise ValueError(f"unexpected depth payload size {len(payload)} for {width}x{height}")


def colorize_depth(depth, minimum, maximum):
    valid = np.isfinite(depth) & (depth >= minimum) & (depth <= maximum)
    scaled = np.zeros(depth.shape, dtype=np.uint8)
    scaled[valid] = np.clip(
        (depth[valid] - minimum) * 255.0 / max(maximum - minimum, 1.0),
        0,
        255,
    ).astype(np.uint8)
    image = cv2.applyColorMap(255 - scaled, cv2.COLORMAP_TURBO)
    image[~valid] = 0
    return image, valid


def decode_rgb(payload, width, height):
    if len(payload) == width * height * 3:
        return np.frombuffer(payload, dtype=np.uint8).reshape(height, width, 3).copy()
    return cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)


def open_writer(path, fps, size):
    path = str(path)
    for codec in ("mp4v", "avc1"):
        writer = cv2.VideoWriter(
            path,
            cv2.VideoWriter_fourcc(*codec),
            fps,
            size,
        )
        if writer.isOpened():
            print(f"opened {path} with codec {codec}", flush=True)
            return writer
        writer.release()
    raise RuntimeError(
        f"cannot open MP4 writer for {path}; install ffmpeg/OpenCV video codecs"
    )


def draw_status(image, text, y, color):
    (width, height), baseline = cv2.getTextSize(
        text, cv2.FONT_HERSHEY_SIMPLEX, 0.58, 2
    )
    cv2.rectangle(
        image,
        (7, y - height - 6),
        (15 + width, y + baseline + 3),
        (0, 0, 0),
        -1,
    )
    cv2.putText(
        image,
        text,
        (11, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        color,
        2,
        cv2.LINE_AA,
    )


def main():
    args = parse_args()
    if args.fps <= 0 or args.depth_max <= args.depth_min or args.depth_min < 0:
        raise SystemExit("invalid fps or depth range")
    if not args.name or Path(args.name).name != args.name or args.name in (".", ".."):
        raise SystemExit("--name must be a plain file name prefix")
    if not os.path.isfile(args.bridge):
        raise SystemExit(f"SDK bridge not found: {args.bridge}")
    if not os.path.isfile(args.config):
        raise SystemExit(f"SDK configuration not found: {args.config}")

    output_dir = Path(args.output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    snapshot_dir = Path(args.snapshot_dir).expanduser().resolve()
    try:
        process, pipe = start_sdk(args)
    except ExposureError as error:
        raise SystemExit(str(error)) from error

    recording = False
    rgb_writer = None
    depth_writer = None
    metadata_file = None
    metadata = None
    raw_depth_dir = None
    session_name = None
    rgb_frame = None
    pending_rgb = None
    depth_view = None
    depth_array = None
    shown = 0
    saved = 0
    started = time.monotonic()
    calibration_payload = None
    interrupted = threading.Event()
    packets = queue.Queue(maxsize=4)

    def read_packets():
        try:
            for packet in stream_packets(pipe):
                while not interrupted.is_set():
                    try:
                        packets.put(packet, timeout=0.1)
                        break
                    except queue.Full:
                        pass
                if interrupted.is_set():
                    return
        except Exception as error:
            packets.put(error)
        finally:
            if not interrupted.is_set():
                packets.put(None)

    def request_stop(*_):
        interrupted.set()
        process.terminate()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    reader = threading.Thread(target=read_packets, daemon=True)
    reader.start()

    def start_recording():
        nonlocal recording, rgb_writer, depth_writer, metadata_file, metadata
        nonlocal raw_depth_dir, session_name, saved
        if recording:
            return
        recording = True
        saved = 0
        session_name = (
            f"{args.name}_{time.strftime('%Y%m%d_%H%M%S')}_{time.time_ns() % 1000000000:09d}"
        )
        metadata_file = open(output_dir / f"{session_name}.csv", "w", newline="")
        metadata = csv.writer(metadata_file)
        metadata.writerow(
            [
                "frame_index",
                "unix_time",
                "rgb_width",
                "rgb_height",
                "depth_width",
                "depth_height",
                "valid_depth_pixels",
                "median_depth_mm",
            ]
        )
        if args.save_raw_depth:
            raw_depth_dir = output_dir / f"{session_name}_depth_raw"
            raw_depth_dir.mkdir(parents=True, exist_ok=True)
        if calibration_payload is not None:
            (output_dir / f"{session_name}_calibration.bin").write_bytes(calibration_payload)
        print(f"recording started: {output_dir / session_name}.mp4", flush=True)

    def stop_recording():
        nonlocal recording, rgb_writer, depth_writer, metadata_file, metadata
        nonlocal raw_depth_dir, pending_rgb
        if not recording:
            return
        recording = False
        pending_rgb = None
        if rgb_writer is not None:
            rgb_writer.release()
            rgb_writer = None
        if depth_writer is not None:
            depth_writer.release()
            depth_writer = None
        if metadata_file is not None:
            metadata_file.flush()
            metadata_file.close()
            metadata_file = None
        metadata = None
        raw_depth_dir = None
        print(f"recording stopped: {saved} paired frames saved", flush=True)

    def handle_key(key):
        if key == ord(" "):
            if recording:
                stop_recording()
            else:
                start_recording()
        elif key == ord("s"):
            snapshot_dir.mkdir(parents=True, exist_ok=True)
            stamp = f"{time.strftime('%Y%m%d_%H%M%S')}_{time.time_ns() % 1000000000:09d}"
            if rgb_frame is not None:
                cv2.imwrite(str(snapshot_dir / f"rgb_{stamp}.jpg"), rgb_frame)
            if depth_view is not None:
                cv2.imwrite(str(snapshot_dir / f"depth_{stamp}.png"), depth_view)
            print(f"snapshot saved in {snapshot_dir}", flush=True)
        return key in (27, ord("q"))

    print(
        "controls: Space=start/stop, s=save snapshot, q/Esc=quit; "
        f"output={output_dir}",
        flush=True,
    )
    if not args.record_on_start:
        print(
            "PREVIEW ONLY: click a preview window and press Space to save video, "
            "or restart with --record-on-start on.",
            flush=True,
        )
    try:
        cv2.namedWindow("HP60C RGB recorder", cv2.WINDOW_NORMAL)
        cv2.namedWindow("HP60C Depth recorder", cv2.WINDOW_NORMAL)
        if args.record_on_start:
            start_recording()
        while not interrupted.is_set():
            try:
                packet = packets.get(timeout=0.02)
            except queue.Empty:
                key = cv2.waitKey(1) & 0xFF
                if handle_key(key):
                    break
                continue
            if packet is None:
                break
            if isinstance(packet, Exception):
                raise packet
            frame_type, width, height, payload = packet
            if frame_type == 4:
                # Never carry an RGB image across SDK callback boundaries.
                pending_rgb = None
            elif frame_type == CALIBRATION_FRAME:
                calibration_payload = payload
                if recording:
                    (output_dir / f"{session_name}_calibration.bin").write_bytes(payload)
                print("HP60C calibration packet received", flush=True)
            elif frame_type == RGB_FRAME:
                rgb_frame = decode_rgb(payload, width, height)
                if rgb_frame is None:
                    continue
                shown += 1
                pending_rgb = (rgb_frame.copy(), width, height)
            elif frame_type == DEPTH_FRAME:
                depth_array = depth_to_array(payload, width, height)
                depth_view, valid = colorize_depth(
                    depth_array, args.depth_min, args.depth_max
                )

                if recording and pending_rgb is not None:
                    rgb_frame_to_save, rgb_width, rgb_height = pending_rgb
                    if rgb_writer is None:
                        session_name = session_name or (
                            f"{args.name}_{time.strftime('%Y%m%d_%H%M%S')}"
                        )
                        rgb_writer = open_writer(
                            output_dir / f"{session_name}.mp4",
                            args.fps,
                            (rgb_width, rgb_height),
                        )
                        if args.save_depth:
                            depth_writer = open_writer(
                                output_dir / f"{session_name}_depth.mp4",
                                args.fps,
                                (width, height),
                            )
                    rgb_writer.write(rgb_frame_to_save)
                    if depth_writer is not None:
                        depth_writer.write(depth_view)
                    finite = depth_array[valid]
                    median = float(np.median(finite)) if finite.size else 0.0
                    frame_index = saved
                    if metadata is not None:
                        metadata.writerow(
                            [
                                frame_index,
                                f"{time.time():.6f}",
                                rgb_width,
                                rgb_height,
                                width,
                                height,
                                int(np.count_nonzero(valid)),
                                f"{median:.3f}",
                            ]
                        )
                    if raw_depth_dir is not None:
                        np.save(raw_depth_dir / f"depth_{frame_index:06d}.npy", depth_array)
                    saved += 1
                    pending_rgb = None

            if rgb_frame is not None:
                rgb_display = rgb_frame.copy()
                elapsed = max(time.monotonic() - started, 1e-6)
                mode = "RECORDING" if recording else "preview"
                draw_status(
                    rgb_display,
                    f"{mode}  camera {shown / elapsed:.1f} fps  saved {saved}",
                    30,
                    (0, 0, 255) if recording else (0, 255, 0),
                )
                if getattr(args,'exposure_status',None)=='unconfirmed':
                    draw_status(rgb_display,'RGB exposure setting NOT confirmed',60,(0,200,255))
                cv2.imshow("HP60C RGB recorder", rgb_display)
            if depth_view is not None:
                depth_display = depth_view.copy()
                mode = "RECORDING" if recording else "preview"
                draw_status(
                    depth_display,
                    f"{mode}  valid {int(np.count_nonzero(valid))}",
                    30,
                    (0, 0, 255) if recording else (0, 255, 0),
                )
                cv2.imshow("HP60C Depth recorder", depth_display)

            key = cv2.waitKey(1) & 0xFF
            if handle_key(key):
                break
    finally:
        interrupted.set()
        stop_recording()
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2)
        reader.join(timeout=2)
        pipe.close()
        cv2.destroyAllWindows()

    if shown == 0:
        raise SystemExit("no RGB frames received from HP60C")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
import argparse
import csv
import json
import struct
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple
import matplotlib.pyplot as plt
import numpy as np
import serial
from scipy.optimize import curve_fit

SOF = 0x5AA5
VERSION = 1
MSG_STATUS = 0x02
MSG_DATA = 0x03
MSG_SUMMARY = 0x04
MSG_ABORT = 0x05
HEADER_FMT = "<HBBHH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
CRC_FMT = "<H"
CRC_SIZE = struct.calcsize(CRC_FMT)
STATUS_FMT = "<IIIHHHHHHfff"
SUMMARY_FMT = "<IIIHHfff"
SAMPLE_FMT = "<IHfffffH"
DATA_PREFIX_FMT = "<HH"
DATA_PREFIX_SIZE = struct.calcsize(DATA_PREFIX_FMT)
SAMPLE_SIZE = struct.calcsize(SAMPLE_FMT)
COMPLETE_STATES = {6, 7}
RTT_CHANNEL_HINT = "ident_bin"


@dataclass
class StatusFrame:
    ident_type: int
    state: int
    abort_reason: int
    sample_count: int
    cfg_seq: int
    settle_time_ms: int
    sample_time_ms: int
    sample_decimation: int
    step_index: int
    pitch_ref_deg: float
    pitch_meas_deg: float
    pitch_rate_deg_s: float


@dataclass
class SummaryFrame:
    ident_type: int
    final_state: int
    abort_reason: int
    sample_count: int
    cfg_seq: int
    start_deg: float
    end_deg: float
    step_deg: float
    aborted: bool


@dataclass
class Sample:
    t_ms: int
    step_index: int
    pitch_ref_deg: float
    pitch_meas_deg: float
    pitch_rate_deg_s: float
    pitch_up_joint_deg: float
    pitch_up_cmd: float
    state_flags: int


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


class FrameBuffer:
    def __init__(self) -> None:
        self.buffer = bytearray()

    def feed(self, data: bytes) -> None:
        if data:
            self.buffer.extend(data)

    def extract_frame(self) -> Optional[Tuple[int, bytes, bytes]]:
        while len(self.buffer) >= HEADER_SIZE:
            sof, version, msg_type, seq, payload_len = struct.unpack_from(HEADER_FMT, self.buffer, 0)
            if sof != SOF or version != VERSION:
                del self.buffer[0]
                continue
            total_len = HEADER_SIZE + payload_len + CRC_SIZE
            if len(self.buffer) < total_len:
                return None
            frame = bytes(self.buffer[:total_len])
            del self.buffer[:total_len]
            recv_crc, = struct.unpack_from(CRC_FMT, frame, HEADER_SIZE + payload_len)
            calc_crc = crc16(frame[:HEADER_SIZE + payload_len])
            if recv_crc != calc_crc:
                continue
            payload = frame[HEADER_SIZE:HEADER_SIZE + payload_len]
            return msg_type, payload, frame
        return None


class SerialFrameReader:
    def __init__(self, ser: serial.Serial):
        self.ser = ser
        self.frame_buffer = FrameBuffer()

    def read_frame(self, timeout_s: float = 1.0) -> Optional[Tuple[int, bytes, bytes]]:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            frame = self.frame_buffer.extract_frame()
            if frame is not None:
                return frame
            chunk = self.ser.read(256)
            if chunk:
                self.frame_buffer.feed(chunk)
        return self.frame_buffer.extract_frame()


def parse_frames_from_bytes(data: bytes) -> Tuple[List[Tuple[int, bytes]], List[bytes]]:
    parser = FrameBuffer()
    parser.feed(data)
    frames: List[Tuple[int, bytes]] = []
    raw_frames: List[bytes] = []
    while True:
        frame = parser.extract_frame()
        if frame is None:
            break
        msg_type, payload, raw = frame
        frames.append((msg_type, payload))
        raw_frames.append(raw)
    return frames, raw_frames


def read_rtt_dump(dump_path: Path) -> Tuple[List[Sample], Optional[SummaryFrame], List[StatusFrame], List[bytes]]:
    data = dump_path.read_bytes()
    frames, raw_frames = parse_frames_from_bytes(data)
    statuses: List[StatusFrame] = []
    samples: List[Sample] = []
    summary: Optional[SummaryFrame] = None
    for msg_type, payload in frames:
        if msg_type == MSG_STATUS:
            statuses.append(parse_status(payload))
        elif msg_type == MSG_DATA:
            samples.extend(parse_data(payload))
        elif msg_type == MSG_SUMMARY:
            summary = parse_summary(payload, aborted=False)
        elif msg_type == MSG_ABORT:
            summary = parse_summary(payload, aborted=True)
    return samples, summary, statuses, raw_frames


def save_raw_frames(raw_frames: Iterable[bytes], out_path: Path) -> None:
    with out_path.open("wb") as f:
        for frame in raw_frames:
            f.write(frame)


def read_identification_serial(port: str, baudrate: int, timeout_s: float) -> Tuple[List[Sample], Optional[SummaryFrame], List[StatusFrame], List[bytes]]:
    statuses: List[StatusFrame] = []
    samples: List[Sample] = []
    raw_frames: List[bytes] = []
    summary: Optional[SummaryFrame] = None
    with serial.Serial(port=port, baudrate=baudrate, timeout=0.1) as ser:
        reader = SerialFrameReader(ser)
        start = time.time()
        last_log = 0.0
        while time.time() - start < timeout_s:
            frame = reader.read_frame(timeout_s=0.5)
            if frame is None:
                continue
            msg_type, payload, raw = frame
            raw_frames.append(raw)
            if msg_type == MSG_STATUS:
                status = parse_status(payload)
                statuses.append(status)
                if time.time() - last_log > 1.0:
                    print(f"status: state={status.state} samples={status.sample_count} pitch={status.pitch_meas_deg:.2f} rate={status.pitch_rate_deg_s:.2f}")
                    last_log = time.time()
            elif msg_type == MSG_DATA:
                samples.extend(parse_data(payload))
            elif msg_type == MSG_SUMMARY:
                summary = parse_summary(payload, aborted=False)
                print(f"complete: samples={summary.sample_count}")
            elif msg_type == MSG_ABORT:
                summary = parse_summary(payload, aborted=True)
                print(f"abort: reason={summary.abort_reason} samples={summary.sample_count}")
            if summary is not None and len(samples) >= summary.sample_count:
                break
    return samples, summary, statuses, raw_frames


def read_identification(source_serial: Optional[str], baudrate: int, timeout_s: float, rtt_dump: Optional[Path]) -> Tuple[List[Sample], Optional[SummaryFrame], List[StatusFrame], List[bytes]]:
    if source_serial:
        return read_identification_serial(source_serial, baudrate, timeout_s)
    if rtt_dump is not None:
        return read_rtt_dump(rtt_dump)
    raise ValueError("Either source_serial or rtt_dump must be provided.")


def parse_status(payload: bytes) -> StatusFrame:
    values = struct.unpack(STATUS_FMT, payload)
    return StatusFrame(*values)


def parse_summary(payload: bytes, aborted: bool) -> SummaryFrame:
    values = struct.unpack(SUMMARY_FMT, payload)
    return SummaryFrame(*values, aborted=aborted)


def parse_data(payload: bytes) -> List[Sample]:
    start_index, count = struct.unpack_from(DATA_PREFIX_FMT, payload, 0)
    samples: List[Sample] = []
    offset = DATA_PREFIX_SIZE
    for _ in range(count):
        fields = struct.unpack_from(SAMPLE_FMT, payload, offset)
        samples.append(Sample(*fields))
        offset += SAMPLE_SIZE
    return samples


def save_raw_csv(samples: Iterable[Sample], csv_path: Path) -> None:
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "t_ms",
            "step_index",
            "pitch_ref_deg",
            "pitch_meas_deg",
            "pitch_rate_deg_s",
            "pitch_up_joint_deg",
            "pitch_up_cmd",
            "state_flags",
        ])
        for s in samples:
            writer.writerow([
                s.t_ms,
                s.step_index,
                s.pitch_ref_deg,
                s.pitch_meas_deg,
                s.pitch_rate_deg_s,
                s.pitch_up_joint_deg,
                s.pitch_up_cmd,
                s.state_flags,
            ])


def aggregate_steps(samples: List[Sample], max_rate_deg_s: float) -> Tuple[np.ndarray, np.ndarray, List[Dict[str, float]]]:
    grouped: Dict[int, List[Sample]] = {}
    for s in samples:
        if abs(s.pitch_rate_deg_s) <= max_rate_deg_s:
            grouped.setdefault(s.step_index, []).append(s)

    thetas: List[float] = []
    cmds: List[float] = []
    rows: List[Dict[str, float]] = []
    for step in sorted(grouped):
        items = grouped[step]
        if not items:
            continue
        theta = float(np.mean([x.pitch_meas_deg for x in items]))
        cmd = float(np.mean([x.pitch_up_cmd for x in items]))
        rows.append({
            "step_index": step,
            "theta_deg": theta,
            "u_hold": cmd,
            "sample_count": len(items),
            "pitch_ref_deg": float(np.mean([x.pitch_ref_deg for x in items])),
            "pitch_rate_deg_s_abs_mean": float(np.mean([abs(x.pitch_rate_deg_s) for x in items])),
        })
        thetas.append(theta)
        cmds.append(cmd)
    return np.array(thetas), np.array(cmds), rows


def model(theta_deg: np.ndarray, a: float, b: float, c: float) -> np.ndarray:
    theta_rad = np.deg2rad(theta_deg)
    return a * np.sin(theta_rad) + b * np.cos(theta_rad) + c


def fit_model(theta_deg: np.ndarray, u_hold: np.ndarray) -> Dict[str, float]:
    popt, _ = curve_fit(model, theta_deg, u_hold, p0=[1.0, 0.0, 0.0])
    a, b, c = popt
    k_g = float(np.hypot(a, b))
    theta_0 = float(np.rad2deg(np.arctan2(b, a)))
    residual = u_hold - model(theta_deg, *popt)
    return {
        "a": float(a),
        "b": float(b),
        "c": float(c),
        "k_g": k_g,
        "theta_0_deg": theta_0,
        "bias": float(c),
        "rmse": float(np.sqrt(np.mean(residual ** 2))) if len(residual) else 0.0,
    }


def save_step_csv(rows: List[Dict[str, float]], csv_path: Path) -> None:
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["step_index", "theta_deg", "u_hold", "sample_count", "pitch_ref_deg", "pitch_rate_deg_s_abs_mean"])
        writer.writeheader()
        writer.writerows(rows)


def plot_results(samples: List[Sample], theta_deg: np.ndarray, u_hold: np.ndarray, fit: Dict[str, float], out_path: Path) -> None:
    fig, axes = plt.subplots(4, 1, figsize=(10, 14))
    t = np.array([s.t_ms for s in samples]) / 1000.0
    pitch_ref = np.array([s.pitch_ref_deg for s in samples])
    pitch_meas = np.array([s.pitch_meas_deg for s in samples])
    pitch_rate = np.array([s.pitch_rate_deg_s for s in samples])

    axes[0].plot(t, pitch_ref, label="pitch_ref")
    axes[0].plot(t, pitch_meas, label="pitch_meas")
    axes[0].set_xlabel("time [s]")
    axes[0].set_ylabel("deg")
    axes[0].legend()
    axes[0].grid(True)

    axes[1].plot(t, pitch_rate, label="pitch_rate_deg_s")
    axes[1].set_xlabel("time [s]")
    axes[1].set_ylabel("deg/s")
    axes[1].legend()
    axes[1].grid(True)

    theta_dense = np.linspace(np.min(theta_deg), np.max(theta_deg), 400)
    fit_curve = model(theta_dense, fit["a"], fit["b"], fit["c"])
    fit_points = model(theta_deg, fit["a"], fit["b"], fit["c"])
    residual = u_hold - fit_points
    axes[2].scatter(theta_deg, u_hold, label="mean samples")
    axes[2].plot(theta_dense, fit_curve, label="fit")
    axes[2].set_xlabel("theta [deg]")
    axes[2].set_ylabel("u_hold")
    axes[2].legend()
    axes[2].grid(True)

    axes[3].scatter(theta_deg, residual, label="residual")
    axes[3].axhline(0.0, color="k", linewidth=1.0)
    axes[3].set_xlabel("theta [deg]")
    axes[3].set_ylabel("residual")
    axes[3].legend()
    axes[3].grid(True)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Read upper-pitch gravity identification data from USART6/VOFA or RTT dump and fit gravity compensation.")
    parser.add_argument("--serial", help="Serial port, e.g. COM6")
    parser.add_argument("--rtt-dump", help=f"RTT binary dump file captured from channel {RTT_CHANNEL_HINT}")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument("--stable-rate-threshold", type=float, default=2.0, help="Only use near-steady samples below this absolute rate.")
    parser.add_argument("--output-dir", default="ident_output")
    args = parser.parse_args()

    if bool(args.serial) == bool(args.rtt_dump):
        raise SystemExit("Specify exactly one of --serial or --rtt-dump.")

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    samples, summary, statuses, raw_frames = read_identification(
        source_serial=args.serial,
        baudrate=args.baudrate,
        timeout_s=args.timeout,
        rtt_dump=None if args.rtt_dump is None else Path(args.rtt_dump),
    )
    if not samples:
        raise SystemExit("No samples received.")

    raw_bin = out_dir / "pitch_gravity_frames.bin"
    save_raw_frames(raw_frames, raw_bin)

    raw_csv = out_dir / "pitch_gravity_raw.csv"
    save_raw_csv(samples, raw_csv)

    theta_deg, u_hold, rows = aggregate_steps(samples, args.stable_rate_threshold)
    if len(theta_deg) < 3:
        raise SystemExit("Not enough steady step points for fitting.")

    step_csv = out_dir / "pitch_gravity_step_mean.csv"
    save_step_csv(rows, step_csv)

    fit = fit_model(theta_deg, u_hold)
    fit_json = out_dir / "pitch_gravity_fit.json"
    fit_json.write_text(json.dumps({
        "fit": fit,
        "summary": None if summary is None else summary.__dict__,
        "status_count": len(statuses),
        "sample_count": len(samples),
        "stable_rate_threshold": args.stable_rate_threshold,
        "raw_frame_count": len(raw_frames),
        "input": {
            "serial": args.serial,
            "rtt_dump": args.rtt_dump,
            "baudrate": args.baudrate,
        },
    }, indent=2, ensure_ascii=False), encoding="utf-8")

    plot_results(samples, theta_deg, u_hold, fit, out_dir / "pitch_gravity_fit.png")

    print("done")
    print(f"raw bin: {raw_bin}")
    print(f"raw csv: {raw_csv}")
    print(f"step csv: {step_csv}")
    print(f"fit json: {fit_json}")
    print(json.dumps(fit, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Closed-loop step response benchmark for foldable-sentry bottom_yaw.

Publishes bidirectional step targets to /gimbal/bottom_yaw/step_test_target,
auto-enables value_broadcaster forwarding for bottom_yaw signals, records
samples to CSV, and computes quantitative response metrics:
  - Rise time (10% -> 90%, ms)
  - Settling time (stays within +/- settle_deg, ms)
  - Overshoot (% and deg)
  - Steady-state angle error (deg)
  - Steady-state velocity & torque RMS (jitter indicator)
  - Peak |control_torque| (N*m)

Also supports offline re-analysis via --csv <file>.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import List, Optional, Sequence

import numpy as np


def wrap_to_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def wrap_to_pi_array(angles: np.ndarray) -> np.ndarray:
    return (angles + np.pi) % (2.0 * np.pi) - np.pi


@dataclass
class StepMetrics:
    step_id: int
    step_deg: float
    rise_ms: float
    settle_ms: float
    overshoot_pct: float
    overshoot_deg: float
    ss_err_deg: float
    ss_vel_rms: float
    ss_torque_rms: float
    peak_torque: float


def compute_step_metrics(
    t: np.ndarray,
    step_ids: np.ndarray,
    targets: np.ndarray,
    angles: np.ndarray,
    velocities: np.ndarray,
    torques: np.ndarray,
    settle_deg: float,
) -> List[StepMetrics]:
    results: List[StepMetrics] = []
    settle_rad = math.radians(settle_deg)

    unique_steps = sorted(int(s) for s in np.unique(step_ids) if int(s) > 0)
    for sid in unique_steps:
        mask = step_ids == sid
        if np.count_nonzero(mask) < 10:
            continue

        ts = t[mask]
        ts = ts - ts[0]
        tgt = float(targets[mask][0])
        ang = angles[mask]
        vel = velocities[mask]
        trq = torques[mask]

        prev_mask = step_ids == (sid - 1)
        if np.any(prev_mask):
            start_angle = float(angles[prev_mask][-1])
        else:
            start_angle = float(ang[0])

        step_rad = wrap_to_pi(tgt - start_angle)
        if abs(step_rad) < math.radians(2.0):
            continue

        sign = 1.0 if step_rad >= 0.0 else -1.0
        amp = abs(step_rad)
        progress = sign * wrap_to_pi_array(ang - start_angle)
        err = np.abs(wrap_to_pi_array(tgt - ang))

        idx_10 = np.flatnonzero(progress >= 0.1 * amp)
        idx_90 = np.flatnonzero(progress >= 0.9 * amp)
        if idx_10.size > 0 and idx_90.size > 0 and idx_90[0] >= idx_10[0]:
            rise_ms = float((ts[idx_90[0]] - ts[idx_10[0]]) * 1e3)
        else:
            rise_ms = float("nan")

        outside = np.flatnonzero(err > settle_rad)
        if outside.size == 0:
            settle_ms = 0.0
        elif outside[-1] + 1 < ts.size:
            settle_ms = float(ts[outside[-1] + 1] * 1e3)
        else:
            settle_ms = float("nan")

        peak_progress = float(np.max(progress))
        overshoot_rad = max(0.0, peak_progress - amp)
        overshoot_pct = 100.0 * overshoot_rad / amp
        overshoot_deg = math.degrees(overshoot_rad)

        ss_start = int(0.7 * ts.size)
        ss_err_deg = math.degrees(float(np.mean(err[ss_start:])))
        ss_vel_rms = float(np.sqrt(np.mean(vel[ss_start:] ** 2)))
        ss_trq_dev = trq[ss_start:] - float(np.mean(trq[ss_start:]))
        ss_torque_rms = float(np.sqrt(np.mean(ss_trq_dev ** 2)))
        peak_torque = float(np.max(np.abs(trq)))

        results.append(
            StepMetrics(
                step_id=sid,
                step_deg=math.degrees(step_rad),
                rise_ms=rise_ms,
                settle_ms=settle_ms,
                overshoot_pct=overshoot_pct,
                overshoot_deg=overshoot_deg,
                ss_err_deg=ss_err_deg,
                ss_vel_rms=ss_vel_rms,
                ss_torque_rms=ss_torque_rms,
                peak_torque=peak_torque,
            )
        )
    return results


def print_report(metrics: Sequence[StepMetrics], settle_deg: float) -> None:
    if not metrics:
        print("[WARN] No valid steps found to analyze.")
        return

    print(f"\n================ Bottom-Yaw Step Response (settle +/-{settle_deg:.1f} deg) ================")
    print(
        f"{'Step':>4} {'Cmd(deg)':>9} {'Rise(ms)':>9} {'Settle(ms)':>11} "
        f"{'Overshoot':>10} {'SS Err':>8} {'VelRMS':>8} {'TrqRMS':>8} {'PeakTrq':>8}"
    )
    for m in metrics:
        rise_s = f"{m.rise_ms:9.1f}" if math.isfinite(m.rise_ms) else f"{'N/A':>9}"
        settle_s = f"{m.settle_ms:11.1f}" if math.isfinite(m.settle_ms) else f"{'N/A':>11}"
        print(
            f"{m.step_id:>4} {m.step_deg:>+9.1f} {rise_s} {settle_s} "
            f"{m.overshoot_pct:>8.1f}% {m.ss_err_deg:>6.2f}° "
            f"{m.ss_vel_rms:>8.3f} {m.ss_torque_rms:>8.3f} {m.peak_torque:>8.2f}"
        )

    def mean_finite(vals: Sequence[float]) -> float:
        finite = [v for v in vals if math.isfinite(v)]
        return float(np.mean(finite)) if finite else float("nan")

    avg_rise = mean_finite([m.rise_ms for m in metrics])
    avg_settle = mean_finite([m.settle_ms for m in metrics])
    avg_os = mean_finite([m.overshoot_pct for m in metrics])
    avg_ss = mean_finite([m.ss_err_deg for m in metrics])
    avg_vrms = mean_finite([m.ss_vel_rms for m in metrics])
    avg_trms = mean_finite([m.ss_torque_rms for m in metrics])
    max_trq = float(np.max([m.peak_torque for m in metrics]))

    print("-" * 82)
    print(
        f"{'AVG':>4} {'':>9} {avg_rise:>9.1f} {avg_settle:>11.1f} "
        f"{avg_os:>8.1f}% {avg_ss:>6.2f}° {avg_vrms:>8.3f} {avg_trms:>8.3f} {max_trq:>8.2f}"
    )
    print("==================================================================================\n")


def save_plot(
    plot_path: Path,
    t: np.ndarray,
    targets: np.ndarray,
    angles: np.ndarray,
    velocities: np.ndarray,
    torques: np.ndarray,
) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[INFO] matplotlib not installed; skipped PNG plot.")
        return

    base = float(targets[0])
    tgt_deg = np.degrees(wrap_to_pi_array(targets - base))
    ang_deg = np.degrees(wrap_to_pi_array(angles - base))

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].plot(t, tgt_deg, "--", label="Target (deg)", linewidth=1.2)
    axes[0].plot(t, ang_deg, label="Actual world yaw (deg)", linewidth=1.2)
    axes[0].set_ylabel("Angle (deg)")
    axes[0].set_title("Bottom-Yaw Closed-Loop Step Response")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend()

    axes[1].plot(t, velocities, linewidth=1.0)
    axes[1].set_ylabel("Velocity (rad/s)")
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(t, torques, linewidth=1.0)
    axes[2].set_ylabel("Control Torque (N*m)")
    axes[2].set_xlabel("Elapsed Time (s)")
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)
    print(f"Saved plot to {plot_path}")


def load_csv(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
    if not rows:
        raise ValueError(f"Empty CSV: {path}")

    t = np.array([float(r["elapsed_s"]) for r in rows], dtype=float)
    step_ids = np.array([int(r["step_id"]) for r in rows], dtype=int)
    targets = np.array([float(r["target_angle"]) for r in rows], dtype=float)
    angles = np.array([float(r["world_angle"]) for r in rows], dtype=float)
    velocities = np.array([float(r["velocity"]) for r in rows], dtype=float)
    torques = np.array([float(r["control_torque"]) for r in rows], dtype=float)
    return t, step_ids, targets, angles, velocities, torques


def run_online(args: argparse.Namespace) -> None:
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64

    class StepTester(Node):
        def __init__(self) -> None:
            super().__init__("bottom_yaw_step_tester")
            qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)

            self.latest_angle = math.nan
            self.latest_error = math.nan
            self.latest_vel = math.nan
            self.latest_torque = math.nan
            self.last_angle_t = 0.0
            self.last_vel_t = 0.0
            self.last_torque_t = 0.0

            self.recording = False
            self.t0 = 0.0
            self.current_step_id = 0
            self.current_target = math.nan
            self.records: List[tuple[float, int, float, float, float, float, float]] = []

            self.create_subscription(Float64, args.angle_topic, self._on_angle, qos)
            self.create_subscription(Float64, args.error_topic, self._on_error, qos)
            self.create_subscription(Float64, args.velocity_topic, self._on_vel, qos)
            self.create_subscription(Float64, args.torque_topic, self._on_torque, qos)
            self.target_pub = self.create_publisher(Float64, args.target_topic, qos)

            self._orig_forward_list: Optional[List[str]] = None
            self._vb_set_client = None

        def _on_angle(self, msg: Float64) -> None:
            now = time.monotonic()
            self.latest_angle = wrap_to_pi(float(msg.data))
            self.last_angle_t = now
            if self.recording and math.isfinite(self.current_target):
                self.records.append(
                    (
                        now - self.t0,
                        self.current_step_id,
                        self.current_target,
                        self.latest_angle,
                        self.latest_error,
                        self.latest_vel,
                        self.latest_torque,
                    )
                )

        def _on_error(self, msg: Float64) -> None:
            self.latest_error = float(msg.data)

        def _on_vel(self, msg: Float64) -> None:
            self.latest_vel = float(msg.data)
            self.last_vel_t = time.monotonic()

        def _on_torque(self, msg: Float64) -> None:
            self.latest_torque = float(msg.data)
            self.last_torque_t = time.monotonic()

        def publish_target(self, angle: float) -> None:
            msg = Float64()
            msg.data = float(angle)
            self.target_pub.publish(msg)

        def data_fresh(self, max_age: float = 0.5) -> bool:
            now = time.monotonic()
            return (
                (now - self.last_angle_t) <= max_age
                and (now - self.last_vel_t) <= max_age
                and (now - self.last_torque_t) <= max_age
                and math.isfinite(self.latest_angle)
                and math.isfinite(self.latest_vel)
                and math.isfinite(self.latest_torque)
            )

        def _set_forward_list(self, topics: List[str]) -> None:
            if self._vb_set_client is None:
                return
            param = Parameter()
            param.name = "forward_list"
            param.value = ParameterValue(
                type=ParameterType.PARAMETER_STRING_ARRAY,
                string_array_value=topics,
            )
            req = SetParameters.Request()
            req.parameters = [param]
            fut = self._vb_set_client.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)

        def setup_value_broadcaster(self, topics: Sequence[str]) -> None:
            node_name = args.broadcaster_node.rstrip("/")
            get_cli = self.create_client(GetParameters, f"{node_name}/get_parameters")
            set_cli = self.create_client(SetParameters, f"{node_name}/set_parameters")
            if not get_cli.wait_for_service(timeout_sec=2.0) or not set_cli.wait_for_service(
                timeout_sec=2.0
            ):
                print(
                    f"[WARN] Service under {node_name} not available; assuming topics are "
                    "already forwarded."
                )
                return

            req = GetParameters.Request()
            req.names = ["forward_list"]
            fut = get_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            if not fut.done() or fut.result() is None or not fut.result().values:
                print("[WARN] Failed to read forward_list from value_broadcaster.")
                return

            current = list(fut.result().values[0].string_array_value)
            self._orig_forward_list = current
            self._vb_set_client = set_cli

            merged = list(current)
            for topic in topics:
                if topic not in merged:
                    merged.append(topic)
            if merged != current:
                self._set_forward_list(merged)
                print(f"Enabled value_broadcaster topics: {', '.join(topics)}")

        def restore_value_broadcaster(self) -> None:
            if self._orig_forward_list is None or self._vb_set_client is None:
                return
            self._set_forward_list(self._orig_forward_list)
            print("Restored value_broadcaster forward_list.")

        def hold_target(self, step_id: int, target_angle: float, duration_s: float) -> None:
            self.current_step_id = step_id
            self.current_target = target_angle
            end_t = time.monotonic() + duration_s
            next_pub = 0.0
            while time.monotonic() < end_t:
                now = time.monotonic()
                if now >= next_pub:
                    self.publish_target(target_angle)
                    next_pub = now + 0.02
                rclpy.spin_once(self, timeout_sec=0.005)

    rclpy.init()
    node = StepTester()
    topics = [args.angle_topic, args.error_topic, args.velocity_topic, args.torque_topic]

    try:
        node.setup_value_broadcaster(topics)
        print("Waiting for bottom_yaw telemetry (make sure robot is enabled & unfolded)...")
        deadline = time.monotonic() + 10.0
        while not node.data_fresh() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        if not node.data_fresh():
            print("[ERROR] Timed out waiting for bottom_yaw topics.", file=sys.stderr)
            sys.exit(1)

        base_angle = node.latest_angle
        step_rad = math.radians(args.step_deg)
        print(
            f"Starting step test around {math.degrees(base_angle):.1f} deg: "
            f"+/-{args.step_deg:.1f} deg, {args.cycles} cycle(s), hold {args.hold_sec:.2f} s"
        )

        node.t0 = time.monotonic()
        node.recording = True
        node.hold_target(0, base_angle, 0.5)

        step_id = 1
        for _ in range(args.cycles):
            for offset in (step_rad, 0.0, -step_rad, 0.0):
                target = wrap_to_pi(base_angle + offset)
                node.hold_target(step_id, target, args.hold_sec)
                step_id += 1

        node.recording = False
        # Release test target cleanly with NaN
        node.publish_target(math.nan)
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        node.recording = False
        try:
            node.publish_target(math.nan)
        except Exception:
            pass
        node.restore_value_broadcaster()
        node.destroy_node()
        rclpy.shutdown()

    if len(node.records) < 20:
        print("[ERROR] Too few samples recorded.", file=sys.stderr)
        sys.exit(1)

    csv_path = (
        Path(args.save_csv)
        if args.save_csv
        else Path(f"/tmp/bottom_yaw_step_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
    )
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "elapsed_s",
                "step_id",
                "target_angle",
                "world_angle",
                "control_angle_error",
                "velocity",
                "control_torque",
            ]
        )
        for rec in node.records:
            writer.writerow(
                [
                    f"{rec[0]:.6f}",
                    rec[1],
                    f"{rec[2]:.6f}",
                    f"{rec[3]:.6f}",
                    f"{rec[4]:.6f}",
                    f"{rec[5]:.6f}",
                    f"{rec[6]:.6f}",
                ]
            )
    print(f"Saved {len(node.records)} samples to {csv_path}")

    arr_t = np.array([r[0] for r in node.records], dtype=float)
    arr_sid = np.array([r[1] for r in node.records], dtype=int)
    arr_tgt = np.array([r[2] for r in node.records], dtype=float)
    arr_ang = np.array([r[3] for r in node.records], dtype=float)
    arr_vel = np.array([r[5] for r in node.records], dtype=float)
    arr_trq = np.array([r[6] for r in node.records], dtype=float)

    metrics = compute_step_metrics(
        arr_t, arr_sid, arr_tgt, arr_ang, arr_vel, arr_trq, args.settle_deg
    )
    print_report(metrics, args.settle_deg)

    if args.plot:
        save_plot(Path(args.plot), arr_t, arr_tgt, arr_ang, arr_vel, arr_trq)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Closed-loop step response benchmark for bottom_yaw."
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=None,
        help="Offline mode: analyze an existing CSV instead of running on robot.",
    )
    parser.add_argument(
        "--step-deg",
        type=float,
        default=30.0,
        help="Step amplitude in degrees (default: 30.0).",
    )
    parser.add_argument(
        "--hold-sec",
        type=float,
        default=1.2,
        help="Hold duration per step in seconds (default: 1.2).",
    )
    parser.add_argument(
        "--cycles",
        type=int,
        default=2,
        help="Number of bidirectional (+step, 0, -step, 0) cycles (default: 2).",
    )
    parser.add_argument(
        "--settle-deg",
        type=float,
        default=1.5,
        help="Settling band in degrees (default: 1.5).",
    )
    parser.add_argument(
        "--save-csv",
        type=str,
        default=None,
        help="Path to save recorded CSV (default: /tmp/bottom_yaw_step_<timestamp>.csv).",
    )
    parser.add_argument(
        "--plot",
        type=str,
        default="/tmp/bottom_yaw_step_report.png",
        help="Path to save PNG plot (pass empty string to skip).",
    )
    parser.add_argument("--broadcaster-node", type=str, default="/value_broadcaster")
    parser.add_argument("--target-topic", type=str, default="/gimbal/bottom_yaw/step_test_target")
    parser.add_argument("--angle-topic", type=str, default="/gimbal/bottom_yaw/world_angle")
    parser.add_argument("--error-topic", type=str, default="/gimbal/yaw/control_angle_error")
    parser.add_argument("--velocity-topic", type=str, default="/gimbal/bottom_yaw/velocity")
    parser.add_argument("--torque-topic", type=str, default="/gimbal/bottom_yaw/control_torque")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.csv is not None:
        t, sid, tgt, ang, vel, trq = load_csv(args.csv)
        metrics = compute_step_metrics(t, sid, tgt, ang, vel, trq, args.settle_deg)
        print_report(metrics, args.settle_deg)
        if args.plot:
            save_plot(Path(args.plot), t, tgt, ang, vel, trq)
    else:
        run_online(args)


if __name__ == "__main__":
    main()

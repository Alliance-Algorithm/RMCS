#!/usr/bin/env python3
"""Automatic pitch gravity-compensation calibration and fitting script.

Modes:
  1. Auto sweep (default): publishes target pitch angles to
     /gimbal/pitch/gravity_test_target (round-trip to cancel static friction),
     auto-enables value_broadcaster forwarding for pitch topics, records steady
     samples at each angle, and fits:
         tau(theta) = gain * sin(theta - phase)
  2. Manual online (--manual): subscribes to pitch topics without publishing
     targets; move pitch manually with the remote controller and press Ctrl+C.
  3. Offline CSV (--csv <file>): fits from a CSV saved by this script or by
     StaticTorqueTestController.
"""

import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class SamplePoint:
    target_angle: float
    direction: str
    pitch_angle: float
    pitch_torque: float
    sample_count: int


def fit_gravity_model(
    angles: np.ndarray, torques: np.ndarray
) -> Tuple[float, float, float, float, float]:
    """Fit tau = gain * sin(theta - phase) via linear least squares."""
    if len(angles) < 2:
        raise ValueError("Need at least 2 sample points to fit gain and phase.")

    design = np.column_stack([np.sin(angles), np.cos(angles)])
    coeff, _, _, _ = np.linalg.lstsq(design, torques, rcond=None)
    a_coef, b_coef = float(coeff[0]), float(coeff[1])

    gain = math.hypot(a_coef, b_coef)
    phase = math.atan2(-b_coef, a_coef)

    pred = gain * np.sin(angles - phase)
    residual = torques - pred
    rmse = float(np.sqrt(np.mean(residual ** 2)))
    max_err = float(np.max(np.abs(residual)))
    ss_tot = float(np.sum((torques - np.mean(torques)) ** 2))
    r2 = 1.0 - float(np.sum(residual ** 2)) / ss_tot if ss_tot > 1e-12 else 1.0
    return gain, phase, rmse, max_err, r2


def bin_samples(
    angles: np.ndarray, torques: np.ndarray, bin_size: float
) -> Tuple[np.ndarray, np.ndarray]:
    """Average samples inside uniform angle bins to balance weights."""
    if bin_size <= 0.0 or len(angles) == 0:
        return angles, torques

    bins = np.round(angles / bin_size).astype(int)
    binned_angles = []
    binned_torques = []
    for bin_id in np.unique(bins):
        mask = bins == bin_id
        binned_angles.append(float(np.mean(angles[mask])))
        binned_torques.append(float(np.mean(torques[mask])))
    return np.asarray(binned_angles, dtype=float), np.asarray(binned_torques, dtype=float)


def save_csv(path: str, points: Sequence[SamplePoint]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "target_angle",
                "direction",
                "/gimbal/pitch/angle",
                "/gimbal/pitch/control_torque",
                "sample_count",
            ]
        )
        for point in points:
            writer.writerow(
                [
                    f"{point.target_angle:.6f}",
                    point.direction,
                    f"{point.pitch_angle:.6f}",
                    f"{point.pitch_torque:.6f}",
                    point.sample_count,
                ]
            )
    print(f"Saved {len(points)} sample points to {path}")


def load_csv(
    path: str, angle_col: Optional[str], torque_col: Optional[str]
) -> Tuple[np.ndarray, np.ndarray]:
    with open(path, "r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"CSV file '{path}' has no header row.")

        angle_candidates = (
            [angle_col]
            if angle_col
            else ["/gimbal/pitch/angle", "pitch_angle", "angle"]
        )
        torque_candidates = (
            [torque_col]
            if torque_col
            else [
                "/gimbal/pitch/control_torque",
                "/gimbal/pitch/torque",
                "pitch_torque",
                "control_torque",
                "torque",
            ]
        )

        resolved_angle = next((c for c in angle_candidates if c in reader.fieldnames), None)
        resolved_torque = next((c for c in torque_candidates if c in reader.fieldnames), None)
        if resolved_angle is None or resolved_torque is None:
            raise ValueError(
                f"Cannot find angle/torque columns in {reader.fieldnames}. "
                "Specify --angle-col and --torque-col explicitly."
            )

        angles: List[float] = []
        torques: List[float] = []
        for row in reader:
            try:
                angle = float(row[resolved_angle])
                torque = float(row[resolved_torque])
            except (KeyError, TypeError, ValueError):
                continue
            if math.isfinite(angle) and math.isfinite(torque):
                angles.append(angle)
                torques.append(torque)

    return np.asarray(angles, dtype=float), np.asarray(torques, dtype=float)


def save_plot(
    plot_path: str,
    raw_angles: np.ndarray,
    raw_torques: np.ndarray,
    fit_angles: np.ndarray,
    fit_torques: np.ndarray,
    gain: float,
    phase: float,
) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        print(f"[WARN] matplotlib unavailable, skipping plot: {exc}", file=sys.stderr)
        return

    grid = np.linspace(float(np.min(raw_angles)) - 0.05, float(np.max(raw_angles)) + 0.05, 300)
    pred = gain * np.sin(grid - phase)

    fig, ax = plt.subplots(figsize=(8, 5))
    ax.scatter(raw_angles, raw_torques, alpha=0.5, label="Measured samples")
    ax.scatter(fit_angles, fit_torques, color="tab:orange", zorder=3, label="Binned means")
    ax.plot(
        grid,
        pred,
        color="tab:red",
        linewidth=2.0,
        label=f"Fit: {gain:.4f} * sin(theta - ({phase:.4f}))",
    )
    ax.set_xlabel("Pitch angle (rad)")
    ax.set_ylabel("Pitch torque")
    ax.set_title("Pitch Gravity Compensation Fit")
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend()
    fig.tight_layout()
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)
    print(f"Saved plot to {plot_path}")


def wrap_to_pi(angle: float) -> float:
    return math.remainder(angle, 2.0 * math.pi)


def print_result(
    raw_angles: np.ndarray,
    raw_torques: np.ndarray,
    bin_size: float,
    max_torque: float,
    plot_path: Optional[str],
) -> None:
    raw_angles = (raw_angles + np.pi) % (2.0 * np.pi) - np.pi
    if max_torque > 0.0:
        valid = np.abs(raw_torques) < max_torque
        dropped = int(np.count_nonzero(~valid))
        if dropped > 0:
            print(
                f"[WARN] Filtered {dropped} saturated sample(s) with |torque| >= {max_torque:.2f} "
                "(likely mechanical limit)."
            )
        raw_angles = raw_angles[valid]
        raw_torques = raw_torques[valid]

    if len(raw_angles) < 2:
        print("[ERROR] Not enough valid samples to fit (need >= 2).", file=sys.stderr)
        sys.exit(1)

    fit_angles, fit_torques = bin_samples(raw_angles, raw_torques, bin_size)
    if len(fit_angles) < 2:
        fit_angles, fit_torques = raw_angles, raw_torques

    gain, phase, rmse, max_err, r2 = fit_gravity_model(fit_angles, fit_torques)
    span = float(np.max(raw_angles) - np.min(raw_angles))

    print("\n================ Gravity Compensation Fit ================")
    print(f"Samples        : {len(raw_angles)} raw -> {len(fit_angles)} angle bins")
    print(
        f"Angle range    : [{np.min(raw_angles):.4f}, {np.max(raw_angles):.4f}] rad "
        f"(span {span:.4f} rad)"
    )
    print(f"Fit quality    : RMSE={rmse:.5f}, max|err|={max_err:.5f}, R^2={r2:.5f}")
    print("YAML parameters (paste into gimbal_controller.ros__parameters):")
    print(f"    pitch_gravity_ff_gain: {gain:.4f}")
    print(f"    pitch_gravity_ff_phase: {phase:.4f}")
    print("==========================================================")
    if span < 0.35:
        print(
            "[WARN] Angle span is small (< 0.35 rad); phase estimate may be sensitive to noise."
        )
    if plot_path:
        save_plot(plot_path, raw_angles, raw_torques, fit_angles, fit_torques, gain, phase)


def run_online(args: argparse.Namespace) -> None:
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64

    class PitchGravityCalibrator(Node):
        def __init__(self) -> None:
            super().__init__("pitch_gravity_calibrator")
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

            self.latest_angle = math.nan
            self.latest_vel = math.nan
            self.latest_torque = math.nan
            self.last_angle_t = 0.0
            self.last_vel_t = 0.0
            self.last_torque_t = 0.0

            self.create_subscription(Float64, args.angle_topic, self._on_angle, qos)
            self.create_subscription(Float64, args.velocity_topic, self._on_vel, qos)
            self.create_subscription(Float64, args.torque_topic, self._on_torque, qos)
            self.target_pub = self.create_publisher(Float64, args.target_topic, qos)

            self._orig_forward_list: Optional[List[str]] = None
            self._vb_set_client = None

        def _on_angle(self, msg: Float64) -> None:
            self.latest_angle = wrap_to_pi(float(msg.data))
            self.last_angle_t = time.monotonic()

        def _on_vel(self, msg: Float64) -> None:
            self.latest_vel = float(msg.data)
            self.last_vel_t = time.monotonic()

        def _on_torque(self, msg: Float64) -> None:
            self.latest_torque = float(msg.data)
            self.last_torque_t = time.monotonic()

        def publish_target(self, value: float) -> None:
            msg = Float64()
            msg.data = float(value)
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

        def _set_forward_list(self, topics: List[str]) -> None:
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

    rclpy.init()
    node = PitchGravityCalibrator()
    points: List[SamplePoint] = []
    manual_angles: List[float] = []
    manual_torques: List[float] = []

    try:
        if args.auto_forward:
            node.setup_value_broadcaster(
                [args.angle_topic, args.velocity_topic, args.torque_topic]
            )

        print("Waiting for pitch telemetry (ensure robot is enabled and gimbal is UnFold)...")
        wait_start = time.monotonic()
        while rclpy.ok() and not node.data_fresh():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - wait_start > 10.0:
                raise RuntimeError(
                    "Timed out waiting for valid pitch angle/velocity/torque topics. "
                    "Check value_broadcaster and ensure the gimbal is enabled."
                )
        print(
            f"Telemetry ready: angle={node.latest_angle:.4f} rad, "
            f"torque={node.latest_torque:.4f}"
        )

        if args.manual:
            print(
                "Manual mode: slowly move pitch across its range, pausing ~1s at several angles "
                "(both up and down). Press Ctrl+C to finish and fit."
            )
            steady_since: Optional[float] = None
            last_print = time.monotonic()
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.01)
                now = time.monotonic()
                if node.data_fresh() and abs(node.latest_vel) <= args.vel_threshold:
                    if steady_since is None:
                        steady_since = now
                    elif now - steady_since >= args.settle_time:
                        manual_angles.append(node.latest_angle)
                        manual_torques.append(node.latest_torque)
                else:
                    steady_since = None

                if now - last_print >= 1.0:
                    if manual_angles:
                        print(
                            f"Collected {len(manual_angles)} steady frames, "
                            f"angle range=[{min(manual_angles):.3f}, {max(manual_angles):.3f}] rad"
                        )
                    else:
                        print(
                            f"Waiting for steady state... angle={node.latest_angle:.3f}, "
                            f"vel={node.latest_vel:.3f}"
                        )
                    last_print = now
        else:
            forward_targets = list(np.linspace(args.min_angle, args.max_angle, args.steps))
            schedule: List[Tuple[str, float]] = [("up", float(a)) for a in forward_targets]
            if not args.no_round_trip:
                schedule.extend(("down", float(a)) for a in reversed(forward_targets))

            print(
                f"Auto sweep: {len(schedule)} stops in "
                f"[{args.min_angle:.3f}, {args.max_angle:.3f}] rad. Press Ctrl+C to abort."
            )
            for idx, (direction, target) in enumerate(schedule, start=1):
                start_t = time.monotonic()
                last_pub = 0.0
                steady_since: Optional[float] = None
                sampling_start: Optional[float] = None
                buf_angles: List[float] = []
                buf_torques: List[float] = []

                while rclpy.ok():
                    now = time.monotonic()
                    if now - last_pub >= 0.05:
                        node.publish_target(target)
                        last_pub = now

                    rclpy.spin_once(node, timeout_sec=0.01)
                    now = time.monotonic()

                    if not node.data_fresh():
                        steady_since = None
                        sampling_start = None
                        buf_angles.clear()
                        buf_torques.clear()
                    else:
                        vel_ok = abs(node.latest_vel) <= args.vel_threshold
                        if sampling_start is None:
                            if vel_ok and (now - start_t) >= args.min_move_time:
                                if steady_since is None:
                                    steady_since = now
                                elif now - steady_since >= args.settle_time:
                                    sampling_start = now
                            else:
                                steady_since = None
                        else:
                            if not vel_ok:
                                steady_since = None
                                sampling_start = None
                                buf_angles.clear()
                                buf_torques.clear()
                            else:
                                buf_angles.append(node.latest_angle)
                                buf_torques.append(node.latest_torque)
                                if now - sampling_start >= args.sample_time and buf_angles:
                                    break

                    if now - start_t >= args.point_timeout:
                        print(
                            f"  [{idx:02d}/{len(schedule):02d}] {direction:4s} "
                            f"target={target:+.3f} TIMEOUT (vel={node.latest_vel:+.3f})"
                        )
                        break

                if buf_angles:
                    mean_angle = float(np.mean(buf_angles))
                    mean_torque = float(np.mean(buf_torques))
                    points.append(
                        SamplePoint(
                            target_angle=target,
                            direction=direction,
                            pitch_angle=mean_angle,
                            pitch_torque=mean_torque,
                            sample_count=len(buf_angles),
                        )
                    )
                    print(
                        f"  [{idx:02d}/{len(schedule):02d}] {direction:4s} "
                        f"target={target:+.3f} -> angle={mean_angle:+.4f} rad, "
                        f"torque={mean_torque:+.4f} (n={len(buf_angles)})"
                    )
    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        # Release pitch override immediately.
        for _ in range(3):
            node.publish_target(math.nan)
            time.sleep(0.02)
        if args.auto_forward:
            node.restore_value_broadcaster()
        node.destroy_node()
        rclpy.shutdown()

    if args.manual:
        raw_angles = np.asarray(manual_angles, dtype=float)
        raw_torques = np.asarray(manual_torques, dtype=float)
        if args.save_csv and len(raw_angles) > 0:
            save_csv(
                args.save_csv,
                [
                    SamplePoint(math.nan, "manual", float(a), float(t), 1)
                    for a, t in zip(raw_angles, raw_torques)
                ],
            )
    else:
        if args.save_csv and points:
            save_csv(args.save_csv, points)
        raw_angles = np.asarray([p.pitch_angle for p in points], dtype=float)
        raw_torques = np.asarray([p.pitch_torque for p in points], dtype=float)

    print_result(raw_angles, raw_torques, args.bin_size, args.max_torque, args.plot)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Auto-sweep and fit pitch gravity compensation (gain & phase)."
    )
    parser.add_argument("--csv", type=str, default=None, help="Offline fit from CSV file.")
    parser.add_argument("--angle-col", type=str, default=None, help="CSV angle column name.")
    parser.add_argument("--torque-col", type=str, default=None, help="CSV torque column name.")
    parser.add_argument(
        "--manual",
        action="store_true",
        help="Online manual mode: do not publish targets, collect steady points while moving manually.",
    )
    parser.add_argument("--min-angle", type=float, default=-0.45, help="Sweep start angle (rad).")
    parser.add_argument("--max-angle", type=float, default=0.25, help="Sweep end angle (rad).")
    parser.add_argument("--steps", type=int, default=9, help="Number of target stops per pass.")
    parser.add_argument(
        "--no-round-trip",
        action="store_true",
        help="Only sweep one direction (round-trip is recommended to cancel static friction).",
    )
    parser.add_argument(
        "--min-move-time",
        type=float,
        default=0.4,
        help="Minimum time (s) to wait after issuing a new target before checking steadiness.",
    )
    parser.add_argument(
        "--settle-time",
        type=float,
        default=0.4,
        help="Continuous low-velocity dwell time (s) before recording.",
    )
    parser.add_argument(
        "--sample-time",
        type=float,
        default=0.6,
        help="Duration (s) to average angle and torque at each stop.",
    )
    parser.add_argument(
        "--point-timeout",
        type=float,
        default=5.0,
        help="Timeout (s) per target stop.",
    )
    parser.add_argument(
        "--vel-threshold",
        type=float,
        default=0.05,
        help="Velocity threshold (rad/s) to consider pitch steady.",
    )
    parser.add_argument(
        "--bin-size",
        type=float,
        default=0.02,
        help="Angle bin width (rad) for averaging before fitting (0 to disable).",
    )
    parser.add_argument(
        "--max-torque",
        type=float,
        default=3.5,
        help="Drop samples with |torque| >= max_torque to reject mechanical-limit saturation (0 to disable).",
    )
    parser.add_argument(
        "--angle-topic", type=str, default="/gimbal/pitch/angle", help="Pitch angle topic."
    )
    parser.add_argument(
        "--velocity-topic",
        type=str,
        default="/gimbal/pitch/velocity",
        help="Pitch velocity topic.",
    )
    parser.add_argument(
        "--torque-topic",
        type=str,
        default="/gimbal/pitch/control_torque",
        help="Pitch torque topic.",
    )
    parser.add_argument(
        "--target-topic",
        type=str,
        default="/gimbal/pitch/gravity_test_target",
        help="Pitch test target topic subscribed by FoldableGimbalController.",
    )
    parser.add_argument(
        "--broadcaster-node",
        type=str,
        default="/value_broadcaster",
        help="ValueBroadcaster node name for dynamic forward_list update.",
    )
    parser.add_argument(
        "--no-auto-forward",
        dest="auto_forward",
        action="store_false",
        help="Do not modify value_broadcaster forward_list automatically.",
    )
    parser.add_argument("--save-csv", type=str, default=None, help="Save collected points to CSV.")
    parser.add_argument("--plot", type=str, default=None, help="Save fit figure to PNG.")
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    if args.csv:
        angles, torques = load_csv(args.csv, args.angle_col, args.torque_col)
        print_result(angles, torques, args.bin_size, args.max_torque, args.plot)
    else:
        if args.steps < 2:
            parser.error("--steps must be >= 2")
        run_online(args)


if __name__ == "__main__":
    main()

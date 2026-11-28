#!/usr/bin/env python3
"""Display desired and measured compression from a Cartesian force ROS 2 bag."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from rosbags.highlevel import AnyReader, AnyReaderError
from rosbags.typesys import Stores, get_typestore

MESSAGE_TYPE = "std_msgs/msg/Float64MultiArray"
PHASE_NAMES = (
    "Taring", "Seeking contact", "Regulating", "Complete", "Invalid state",
    "Force limit", "Workspace limit", "Joint limit", "Jacobian limit",
    "No contact", "Contact lost", "Speed limit",
    "Settling", "Settling timed out", "Tare timed out", "X tracking limit", "X speed limit",
    "IAC1 angle limit", "IAC1 motion acceleration limit", "IAC1 task wrench limit",
)
TERMINAL_PHASES = (*range(3, 12), *range(13, len(PHASE_NAMES)))


def read_tracking(bag, topic):
    timestamps = []
    samples = []
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as reader:
        connections = [item for item in reader.connections if item.topic == topic]
        if not connections:
            raise ValueError(f"Topic {topic!r} is missing from the bag.")
        if any(item.msgtype != MESSAGE_TYPE for item in connections):
            raise ValueError(f"Expected {MESSAGE_TYPE} on {topic!r}.")

        for connection, timestamp, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            if len(message.data) not in (15, 16, 17, 21, 28):
                raise ValueError("Unexpected Cartesian controller telemetry layout.")
            target, reference, measured, phase = message.data[[1, 2, 3, 7]]
            if phase not in range(len(PHASE_NAMES)):
                raise ValueError(f"Unknown force tracking phase {phase}.")
            timestamps.append(timestamp)
            vertical_speed = message.data[15] if len(message.data) >= 16 else np.nan
            speed_guard = message.data[16] if len(message.data) >= 17 else 0.02
            reference_x = message.data[17] if len(message.data) >= 21 else np.nan
            reference_z, effective_angle, nominal_angle = (
                message.data[[21, 24, 27]] if len(message.data) == 28 else (np.nan,) * 3
            )
            samples.append((
                target, reference, measured, int(phase), vertical_speed, speed_guard,
                message.data[5], reference_x, message.data[6], reference_z,
                effective_angle, nominal_angle,
            ))

    if not samples:
        raise ValueError(f"The bag has no samples on {topic!r}.")

    elapsed = (np.asarray(timestamps, dtype=np.int64) - timestamps[0]) * 1e-9
    columns = np.asarray(samples).T
    phase = columns[3].astype(int)
    # The controller republishes its terminal status until deactivated.
    # Keep the first stop sample without letting repeated samples stretch the plot.
    stop = len(phase)
    while stop > 1 and phase[stop - 1] in TERMINAL_PHASES and phase[stop - 1] == phase[stop - 2]:
        stop -= 1
    trimmed = columns[:, :stop]
    return elapsed[:stop], *trimmed[:3], phase[:stop], *trimmed[4:]


def plot_tracking(elapsed, target, reference, measured, phase, vertical_speed, speed_guard,
                  x, reference_x, z, reference_z, effective_angle, nominal_angle):
    has_speed = np.isfinite(vertical_speed).any()
    has_x = np.isfinite(reference_x).any()
    has_iac1 = np.isfinite(nominal_angle).any()
    panel_count = 1 + int(has_speed) + int(has_x) + 2 * int(has_iac1)
    _, axes = plt.subplots(
        panel_count, 1, sharex=True, squeeze=False,
        figsize=(10, 5 + 2 * (panel_count - 1)), layout="constrained",
    )
    panels = iter(axes[:, 0])
    ax = next(panels)
    taring = phase == 0
    force_run = (phase == 1) | (phase == 2)
    running = force_run | (phase == 12)
    ax.plot(elapsed, target, ":", color="0.4", label="Configured target")
    ax.plot(elapsed, np.where(force_run, reference, np.nan), "--", label="Force reference")
    marker = "o" if running.sum() < 10 else None
    force_label = "Measured X/Z force magnitude" if has_iac1 else "Measured compression"
    ax.plot(elapsed, np.where(running, measured, np.nan), marker=marker, label=force_label)
    if taring.any():
        ax.plot(elapsed, np.where(taring, measured, np.nan), ":", label="Uncorrected force during tare")

    stopped = np.isin(phase, TERMINAL_PHASES)
    terminal = stopped & np.r_[True, ~stopped[:-1]]
    for stamp, status in zip(elapsed[terminal], phase[terminal]):
        ax.axvline(stamp, color="0.5", linewidth=1)
        ax.annotate(
            PHASE_NAMES[status], (stamp, 1), xycoords=("data", "axes fraction"),
            xytext=(-4, -5), textcoords="offset points", ha="right", va="top",
        )

    title = "FR3 Cartesian hybrid tracking" if has_x else "FR3 Cartesian force tracking"
    if has_iac1:
        title = "FR3 Cartesian hybrid IAC1 tracking"
    ax.set(title=title, ylabel="Force (N)")
    ax.grid(alpha=0.3)
    ax.legend()
    if has_speed:
        speed_ax = next(panels)
        speed_ax.plot(elapsed, 1000 * vertical_speed, label="Measured Z velocity")
        speed_ax.plot(elapsed, 1000 * speed_guard, ":", color="0.4", label="Speed guard")
        speed_ax.plot(elapsed, -1000 * speed_guard, ":", color="0.4")
        speed_ax.set_ylabel("Vertical velocity (mm/s)")
        speed_ax.grid(alpha=0.3)
        speed_ax.legend()
    if has_x:
        x_ax = next(panels)
        x_origin = x[0]
        x_ax.plot(elapsed, 1000 * (reference_x - x_origin), "--", label="Reference X")
        x_ax.plot(elapsed, 1000 * (x - x_origin), label="Measured X")
        x_ax.set_ylabel("X displacement (mm)")
        x_ax.grid(alpha=0.3)
        x_ax.legend()
    if has_iac1:
        z_ax = next(panels)
        z_ax.plot(elapsed, 1000 * (reference_z - z[0]), "--", label="Reference Z")
        z_ax.plot(elapsed, 1000 * (z - z[0]), label="Measured Z")
        z_ax.set_ylabel("Z displacement (mm)")
        z_ax.grid(alpha=0.3)
        z_ax.legend()
        angle_ax = next(panels)
        angle_ax.plot(elapsed, np.rad2deg(nominal_angle), ":", label="Nominal angle")
        angle_ax.plot(elapsed, np.rad2deg(effective_angle), label="Effective angle")
        angle_ax.set_ylabel("Surface angle (°)")
        angle_ax.grid(alpha=0.3)
        angle_ax.legend()
    axes[-1, 0].set_xlabel("Time since first sample (s)")
    plt.show()


def main(default_topic, description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("bag", type=Path, help="ROS 2 bag directory containing metadata.yaml")
    parser.add_argument("--topic", default=default_topic, help="Tracking topic to read")
    args = parser.parse_args()
    try:
        plot_tracking(*read_tracking(args.bag, args.topic))
    except (AnyReaderError, OSError, ValueError) as error:
        parser.exit(1, f"Could not plot force tracking data: {error}\n")

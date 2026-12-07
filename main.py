from garmin_fit_sdk import Decoder, Stream
from EKF import ExtendedKalmanFilter
from pprint import pprint
import numpy as np
from preprocessing import load_measurements
path = "/Users/jacklondon/Downloads/2026-12-06-16-55-38.fit"

decoder = Decoder(Stream.from_file(path))
messages, errors = decoder.read()
kf = ExtendedKalmanFilter()
kf.initialize()
kf.x[4] = -2.845193
if errors:
    raise RuntimeError(errors)

# Show which message types the file contains.
for name, records in messages.items():
    print(f"{name}: {len(records)} messages")

# Inspect the first GPS/activity record and accelerometer batch.
for name in ("record_mesgs", "accelerometer_data_mesgs"):
    print(f"\n{name}:")
    records = messages.get(name, [])
    pprint(records[0] if records else "None found")

#First, process the GPS and IMU data

ts, IMU_measurements, GPS_measurements = load_measurements(path)
stationary = (ts >= 6.0) & (ts < 10.0)

# Remove stationary acceleration offsets and gyro bias.
baseline = IMU_measurements[stationary].mean(axis=0)
IMU_measurements -= baseline

print("Subtracted [ax, ay, yaw_rate]:", baseline)


N = len(ts)

positions = [] #We will save the positions to plot later
variances = [] #We also save the variances to plot later
speeds = []
last_zero_update = -np.inf

for t_idx in range(1, N):
    t = ts[t_idx]
    dt = ts[t_idx] - ts[t_idx - 1]
    u = IMU_measurements[t_idx-1]

    kf.propogate(u, dt)
    gps_position = GPS_measurements[t_idx]

    gps_disabled = 80.0 <= t < 85.0

    if not gps_disabled and np.all(np.isfinite(gps_position)):
        kf.update(gps_position)
    #save updated position for later
    # if 78.0 <= t < 81.0 and t - last_zero_update >= 1.0:
    #     kf.update_zero_velocity()
    #     last_zero_update = t
    positions.append(kf.x[:2].copy())
    variances.append(kf.P[:2, :2].copy())
    # speeds.append(np.linalg.norm(kf.x[2:4]))


import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
from pathlib import Path

positions = np.asarray(positions)
variances = np.asarray(variances)
plot_times = ts[1:]

gps = GPS_measurements[
    np.isfinite(GPS_measurements).all(axis=1)
]

output_dir = Path("/Users/jacklondon/Desktop/16722/16722Final/figures")
output_dir.mkdir(exist_ok=True)

plt.rcParams.update({
    "font.family": "serif",
    "font.size": 9,
    "axes.labelsize": 10,
    "legend.fontsize": 8,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "pdf.fonttype": 42,
})

# Shared limits, including the uncertainty ellipses.
ellipse_specs = []
last_ellipse_time = -np.inf
bounds = [positions, gps]

for position, covariance, t in zip(positions, variances, plot_times):
    if t < 10.0 or t - last_ellipse_time < 5.0:
        continue

    covariance = (covariance + covariance.T) / 2
    values, vectors = np.linalg.eigh(covariance)

    if values.min() < -1e-9:
        raise ValueError("Position covariance has a negative eigenvalue")

    values = np.maximum(values, 0)
    major_axis = vectors[:, -1]
    angle = np.degrees(np.arctan2(major_axis[1], major_axis[0]))

    width = 2 * np.sqrt(5.991 * values[-1])
    height = 2 * np.sqrt(5.991 * values[0])
    ellipse_specs.append((position, width, height, angle))

    # Axis-aligned extent of the 95% ellipse.
    radius = np.sqrt(5.991 * np.maximum(np.diag(covariance), 0))
    bounds.append(np.array([position - radius, position + radius]))
    last_ellipse_time = t

all_bounds = np.vstack(bounds)
lower = all_bounds.min(axis=0) - 3
upper = all_bounds.max(axis=0) + 3


def make_figure(with_uncertainty=False):
    fig, ax = plt.subplots(figsize=(3.5, 4.5), layout="constrained")

    if with_uncertainty:
        for i, (position, width, height, angle) in enumerate(ellipse_specs):
            ax.add_patch(Ellipse(
                xy=position,
                width=width,
                height=height,
                angle=angle,
                facecolor="#0072B2",
                edgecolor="#0072B2",
                alpha=0.12,
                linewidth=0.6,
                zorder=1,
                label="95% uncertainty" if i == 0 else None,
            ))

    ax.plot(
        positions[:, 0], positions[:, 1],
        color="#0072B2", linewidth=1.0,
        label="EKF", zorder=3,
    )
    ax.scatter(
        gps[:, 0], gps[:, 1],
        color="#D55E00", marker="x",
        s=12, linewidths=0.7,
        label="GPS", zorder=4,
    )

    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_xlim(lower[0], upper[0])
    ax.set_ylim(lower[1], upper[1])
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linewidth=0.4, alpha=0.2)
    ax.set_axisbelow(True)

    # Consistent legend order.
    handles, labels = ax.get_legend_handles_labels()
    order = ["EKF", "GPS", "95% uncertainty"]
    lookup = dict(zip(labels, handles))
    ax.legend(
        [lookup[label] for label in order if label in lookup],
        [label for label in order if label in lookup],
        loc="upper left",
        frameon=True,
        framealpha=0.95,
    )

    name = "trajectory_covariance" if with_uncertainty else "trajectory"
    fig.savefig(output_dir / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(output_dir / f"{name}.png", dpi=300, bbox_inches="tight")
    return fig


make_figure()
make_figure(with_uncertainty=True)
plt.show()
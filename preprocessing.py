# preprocessing.py
from garmin_fit_sdk import Decoder, Stream
import numpy as np
import utm


def load_measurements(path):

    messages, errors = Decoder(Stream.from_file(path)).read()

    if errors:
        raise RuntimeError(errors)


    # ---------- Configuration ----------

    # Leave at zero until we establish the correct clock alignment.
    # Approximate first-IMU-sample alignment to activity start.
    # ONLY for 2026-12-05-19-12-14.fit.
    IMU_TIME_OFFSET_MS = 0

    # Your recording's acceleration values appear to be milli-g.
    # Verify this using a stationary segment before running the EKF.
    ACCEL_TO_MPS2 = 9.80665 / 1000.0

    # These axes/signs assume the watch x/y plane is horizontal,
    # with +z representing positive counterclockwise yaw.
    # Change them if your watch is held differently.
    ACCEL_X_AXIS = 0
    ACCEL_Y_AXIS = 1
    GYRO_YAW_AXIS = 2

    ACCEL_X_SIGN = 1
    ACCEL_Y_SIGN = 1
    GYRO_YAW_SIGN = 1


    # ---------- Unpack sensor batches ----------

    def unpack_sensor(message_name, field_prefix):
        """Return a list of (integer timestamp_ms, [x, y, z])."""
        samples = []

        for batch in messages.get(message_name, []):
            base_ms = (
                round(batch["timestamp"].timestamp() * 1000)
                + int(batch["timestamp_ms"])
                + IMU_TIME_OFFSET_MS
            )

            axes = [
                batch[f"{field_prefix}_x"],
                batch[f"{field_prefix}_y"],
                batch[f"{field_prefix}_z"],
            ]
            offsets = batch["sample_time_offset"]

            if any(len(axis) != len(offsets) for axis in axes):
                raise ValueError("Sensor axes and timestamps have different lengths")

            for i, offset_ms in enumerate(offsets):
                xyz = np.array(
                    [axes[0][i], axes[1][i], axes[2][i]],
                    dtype=float,
                )

                if np.all(np.isfinite(xyz)):
                    samples.append((base_ms + int(offset_ms), xyz))

        return samples


    accel_samples = unpack_sensor(
        "accelerometer_data_mesgs",
        "calibrated_accel",
    )

    gyro_samples = unpack_sensor(
        "gyroscope_data_mesgs",
        "calibrated_gyro",
    )

    if not accel_samples or not gyro_samples:
        raise ValueError("Recording must contain both accelerometer and gyro data")


    # ---------- Combine measurements by timestamp ----------

    events = {}

    for t_ms, xyz in accel_samples:
        ax = ACCEL_X_SIGN * xyz[ACCEL_X_AXIS] * ACCEL_TO_MPS2
        ay = ACCEL_Y_SIGN * xyz[ACCEL_Y_AXIS] * ACCEL_TO_MPS2

        events.setdefault(t_ms, {})["accel"] = [ax, ay]

    for t_ms, xyz in gyro_samples:
        yaw_rate = GYRO_YAW_SIGN * np.deg2rad(xyz[GYRO_YAW_AXIS])

        events.setdefault(t_ms, {})["gyro"] = yaw_rate


    # ---------- GPS: semicircles → degrees → local UTM meters ----------

    gps_records = [
        record
        for record in messages.get("record_mesgs", [])
        if record.get("position_lat") is not None
        and record.get("position_long") is not None
    ]

    gps_records.sort(key=lambda record: record["timestamp"])

    origin = None

    for record in gps_records:
        t_ms = round(record["timestamp"].timestamp() * 1000)

        lat = record["position_lat"] * 180.0 / 2**31
        lon = record["position_long"] * 180.0 / 2**31

        if origin is None:
            e0, n0, zone_number, zone_letter = utm.from_latlon(lat, lon)
            origin = (e0, n0)

        # Use the same projection zone for every point.
        easting, northing, _, _ = utm.from_latlon(
            lat,
            lon,
            force_zone_number=zone_number,
            force_zone_letter=zone_letter,
        )

        x = easting - origin[0]
        y = northing - origin[1]

        events.setdefault(t_ms, {})["gps"] = [x, y]


    # ---------- Build aligned arrays ----------

    timestamps_ms = []
    imu_rows = []
    gps_rows = []

    last_accel = None
    last_gyro = None

    for t_ms in sorted(events):
        event = events[t_ms]

        if "accel" in event:
            last_accel = event["accel"]

        if "gyro" in event:
            last_gyro = event["gyro"]

        # Start once both IMU inputs are available.
        if last_accel is None or last_gyro is None:
            continue

        timestamps_ms.append(t_ms)

        # Carry forward whichever IMU input did not change.
        imu_rows.append([
            last_accel[0],
            last_accel[1],
            last_gyro,
        ])

        # Only include GPS at timestamps with a new GPS measurement.
        gps_rows.append(event.get("gps", [np.nan, np.nan]))

    if not timestamps_ms:
        raise ValueError("No usable combined samples")

    timestamps_ms = np.asarray(timestamps_ms, dtype=np.int64)

    ts = (timestamps_ms - timestamps_ms[0]) / 1000.0
    IMU_measurements = np.asarray(imu_rows, dtype=float)
    GPS_measurements = np.asarray(gps_rows, dtype=float)

    N = len(ts)

    print("ts:", ts.shape)
    print("IMU_measurements:", IMU_measurements.shape)
    print("GPS_measurements:", GPS_measurements.shape)
    print("GPS rows:", np.isfinite(GPS_measurements).all(axis=1).sum())
    print("Largest time gap:", np.diff(ts).max() if N > 1 else 0, "seconds")

    return ts, IMU_measurements, GPS_measurements
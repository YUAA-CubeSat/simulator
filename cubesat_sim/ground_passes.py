"""Ground-station look angles and sampled pass records, without Basilisk."""

from datetime import datetime, timedelta, timezone
import csv
import math
import os
from pathlib import Path

import numpy as np

from .frames import DAY_S, earth_fixed_dcm

LOOK_COLUMNS = ("elevation_deg", "azimuth_deg", "slant_range_m", "station_visible", "pass_id")
PASS_COLUMNS = ("pass_id", "station_name", "start_s", "end_s", "start_utc", "end_utc",
                "duration_s", "max_elevation_deg", "max_elevation_time_s",
                "max_elevation_utc", "partial_start", "partial_end")


def validate_station(station):
    if not isinstance(station, dict):
        raise ValueError("ground_station must be a mapping")
    station.setdefault("name", "Ground station")
    station.setdefault("altitude_m", 0.0)
    station.setdefault("min_elevation_deg", 0.0)
    for key, low, high in (("latitude_deg", -90, 90), ("longitude_deg", -180, 180),
                           ("altitude_m", -1000, float("inf")), ("min_elevation_deg", 0, 90)):
        if key not in station:
            raise ValueError(f"ground_station.{key} is required")
        station[key] = float(station[key])
        if not math.isfinite(station[key]) or not low <= station[key] <= high:
            raise ValueError(f"ground_station.{key} must be finite and in [{low}, {high}]")


def validate_pass_config(config, path):
    if "ground_station" not in config:
        return
    station = config["ground_station"]
    validate_station(station)
    if station.get("passes_csv"):
        station["passes_csv"] = str((path.parent / station["passes_csv"]).resolve())
        if station["passes_csv"] == config["simulation"].get("output_csv"):
            raise ValueError("ground_station.passes_csv must differ from simulation.output_csv")


class PassMonitor:
    """Shared telemetry and pass-summary lifecycle for all simulation modes."""

    def __init__(self, config):
        self.file = None
        self.station = GroundStation(config) if "ground_station" in config else None
        self.values = []
        self.transition = False
        if self.station is None:
            return
        output = config["simulation"].get("output_csv")
        path = config["ground_station"].get("passes_csv")
        if not path and output:
            output_path = Path(output)
            path = output_path.with_name(output_path.stem + "_passes.csv")
        writer = None
        if path:
            if output and Path(path).resolve() == Path(output).resolve():
                raise ValueError("Pass summary and telemetry must use different paths")
            Path(path).parent.mkdir(parents=True, exist_ok=True)
            self.file = open(path, "w", newline="", encoding="utf-8")
            writer = csv.writer(self.file)
            writer.writerow(PASS_COLUMNS)
            self.file.flush()
        self.recorder = PassRecorder(config["ground_station"], self.station.epoch, writer)

    @property
    def columns(self):
        return LOOK_COLUMNS if self.station is not None else ()

    def update(self, position, elapsed_s):
        if self.station is None:
            return []
        look = self.station.look(position, elapsed_s)
        self.transition = bool(self.values and self.values[3] != look[3])
        pass_id = self.recorder.update(elapsed_s, look)
        self.values = [*look, pass_id]
        if self.transition:
            self.flush()
        return self.values

    def flush(self, sync=False):
        if self.file:
            self.file.flush()
            if sync:
                os.fsync(self.file.fileno())

    def close(self):
        try:
            if self.station is not None:
                self.recorder.finish()
            self.flush(sync=True)
        finally:
            if self.file:
                self.file.close()


class GroundStation:
    def __init__(self, config):
        station = config["ground_station"]
        self.threshold = station["min_elevation_deg"]
        self.epoch = datetime.fromisoformat(config["simulation"]["start_utc"].replace("Z", "+00:00"))
        self.epoch_days = (self.epoch - datetime(2000, 1, 1, 12, tzinfo=timezone.utc)).total_seconds() / DAY_S
        lat, lon = np.radians([station["latitude_deg"], station["longitude_deg"]])
        clat, slat, clon, slon = np.cos(lat), np.sin(lat), np.cos(lon), np.sin(lon)
        self.enu = np.array([[-slon, clon, 0], [-slat*clon, -slat*slon, clat],
                             [clat*clon, clat*slon, slat]])
        # Geodetic latitude/height: WGS84 flattening, configured equatorial radius.
        flattening = 1 / 298.257223563
        e2 = flattening * (2 - flattening)
        n = config["environment"]["earth_radius_m"] / np.sqrt(1 - e2*slat*slat)
        height = station["altitude_m"]
        self.position = np.array([(n+height)*clat*clon, (n+height)*clat*slon,
                                  (n*(1-e2)+height)*slat])

    def look(self, position, elapsed_s):
        rotation, _ = earth_fixed_dcm(self.epoch_days + elapsed_s / DAY_S)
        east, north, up = self.enu @ (rotation @ position - self.position)
        horizontal = math.hypot(east, north)
        elevation = math.degrees(math.atan2(up, horizontal))
        # Azimuth is undefined at zenith; use zero there.
        azimuth = math.degrees(math.atan2(east, north)) % 360 if horizontal > 1e-8 else 0.0
        return [elevation, azimuth, math.hypot(horizontal, up), int(elevation >= self.threshold)]


class PassRecorder:
    """Interpolate threshold crossings; peak elevation is the highest step sample."""

    def __init__(self, station, epoch, writer=None):
        self.station, self.epoch, self.writer = station, epoch, writer
        self.previous = self.active = None
        self.count = 0

    def stamp(self, seconds):
        return (self.epoch + timedelta(seconds=float(seconds))).isoformat()

    def crossing(self, time, elevation):
        previous_time, previous_elevation = self.previous
        fraction = (self.station["min_elevation_deg"] - previous_elevation) / (elevation - previous_elevation)
        return previous_time + fraction * (time - previous_time)

    def update(self, time, look):
        elevation, _, _, visible = look
        if visible:
            if self.active is None:
                self.count += 1
                self.active = dict(start=time if self.previous is None else self.crossing(time, elevation),
                                   peak=elevation, peak_time=time, partial_start=self.previous is None)
            elif elevation > self.active["peak"]:
                self.active.update(peak=elevation, peak_time=time)
        elif self.active is not None:
            self.finish(self.crossing(time, elevation), partial_end=False)
        self.previous = (time, elevation)
        return self.count if visible else 0

    def finish(self, end=None, partial_end=True):
        if self.active is None:
            return
        if end is None:
            end = self.previous[0]
        record = self.active
        start, peak_time = record["start"], record["peak_time"]
        if self.writer is not None:
            self.writer.writerow([self.count, self.station["name"], start, end, self.stamp(start),
                                  self.stamp(end), end-start, record["peak"], peak_time,
                                  self.stamp(peak_time), int(record["partial_start"]), int(partial_end)])
        self.active = None

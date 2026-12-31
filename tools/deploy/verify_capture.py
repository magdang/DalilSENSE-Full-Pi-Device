#!/usr/bin/env python3
"""Check a DalilSENSE bench recording TAR without extracting it."""
import argparse
import csv
import io
import json
import re
import tarfile


EXIT_KEYS = {"evt": "evtget_exit_code", "rgb": "rgbget_exit_code", "thermal": "mlxget_exit_code", "imu": "imuget_exit_code"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def verify(archive, expected):
    members = archive.getmembers()
    roots = {member.name.split("/", 1)[0] for member in members}
    require(len(roots) == 1, "expected one recording directory")
    group = roots.pop()
    require(re.fullmatch(r"g[0-9]{8}T[0-9]{6}Z?", group), f"invalid group: {group}")
    files = {member.name: member for member in members if member.isfile()}

    def file(name):
        member = files.get(f"{group}/{name}")
        require(member and member.size, f"missing or empty: {name}")
        return member

    def rows(name, columns):
        with io.TextIOWrapper(archive.extractfile(file(name)), encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream)
            require(columns.issubset(reader.fieldnames or ()), f"{name}: missing CSV columns")
            yield from reader

    with archive.extractfile(file("run.json")) as stream:
        run = json.load(stream)
    require(run["group"] == group and isinstance(run["settings"], dict), "group or settings missing in run.json")
    sensors = set(run["requested_sensors"])
    require(sensors and sensors <= EXIT_KEYS.keys(), f"invalid requested sensors: {sensors}")
    require(not expected or sensors == set(expected), f"expected {expected}, recorded {sorted(sensors)}")
    require(not run["sensor_errors"], f"recorder errors: {run['sensor_errors']}")
    for sensor in sensors:
        code = run[EXIT_KEYS[sensor]]
        require(code == 0, f"{sensor}: recorder exit code {code}")

    if "evt" in sensors:
        directory = f"evt-{group}"
        raw = file(f"{directory}/events.raw")
        events = 0
        for row in rows(f"{directory}/frames.csv", {"offset", "length", "events"}):
            offset, length, count = (int(row[key]) for key in ("offset", "length", "events"))
            require(offset >= 0 and length > 0 and count >= 0 and offset + length <= raw.size,
                    f"invalid event RAW range at offset {offset}, length {length}")
            events += count
        require(events > 0, "no events recorded; move a target in front of the GenX320 during the bench recording")

    for sensor in ("rgb", "thermal"):
        if sensor not in sensors:
            continue
        directory = f"{sensor}-{group}"
        columns = {"file", "port"} if sensor == "thermal" else {"file"}
        frames, ports = set(), set()
        for row in rows(f"{directory}/frames.csv", columns):
            name = row["file"]
            require(name and "/" not in name, f"{sensor}: expected a sample filename")
            file(f"{directory}/{name}")
            frames.add(name)
            if sensor == "thermal":
                ports.add(int(row["port"]))
        require(frames, f"{sensor}: no saved frames")
        if sensor == "thermal":
            configured = set(run["thermal"]["mux_ports_left_to_right"])
            require(ports == configured, f"thermal ports captured {sorted(ports)}, expected {sorted(configured)}")
        else:
            require(run["sync_state"] == "complete", "an RGB recording must have completed sync")
            anchors = [row["anchor_files"] for row in rows(f"sync-{group}/sync.csv", {"anchor_files"})]
            require(len(anchors) == len(frames) and set(anchors) == frames, "sync must reference every clean RGB frame once")

    if "imu" in sensors:
        for name in ("accel.csv", "gyro.csv"):
            require(any(True for _ in rows(f"imu-{group}/{name}", {"mono_ns", "x", "y", "z"})), f"imu: no samples in {name}")

    if "rgb" not in sensors:
        require(run["sync_state"] == "raw-only" and f"{group}/sync-{group}/sync.csv" not in files,
                "a recording without RGB must be raw-only")
    return group, sorted(sensors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", help="TAR downloaded from the dashboard")
    parser.add_argument("--sensors", nargs="+", choices=EXIT_KEYS, help="expected recorded sensors")
    args = parser.parse_args()
    try:
        with tarfile.open(args.archive, "r:") as archive:
            group, sensors = verify(archive, args.sensors)
    except (OSError, tarfile.TarError, csv.Error, TypeError, ValueError, KeyError) as error:
        parser.exit(1, f"Capture check failed: {error}\n")
    print(f"Capture check passed: {group} ({', '.join(sensors)})")


if __name__ == "__main__":
    main()

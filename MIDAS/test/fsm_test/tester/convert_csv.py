"""Michael Karpov (2026)

Arbitrary python data converter to silsim-capable csv.
Supports:
    - MIDAS
    - (that's it)

Usage:
    python convert_csv.py <input.csv> <output.csv> --<format>
"""

import argparse
import csv
import math
import pathlib
import sys
from abc import ABC, abstractmethod

WINDOW = 16 # for averaging

def sensor_average(values, window):
    if not values:
        return 0.0
    recent = values[-window:]
    return sum(recent) / len(recent)


def split_half_derivative(values, times, window):
    if len(values) < window:
        return 0.0
    recent = values[-window:]
    recent_t = times[-window:]
    half = window // 2
    first_avg = sum(recent[:half]) / half
    first_t = sum(recent_t[:half]) / half
    second_avg = sum(recent[half:]) / half
    second_t = sum(recent_t[half:]) / half
    dt = second_t - first_t
    if dt == 0:
        return 0.0
    return (second_avg - first_avg) / dt


class FlightFormat(ABC):
    name: str
    description: str

    @abstractmethod
    def required_columns(self) -> list[str]: ...

    @abstractmethod
    def header(self, fieldnames) -> list[str]: ...

    @abstractmethod
    def convert_rows(self, rows: csv.DictReader, extra: dict): ...

class MidasFormat(FlightFormat):
    name = "midas"
    description = "MIDAS decoded .launch log"

    # output column -> input column
    COLUMNS = {
        "timestamp_ms": "timestamp_ms",
        "accel_x_g": "imu.highg_acceleration.ax",
        "accel_y_g": "imu.highg_acceleration.ay",
        "accel_z_g": "imu.highg_acceleration.az",
        "b_altitude_m": "barometer.altitude",
        "gps_altitude_m": "gps.altitude",
        "latitude": "gps.latitude",
        "longitude": "gps.longitude",
        "gps_fix_type": "gps.fix_type",
    }

    # FSM state at which output starts; that moment becomes timestamp 0
    FSM_COLUMN = ".fsm"
    START_STATE = 3

    def required_columns(self):
        return [*self.COLUMNS.values(), self.FSM_COLUMN]

    def header(self, fieldnames):
        return list(self.COLUMNS)

    def convert_rows(self, rows, extra):
        start_ms = None
        for row in rows:
            if start_ms is None:
                if not row[self.FSM_COLUMN] or float(row[self.FSM_COLUMN]) != self.START_STATE:
                    continue
                start_ms = int(row["timestamp_ms"])
            values = {out: row[col] for out, col in self.COLUMNS.items()}
            # skip rows where a sensor has no reading (can happen at the end of a log)
            if not all(values.values()):
                continue
            values["timestamp_ms"] = str(int(values["timestamp_ms"]) - start_ms)
            if extra.get("ainv"):
                values["accel_x_g"] = str(-float(values["accel_x_g"]))
            yield list(values.values())

        if start_ms is None:
            print(f"Warning: FSM never reached state {self.START_STATE}, no data written", file=sys.stderr)


FORMATS: dict[str, FlightFormat] = {}

def register_format(fmt: FlightFormat):
    FORMATS[fmt.name] = fmt

register_format(MidasFormat())


def convert(input_path, output_path, fmt, extra):
    with open(input_path, newline="") as fin:
        reader = csv.DictReader(fin)
        if reader.fieldnames is None:
            print("Error: empty CSV", file=sys.stderr)
            return 1
        for col in fmt.required_columns():
            if col not in reader.fieldnames:
                print(f"Error: column '{col}' not found. Available: {reader.fieldnames}", file=sys.stderr)
                return 1

        with open(output_path, "w", newline="") as fout:
            writer = csv.writer(fout)
            writer.writerow(fmt.header(reader.fieldnames))
            writer.writerows(fmt.convert_rows(reader, extra))

    print(f"Converted {input_path} -> {output_path}")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=pathlib.Path)
    parser.add_argument("output", type=pathlib.Path)
    fmt_group = parser.add_mutually_exclusive_group()
    for fmt in FORMATS.values():
        fmt_group.add_argument(f"--{fmt.name}", action="store_const", const=fmt.name, dest="format", help=fmt.description)
    parser.set_defaults(format=MidasFormat.name)
    parser.add_argument("--ainv", action="store_true", help="Inverts the acceleration axis")
    args = parser.parse_args()
    return convert(args.input, args.output, FORMATS[args.format], {
        "ainv": args.ainv
    })


if __name__ == "__main__":
    sys.exit(main())

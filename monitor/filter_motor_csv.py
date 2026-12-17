import csv
import re
from datetime import datetime
from pathlib import Path

from platformio.device.monitor.filters.base import DeviceMonitorFilterBase


class MotorCsvFilter(DeviceMonitorFilterBase):
    NAME = "motor_csv"
    VOLTAGE_OR_ERROR = r"(?:-?(?:\d+(?:\.\d+)?|inf|ovf)|nan)"
    TELEMETRY = re.compile(
        rf"State#:\s*(\d+)\s+MP:\s*(-?\d+)\s+DV:\s*({VOLTAGE_OR_ERROR})"
        rf"(?:\s+PE:\s*{VOLTAGE_OR_ERROR}\s+IE:\s*{VOLTAGE_OR_ERROR}"
        rf"\s+VE:\s*{VOLTAGE_OR_ERROR})?"
    )

    def __init__(self, options=None):
        super().__init__(options)
        self.pending = ""
        self.writer = None
        self.csv_file = None

    def rx(self, text):
        # The serial monitor can deliver a line across several reads.
        *lines, self.pending = (self.pending + text).split("\n")
        for line in lines:
            match = self.TELEMETRY.fullmatch(line.strip())
            if match:
                timestamp = datetime.now()
                if self.writer is None:
                    log_dir = Path(self.project_dir or Path.cwd()) / "logs"
                    log_dir.mkdir(exist_ok=True)
                    path = log_dir / timestamp.strftime("motor-%Y%m%d-%H%M%S-%f.csv")
                    self.csv_file = path.open("x", encoding="utf-8", newline="", buffering=1)
                    self.writer = csv.writer(self.csv_file)
                    self.writer.writerow(
                        ("timestamp", "state", "motor_position_counts", "desired_voltage_v")
                    )
                    print(f"\n--- Saving motor telemetry to {path}")
                self.writer.writerow((timestamp.isoformat(timespec="milliseconds"), *match.groups()))
        return text

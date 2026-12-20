import glob
import os
import re

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

LOG_DIR = "src/logs"
BASE_FIELDS = ("t", "n", "at")
LOG_VALUE_PATTERN = re.compile(
    r"(?P<name>[A-Za-z_][A-Za-z0-9_]*):\s*"
    r"(?P<value>[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)"
)
WEIGHT_FIELD_PATTERN = re.compile(r"w\d+\Z")
last_reported_invalid_rows = None
last_data_available = None


def parse_values(line):
    return {
        match.group("name"): float(match.group("value"))
        for match in LOG_VALUE_PATTERN.finditer(line)
    }


def is_weight_record(values):
    return (
        all(field in values for field in BASE_FIELDS)
        and any(WEIGHT_FIELD_PATTERN.fullmatch(field) for field in values)
    )


def find_latest_file():
    files = sorted(
        glob.glob(os.path.join(LOG_DIR, "*.txt")),
        key=os.path.getmtime,
        reverse=True,
    )
    for path in files:
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as log:
                if any(is_weight_record(parse_values(line)) for line in log):
                    return path
        except OSError as error:
            print(f"Unable to inspect log file '{path}': {error}")
    return None


log_file = find_latest_file()

if log_file is None:
    print("No weight log files found")
    raise SystemExit(1)

print("Using log file:", log_file)

app = QtWidgets.QApplication([])
win = pg.GraphicsLayoutWidget(show=True)
win.setWindowTitle("Weight and temperature log plot")
# win.ci.layout.setColumnStretchFactor(0, 1)
# win.ci.layout.setColumnStretchFactor(1, 1)


def create_plot(title, row, col, y_label, y_units):
    plot = win.addPlot(title=title, row=row, col=col)
    plot.setLabel("left", text=y_label, units=y_units)
    plot.setLabel("bottom", text="Time", units="min")
    plot.addLegend(labelTextColor="k")
    plot.getViewBox().setBackgroundColor("w")
    plot.showGrid(x=True, y=True, alpha=0.5)
    return plot


plot_weights = create_plot("Load Cell Masses", 0, 0, "Mass", "g")
plot_temperatures = create_plot("Temperatures", 1, 0, "Temperature", "°C")

plot_weights.setYRange(990.0, 1010.0)

weight_curves = {}
weight_colors = ("#e41a1c", "#377eb8", "#4daf4a", "#984ea3")
curve_heater_temp = plot_temperatures.plot(
    pen=pg.mkPen("#850000", width=3), name="Heater"
)
curve_air_temp = plot_temperatures.plot(
    pen=pg.mkPen("#008071", width=3), name="Air"
)


def update():
    global last_data_available, last_reported_invalid_rows

    records = []
    invalid_rows = 0

    try:
        with open(log_file, "r", encoding="utf-8", errors="replace") as log:
            for line in log:
                if not line.strip():
                    continue

                values = parse_values(line)
                if not is_weight_record(values):
                    invalid_rows += 1
                    continue
                records.append(values)
    except OSError as error:
        print(f"Unable to read log file '{log_file}': {error}")
        return

    if invalid_rows != last_reported_invalid_rows:
        if invalid_rows:
            print(f"Skipped {invalid_rows} incomplete or malformed log rows")
        last_reported_invalid_rows = invalid_rows

    if not records:
        if last_data_available is not False:
            print(f"No complete weight records found in '{log_file}'")
        last_data_available = False
        return

    last_data_available = True
    weight_fields = sorted(
        {
            field
            for record in records
            for field in record
            if WEIGHT_FIELD_PATTERN.fullmatch(field)
        },
        key=lambda field: int(field[1:]),
    )
    columns = {
        field: np.asarray(
            [record.get(field, np.nan) for record in records], dtype=float
        )
        for field in (*BASE_FIELDS, *weight_fields)
    }
    columns["t"] = (columns["t"] - columns["t"][0]) / 1000.0 / 60.0

    for index, field in enumerate(weight_fields):
        if field not in weight_curves:
            sensor_number = int(field[1:]) + 1
            color = weight_colors[index % len(weight_colors)]
            weight_curves[field] = plot_weights.plot(
                pen=pg.mkPen(color, width=3),
                name=f"Sensor {sensor_number}",
            )
        weight_curves[field].setData(columns["t"], columns[field])

    curve_heater_temp.setData(columns["t"], columns["n"])
    curve_air_temp.setData(columns["t"], columns["at"])


update()

timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(1000)

app.exec()

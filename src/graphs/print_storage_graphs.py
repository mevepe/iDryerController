import os
import re
import glob
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

LOG_DIR = "src/logs"

LOG_FIELDS = ("t", "st", "s", "n", "at", "sh", "hum", "tec", "huc", "ha", "sts", "ses")
LOG_VALUE_PATTERN = re.compile(
    r"(?P<name>[A-Za-z_][A-Za-z0-9_]*):\s*"
    r"(?P<value>[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)"
)
last_reported_invalid_rows = None
last_data_available = None

def find_latest_file():
    files = glob.glob(os.path.join(LOG_DIR, "*"))
    if not files:
        return None
    return max(files, key=os.path.getmtime)

log_file = find_latest_file()

if log_file is None:
    print("No log files found")
    exit()

print("Using log file:", log_file)

app = QtWidgets.QApplication([])
win = pg.GraphicsLayoutWidget(show=True)
win.setWindowTitle("Realtime log plot")

# фиксируем одинаковую ширину колонок
win.ci.layout.setColumnStretchFactor(0, 1)
win.ci.layout.setColumnStretchFactor(1, 1)

def create_plot(title, row, col, x_label, y_label, x_units, y_units):
    plot = win.addPlot(title=title, row=row, col=col)
    plot.setLabel('left',  text=y_label, units=y_units)
    plot.setLabel('bottom', text=x_label, units=x_units)
    plot.addLegend(labelTextColor='k')
    plot.getViewBox().setBackgroundColor('w')
    plot.showGrid(x=True, y=True, alpha=0.5)
    return plot

plot_air_temp = create_plot("Air Temperature", 0, 0, "time", "values", "mins", None)
plot_air_hum = create_plot("Air Humidity", 0, 1, "time", "values", "mins", None)

plot_criteria = create_plot("Criterias", 1, 0, "time", "values", "mins", None)
plot_state = create_plot("State", 1, 1, "time", "values", "mins", None)

plot_air_temp.setYRange(-0.1, 70)
plot_air_hum.setYRange(-0.1, 40)
plot_state.setYRange(-0.1, 6)
plot_criteria.setYRange(-0.1, 3)

curve_setpoint = plot_air_temp.plot(pen=pg.mkPen("#FF0000", width=3), name="Setpoint")
curve_heater_temp = plot_air_temp.plot(pen=pg.mkPen("#850000", width=3), name="Heater temp")
curve_air_target_temp = plot_air_temp.plot(pen=pg.mkPen("#00FFE1", width=3), name="Air target temp")
curve_air_temp = plot_air_temp.plot(pen=pg.mkPen("#008071", width=3), name="Air temp")
curve_air_target_hum = plot_air_hum.plot(pen=pg.mkPen("#FF00E1", width=3), name="Air target hum")
curve_air_hum = plot_air_hum.plot(pen=pg.mkPen("#810072", width=3), name="Air hum")

curve_temp_criteria = plot_criteria.plot(pen=pg.mkPen("#00FFE1", width=3), name="Temp criteria")
curve_hum_criteria = plot_criteria.plot(pen=pg.mkPen("#FF00E1", width=3), name="Hum criteria")
curve_heating_allowed = plot_criteria.plot(pen=pg.mkPen("#FF0000", width=3), name="Heater on")
curve_storage_state = plot_state.plot(pen=pg.mkPen("#FF5100", width=3), name="Storage state")
curve_servo_state = plot_state.plot(pen=pg.mkPen("#0066FF", width=3), name="Servo state")

def update():
    global last_data_available, last_reported_invalid_rows

    columns = {field: [] for field in LOG_FIELDS}
    invalid_rows = 0

    try:
        with open(log_file, "r", encoding="utf-8", errors="replace") as log:
            for line in log:
                if not line.strip():
                    continue

                values = {
                    match.group("name"): float(match.group("value"))
                    for match in LOG_VALUE_PATTERN.finditer(line)
                }
                if any(field not in values for field in LOG_FIELDS):
                    invalid_rows += 1
                    continue

                for field in LOG_FIELDS:
                    columns[field].append(values[field])
    except OSError as error:
        print(f"Unable to read log file '{log_file}': {error}")
        return

    if invalid_rows != last_reported_invalid_rows:
        if invalid_rows:
            print(f"Skipped {invalid_rows} incomplete or malformed log rows")
        last_reported_invalid_rows = invalid_rows

    if not columns["t"]:
        if last_data_available is not False:
            print(f"No complete storage records found in '{log_file}'")
        last_data_available = False
        return

    last_data_available = True
    columns = {
        field: np.asarray(values, dtype=float)
        for field, values in columns.items()
    }
    columns["t"] = (columns["t"] - columns["t"][0]) / 1000.0 / 60.0

    curve_air_target_temp.setData(columns["t"], columns["st"])
    curve_setpoint.setData(columns["t"], columns["s"])
    curve_heater_temp.setData(columns["t"], columns["n"])
    curve_air_temp.setData(columns["t"], columns["at"])
    curve_air_target_hum.setData(columns["t"], columns["sh"])
    curve_air_hum.setData(columns["t"], columns["hum"])

    curve_temp_criteria.setData(columns["t"], columns["tec"])
    curve_hum_criteria.setData(columns["t"], columns["huc"] + 2.0)
    curve_heating_allowed.setData(columns["t"], columns["ha"] + 4.0)
    curve_storage_state.setData(columns["t"], columns["sts"])
    curve_servo_state.setData(columns["t"], columns["ses"] + 3.0)

update()

timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(1000)

app.exec()
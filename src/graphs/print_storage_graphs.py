from collections import defaultdict
import os
import re
import glob
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

LOG_DIR = "src/logs"

time_data = []
s_data = []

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
plot_air_hum = create_plot("Air Humidity", 1, 0, "time", "values", "mins", None)

plot_criteria = create_plot("Criterias", 0, 1, "time", "values", "mins", None)
plot_state = create_plot("State", 1, 1, "time", "values", "mins", None)

curve_air_target_temp = plot_air_temp.plot(pen=pg.mkPen({'color': "#00FFE1", width: 3}), name="Air target temp")
curve_air_temp = plot_air_temp.plot(pen=pg.mkPen("#007289", width=3), name="Air temp")
curve_air_target_hum = plot_air_hum.plot(pen=pg.mkPen("#FF5500", width=3), name="Air target hum")
curve_air_hum = plot_air_hum.plot(pen=pg.mkPen("#853900", width=3), name="Air hum")

curve_temp_criteria = plot_criteria.plot(pen=pg.mkPen("#00FFE1", width=3), name="Temp criteria")
curve_hum_criteria = plot_criteria.plot(pen=pg.mkPen("#FF5500", width=3), name="Hum criteria")
curve_heating_allowed = plot_criteria.plot(pen=pg.mkPen("#FF0000", width=3), name="Heater on")
curve_storage_state = plot_state.plot(pen=pg.mkPen("#000000", width=3), name="Storage state")
curve_servo_state = plot_state.plot(pen=pg.mkPen("#000000", width=3), name="Servo state")

def update():
    global time_data, s_data

    try:
        with open(log_file, "r") as f:
          lines = f.readlines()
          
        lines = lines[1:-1]
        
        columns = defaultdict(list)
        first_line = lines[0].strip().replace(":", "").split(" ")
        columnsCount = len(first_line)

        for lineIndex, line in enumerate(lines):
          line_s = line.strip().replace(":", "").split(" ")
          
          if (len(line_s) != columnsCount):
            continue
        
          row = defaultdict(float)
          
          try:
            for columnIndex, value in enumerate(line_s):
                if (columnIndex % 2 != 0):
                    continue
                
                columnName = value
                columnValue = float(line_s[columnIndex + 1])
                
                row[columnName] = columnValue
                
            for columnName, columnValue in row.items():
                columns[columnName].append(columnValue)
          except Exception as e:
            print("line parse error at line", lineIndex, ":", e)
            continue
              
        columns["t"] = np.array(columns["t"]) - columns["t"][0]
        columns["t"] = columns["t"] / 1000.0 / 60.0
        
        curve_air_target_temp.setData(columns["t"], columns["s"])
        curve_air_temp.setData(columns["t"], columns["at"])
        curve_air_target_hum.setData(columns["t"], columns["sh"])
        curve_air_hum.setData(columns["t"], columns["hum"])
        
        curve_temp_criteria.setData(columns["t"], columns["tec"])
        curve_hum_criteria.setData(columns["t"], columns["huc"])
        curve_heating_allowed.setData(columns["t"], columns["ha"])
        curve_storage_state.setData(columns["t"], columns["sts"])
        curve_servo_state.setData(columns["t"], columns["ses"])

    except Exception as e:
        print("read error:", e)

update()

timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(1000)

app.exec()
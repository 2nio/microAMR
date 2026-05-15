import numpy as np
from pathlib import Path

script_location = Path(__file__).resolve().parent
file_path = script_location / 'imu_readings.csv'

data = np.loadtxt(file_path, delimiter=',')

# Convert to NumPy array
readings = np.array(data)

# Calculate the average across the rows (axis=0)
avgs = np.mean(readings, axis=0)

print(f"Ax avg: {avgs[0]}")
print(f"Ay avg: {avgs[1]}")
print(f"Az avg: {avgs[2]}")
print(f"Gz avg: {avgs[3]}")


"""
750 values at rest:
Ax avg: -2683.856
Ay avg: -485.27066666666667
Az avg: 16534.358666666667
Gz avg: 75.7
"""
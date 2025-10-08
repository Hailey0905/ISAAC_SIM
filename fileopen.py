import os

csv_path = r"C:\Users\auror\OneDrive\桌面\test_fake1.csv"
print("CSV file exists:", os.path.exists(csv_path))

import pandas as pd

try:
    df = pd.read_csv(csv_path, header=None, encoding='latin1')
    print("CSV loaded successfully")
except Exception as e:
    print("Error loading CSV:", e)

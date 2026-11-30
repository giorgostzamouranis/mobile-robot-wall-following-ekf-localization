#!/bin/bash
set -e

# go to the folder where your CSVs live
cd "$(dirname "$0")"

# 1) delete any old files
rm -f true_odom.csv ekf_odom.csv

# 2) re-extract from the bag
rostopic echo -b ~/catkin_ws/localization_run.bag -p /true_odom > true_odom.csv
rostopic echo -b ~/catkin_ws/localization_run.bag -p /ekf/odom  > ekf_odom.csv

# 3) (optionally) run your analysis
python analyze.py

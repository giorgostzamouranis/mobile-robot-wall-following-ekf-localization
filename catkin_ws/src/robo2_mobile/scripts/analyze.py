#!/usr/bin/env python3
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import sys

def find_col(df, keyword):
    # return first column containing the keyword
    for c in df.columns:
        if keyword in c:
            return c
    raise KeyError(f"No column with keyword '{keyword}'")

def main():
    # filenames (assumed in current working directory)
    true_file = 'true_odom.csv'
    ekf_file  = 'ekf_odom.csv'

    # load CSVs
    true_df = pd.read_csv(true_file)
    ekf_df  = pd.read_csv(ekf_file)

    # discover columns
    t_col    = find_col(true_df, 'time')
    tx_col   = find_col(true_df, 'pose.position.x')
    ty_col   = find_col(true_df, 'pose.position.y')

    ex_col   = find_col(ekf_df,  'pose.position.x')
    ey_col   = find_col(ekf_df,  'pose.position.y')
    et_col   = find_col(ekf_df,  'time')

    # ensure same length (truncate longer)
    n = min(len(true_df), len(ekf_df))
    true_df = true_df.iloc[:n]
    ekf_df  = ekf_df.iloc[:n]

    # extract arrays
    t = true_df[t_col].to_numpy()
    tx = true_df[tx_col].to_numpy()
    ty = true_df[ty_col].to_numpy()

    ex = ekf_df[ex_col].to_numpy()
    ey = ekf_df[ey_col].to_numpy()

    # Plot 1: trajectories
    plt.figure()
    plt.plot(tx, ty, label='True trajectory')
    plt.plot(ex, ey, label='EKF estimate')
    plt.axis('equal')
    plt.xlabel('x [m]')
    plt.ylabel('y [m]')
    plt.title('True vs EKF trajectory')
    plt.legend()
    plt.grid(True)
    plt.show()

    # Compute RMSE over (x,y)
    dx = ex - tx
    dy = ey - ty
    rmse = np.sqrt(np.mean(dx**2 + dy**2))
    print(f"Overall position RMSE: {rmse:.3f} m")

    # Plot 2: error vs time
    err = np.sqrt(dx**2 + dy**2)
    plt.figure()
    plt.plot(t, err)
    plt.xlabel('time [s]')
    plt.ylabel('position error [m]')
    plt.title('EKF position error over time')
    plt.grid(True)
    plt.show()

if __name__ == '__main__':
    main()



import csv
import os
import glob
import numpy as np


def find_oscillation_period(filepath):
    times = []
    distances = []
    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            times.append(float(row['time']))
            distances.append(float(row['distance_error']))

    times = np.array(times)
    distances = np.array(distances)
    mean_dist = np.mean(distances)

    peaks = []
    for i in range(1, len(distances) - 1):
        if (distances[i] > distances[i-1] and
                distances[i] > distances[i+1] and
                distances[i] > mean_dist):
            peaks.append(times[i])

    if len(peaks) < 2:
        print('Not enough oscillations found!')
        print('Try increasing Kp more until robot oscillates.')
        return None

    periods = [peaks[i+1] - peaks[i] for i in range(len(peaks)-1)]
    Tu = np.mean(periods)
    print(f'Found {len(peaks)} peaks at times: {[round(p,2) for p in peaks]}')
    print(f'Tu = {Tu:.3f} seconds')
    return Tu


def calculate_zn_gains(Ku, Tu):
    print(f'\n=== Ziegler-Nichols Results ===')
    print(f'Ku = {Ku},  Tu = {Tu:.3f}s')
    Kp = round(0.6 * Ku, 3)
    Ki = round(2 * Kp / Tu, 3)
    Kd = round(Kp * Tu / 8, 3)
    print(f'\nFinal PID gains:')
    print(f'  Kp = {Kp}')
    print(f'  Ki = {Ki}')
    print(f'  Kd = {Kd}')
    print(f'\nApply with:')
    print(f'  ros2 param set /pid_node kp {Kp}')
    print(f'  ros2 param set /pid_node ki {Ki}')
    print(f'  ros2 param set /pid_node kd {Kd}')
    return Kp, Ki, Kd


if __name__ == '__main__':
    log_dir = os.path.expanduser('~/robot_ws/logs')
    files = sorted(glob.glob(os.path.join(log_dir, '*.csv')))
    if not files:
        print('No CSV files found in ~/robot_ws/logs/')
        exit()

    print('Available log files:')
    for i, f in enumerate(files):
        print(f'  {i+1}. {os.path.basename(f)}')

    latest = files[-1]
    print(f'\nAnalyzing: {os.path.basename(latest)}')
    Tu = find_oscillation_period(latest)

    if Tu:
        Ku = float(input('\nEnter Ku (Kp value that caused oscillation): '))
        calculate_zn_gains(Ku, Tu)

import csv
import os
import glob
import numpy as np


def analyze_file(filepath):
    times, distances = [], []
    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                times.append(float(row['time']))
                distances.append(float(row['distance_error']))
            except Exception:
                continue
    return np.array(times), np.array(distances)


def detect_oscillation(distances, threshold=0.3):
    """
    Detect if signal is oscillating.
    Returns True if there are regular zero crossings
    around the mean value.
    """
    if len(distances) < 20:
        return False, 0

    mean = np.mean(distances[-50:])  # use last 50 samples
    centered = distances - mean

    # Count zero crossings
    crossings = np.sum(
        (centered[:-1] * centered[1:]) < 0)

    # Oscillating if many crossings relative to length
    crossing_rate = crossings / len(distances)
    return crossing_rate > 0.1, crossing_rate


def find_peaks(distances, times):
    """Find local maxima peaks."""
    peaks_t, peaks_v = [], []
    for i in range(1, len(distances) - 1):
        if (distances[i] > distances[i-1] and
                distances[i] > distances[i+1] and
                distances[i] > np.mean(distances) * 0.8):
            peaks_t.append(times[i])
            peaks_v.append(distances[i])
    return peaks_t, peaks_v


def calculate_Tu(peaks_t):
    if len(peaks_t) < 2:
        return None
    periods = [peaks_t[i+1] - peaks_t[i]
               for i in range(len(peaks_t)-1)]
    return float(np.mean(periods))


def calculate_zn_gains(Ku, Tu):
    Kp = round(0.6 * Ku, 3)
    Ki = round(2 * Kp / Tu, 3)
    Kd = round(Kp * Tu / 8, 3)
    return Kp, Ki, Kd


def auto_find_ku(log_dir):
    """
    Analyze all ZN test CSV files and automatically
    find Ku by detecting which Kp caused oscillation.
    """
    files = sorted(glob.glob(
        os.path.join(log_dir, 'ZN_kp*.csv')))

    if not files:
        print('No ZN test files found!')
        print('Run simulations with labels like: ZN_kp05, ZN_kp10, etc.')
        return None, None

    print('\n=== Automatic Ku Detection ===\n')
    results = []

    for fp in files:
        label = os.path.basename(fp).rsplit('_', 1)[0]
        t, d = analyze_file(fp)
        if len(d) < 10:
            continue

        oscillating, rate = detect_oscillation(d)
        peaks_t, peaks_v = find_peaks(d, t)
        Tu = calculate_Tu(peaks_t)

        # Extract Kp from filename
        # e.g. ZN_kp20 → Kp=2.0
        try:
            kp_str = label.split('kp')[1]
            Kp_val = float(kp_str) / 10.0
        except Exception:
            Kp_val = 0.0

        results.append({
            'file':        os.path.basename(fp),
            'Kp':          Kp_val,
            'oscillating': oscillating,
            'rate':        rate,
            'n_peaks':     len(peaks_t),
            'Tu':          Tu,
        })

        status = '🔴 OSCILLATING' if oscillating else '🟢 stable'
        print(f'Kp={Kp_val:.1f} | {status} '
              f'| crossing_rate={rate:.3f} '
              f'| peaks={len(peaks_t)} '
              f'| Tu={Tu:.2f}s' if Tu else
              f'Kp={Kp_val:.1f} | {status} '
              f'| crossing_rate={rate:.3f}')

    # Find transition point — first Kp that oscillates
    oscillating_results = [r for r in results if r['oscillating']]

    if not oscillating_results:
        print('\nNo oscillation detected yet!')
        print('Increase Kp further in next runs.')
        return None, None

    # Ku = lowest Kp that caused oscillation
    ku_result = min(oscillating_results, key=lambda x: x['Kp'])
    Ku = ku_result['Kp']
    Tu = ku_result['Tu']

    print(f'\n✅ Ku automatically detected = {Ku}')
    print(f'✅ Tu automatically detected = {Tu:.3f}s')

    Kp, Ki, Kd = calculate_zn_gains(Ku, Tu)
    print(f'\n=== Ziegler-Nichols Optimal Gains ===')
    print(f'Kp = {Kp}')
    print(f'Ki = {Ki}')
    print(f'Kd = {Kd}')
    print(f'\nApply with:')
    print(f'ros2 param set /pid_node kp {Kp}')
    print(f'ros2 param set /pid_node ki {Ki}')
    print(f'ros2 param set /pid_node kd {Kd}')

    return Ku, Tu


def analyze_single(log_dir):
    """Analyze latest CSV file."""
    files = sorted(glob.glob(os.path.join(log_dir, '*.csv')))
    if not files:
        print('No CSV files found!')
        return

    print('Available files:')
    for i, f in enumerate(files):
        print(f'  {i+1}. {os.path.basename(f)}')

    latest = files[-1]
    print(f'\nAnalyzing: {os.path.basename(latest)}')

    t, d = analyze_file(latest)
    oscillating, rate = detect_oscillation(d)
    peaks_t, _ = find_peaks(d, t)
    Tu = calculate_Tu(peaks_t)

    print(f'Oscillating: {oscillating}')
    print(f'Crossing rate: {rate:.3f}')
    print(f'Peaks found: {len(peaks_t)}')
    if Tu:
        print(f'Tu = {Tu:.3f}s')
        Ku = float(input('Enter Ku (Kp that caused this): '))
        Kp, Ki, Kd = calculate_zn_gains(Ku, Tu)
        print(f'\nZN Gains: Kp={Kp} Ki={Ki} Kd={Kd}')
        print(f'ros2 param set /pid_node kp {Kp}')
        print(f'ros2 param set /pid_node ki {Ki}')
        print(f'ros2 param set /pid_node kd {Kd}')


if __name__ == '__main__':
    log_dir = os.path.expanduser('~/robot_ws/logs')
    print('1. Auto-detect Ku from multiple ZN runs')
    print('2. Analyze single latest file')
    choice = input('Choose (1 or 2): ').strip()

    if choice == '1':
        auto_find_ku(log_dir)
    else:
        analyze_single(log_dir)

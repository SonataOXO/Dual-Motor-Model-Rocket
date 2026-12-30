import csv
import os
import numpy as np
from apogee_sim import C, I, tt, ci

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'flight-day', 'raw_log.csv')
LIFTOFF_T = 16.31
TIMES = (0.5, 1.0, 1.35)

def climb(n_motors, m0=0.710, cd=0.7, rho=1.0, prop=0.0211, d=0.06604, t_end=1.5):
    A = np.pi * (d / 2) ** 2; g = 9.81; t = v = h = 0.0; dt = 0.0005; out = []
    while t < t_end:
        m = m0 - n_motors * prop * min(np.interp(t, tt, ci) / I, 1)
        a = (n_motors * np.interp(t, C[:, 0], C[:, 1], right=0) - 0.5 * rho * cd * A * v * abs(v)) / m - g
        if h <= 0 and v <= 0 and a < 0: a = 0
        v += a * dt; h += v * dt; t += dt
        out.append((t, h, v))
    return np.array(out)

def read_log(path):
    t, raw = [], []
    with open(path, newline='', errors='replace') as f:
        for row in csv.reader(line for line in f if not line.startswith('#')):
            if row and row[0] != 't_s' and len(row) >= 3:
                t.append(float(row[0])); raw.append(float(row[2]))
    return np.array(t), np.array(raw)

if __name__ == '__main__':
    t, raw = read_log(LOG)
    sims = {n: climb(n) for n in (1, 2)}
    print('Flight 1: measured climb vs simulation (710 g, straight up, no wind)')
    print('after liftoff   measured   1 motor   2 motors')
    for k in TIMES:
        meas = np.interp(LIFTOFF_T + k, t, raw)
        s1, s2 = (np.interp(k, sims[n][:, 0], sims[n][:, 1]) for n in (1, 2))
        print('  %4.2f s       %5.1f m    %5.1f m    %5.1f m' % (k, meas, s1, s2))

    flight = (t > LIFTOFF_T) & (t < 25)
    i = np.argmax(np.where(flight, raw, -1e9))
    print('Highest reading: %.1f m at T+%.2f (%.2f s after liftoff)' % (raw[i], t[i], t[i] - LIFTOFF_T))

    after = t > 25
    onset = t[after][np.argmax(raw[after] < -1.0)]
    j = np.argmin(np.where(after, raw, 1e9))
    print('Fire heat at the barometer: reading below -1 m from T+%.2f, lowest %.1f m at T+%.1f, log ends T+%.1f'
          % (onset, raw[j], t[j], t[-1]))

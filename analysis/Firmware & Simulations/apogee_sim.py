import numpy as np
C = np.array([[0, 0], [0.049, 2.569], [0.116, 9.369], [0.184, 17.275], [0.237, 24.258], [0.282, 29.73], [0.297, 27.01],
              [0.311, 22.589], [0.322, 17.99], [0.348, 14.126], [0.386, 12.099], [0.442, 10.808], [0.546, 9.876],
              [0.718, 9.306], [0.879, 9.105], [1.066, 8.901], [1.257, 8.698], [1.436, 8.31], [1.59, 8.294], [1.612, 4.613], [1.65, 0]])
I = np.trapezoid(C[:, 1], C[:, 0])
tt = np.linspace(0, 1.65, 2000)
ci = np.concatenate([[0], np.cumsum(np.diff(tt) * 0.5 * (np.interp(tt[1:], C[:, 0], C[:, 1]) + np.interp(tt[:-1], C[:, 0], C[:, 1])))])

def fly(m0=0.710, cd=0.7, rho=1.0, rod=0.91, n_motors=2, prop=0.0211, d=0.06604):
    A = np.pi * (d / 2) ** 2; g = 9.81; t = v = h = 0.0; dt = 0.0005; v_rod = None; vmax = 0
    while True:
        m = m0 - n_motors * prop * min(np.interp(t, tt, ci) / I, 1)
        a = (n_motors * np.interp(t, C[:, 0], C[:, 1], right=0) - 0.5 * rho * cd * A * v * abs(v)) / m - g
        if h <= 0 and v <= 0 and a < 0: a = 0
        v += a * dt; h += v * dt; t += dt; vmax = max(vmax, v)
        if v_rod is None and h >= rod: v_rod = v
        if t > 1.7 and v <= 0: return dict(apogee_m=h, t_apogee_s=t, v_rod_ms=v_rod, v_max_ms=vmax)

if __name__ == '__main__':
    print('total impulse per motor %.2f Ns' % I)
    for rho, lab in ((1.0, 'Denver (~1600 m)'), (1.2, 'sea level')):
        for cd in (0.55, 0.7, 0.85):
            r = fly(cd=cd, rho=rho)
            print('%-17s Cd %.2f  apogee %5.1f m (%3.0f ft)  at %.1f s  max speed %4.1f m/s  off a 3 ft rod %.1f m/s'
                  % (lab, cd, r['apogee_m'], r['apogee_m'] * 3.281, r['t_apogee_s'], r['v_max_ms'], r['v_rod_ms']))
    for rod_ft in (3, 4, 6):
        print('rod %d ft: leaves at %.1f m/s' % (rod_ft, fly(rod=rod_ft * 0.3048)['v_rod_ms']))

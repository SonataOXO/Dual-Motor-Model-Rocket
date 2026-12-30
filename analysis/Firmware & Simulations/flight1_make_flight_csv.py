import os

FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'flight-day')
LIFTOFF = 16.31
START, END = 15.0, 29.40
VIDEO_OFFSET = 5.13
VIDEO_EVENTS = [(9.89, "GO tone starts (video audio)"), (10.80, "ignition: smoke puff and motor noise (video)"),
                (11.35, "lifts off the ground (video, approx)"), (11.50, "starts tipping left (video)"),
                (12.00, "flying nearly sideways (video)"), (12.70, "turns downward (video)"),
                (13.60, "ground impact puff (video)"), (13.78, "impact sound reaches camera (video audio)")]
PHASE_LABELS = {'WINDOW': "launch window opens (log)",
                'FALLBACK': "launch window ends, no launch detected (log)"}
LOG_EVENTS = [(16.31, "liftoff (first clear barometer rise, log T+16.31)"),
              (17.67, "highest barometer reading ~6.1 m"), (18.81, "impact spike in barometer")]

rows = []
with open(os.path.join(FOLDER, 'raw_log.csv'), errors='replace') as f:
    for line in f:
        p = line.strip().split(',')
        if len(p) < 7 or line.startswith(('#', 't_s')):
            continue
        t = float(p[0])
        if START <= t <= END:
            event = p[6].strip()
            if event == 'PHASE CHANGE':
                event = PHASE_LABELS.get(p[1], event)
            rows.append((t - LIFTOFF, p[2], p[4], event))
rows += [(vt + VIDEO_OFFSET - LIFTOFF, '', '', label) for vt, label in VIDEO_EVENTS]
rows += [(lt - LIFTOFF, '', '', label) for lt, label in LOG_EVENTS]
rows.sort(key=lambda r: (r[0], r[3] == ''))

with open(os.path.join(FOLDER, 'flight.csv'), 'w') as f:
    f.write("time_s,pressure_pa,temperature_c,altitude_agl_m,vertical_speed_ms,event\n")
    for t, alt, vel, ev in rows:
        ev = '"%s"' % ev if ev else ''
        f.write(f"{t:.3f},,,{alt},{vel},{ev}\n")
print(len(rows), 'rows written to', os.path.normpath(os.path.join(FOLDER, 'flight.csv')))

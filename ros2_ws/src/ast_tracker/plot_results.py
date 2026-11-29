#!/usr/bin/env python3
"""Usage: python3 plot_results.py run_st.csv run_ast.csv   (1 or more csv files)"""
import sys, os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

files = sys.argv[1:]
if not files:
    sys.exit(__doc__)
runs = {os.path.splitext(os.path.basename(f))[0]: pd.read_csv(f) for f in files}

print(f"{'run':20s} {'RMS ph1*':>9s} {'RMS ph2':>9s} {'RMS ph3*':>9s} {'chatter(v_cmd)':>15s}")
for name, df in runs.items():
    df['err'] = np.hypot(df.x - df.xr, df.y - df.yr)
    out = []
    for ph in (1, 2, 3):
        seg = df[df.phase == ph]
        if ph != 2:                       # skip the entry / jump transient (first 8 s)
            seg = seg[seg.t - seg.t.min() > 8]
        out.append(np.sqrt((seg.err ** 2).mean()) if len(seg) else float('nan'))
    chatter = np.abs(np.diff(df.v_cmd)).mean()
    print(f"{name:20s} {out[0]:9.4f} {out[1]:9.4f} {out[2]:9.4f} {chatter:15.5f}")
print("* first 8 s of phases 1 and 3 excluded (entry / step transient)")

fig, ax = plt.subplots(2, 3, figsize=(16, 9))
first = next(iter(runs.values()))
ax[0, 0].plot(first.xr, first.yr, 'k--', label='reference')
for n, df in runs.items():
    ax[0, 0].plot(df.x, df.y, label=n)
    ax[0, 0].plot(df.x.iloc[0], df.y.iloc[0], 'o')
    ax[0, 1].plot(df.t, df.err, label=n)
    ax[0, 2].plot(df.t, df.s1, label=f'{n} s1')
    ax[1, 0].plot(df.t, df.v_cmd, label=n, lw=0.7)
    ax[1, 1].plot(df.t, df.w_cmd, label=n, lw=0.7)
    ax[1, 2].plot(df.t, df.a1, label=f'{n} a1'); ax[1, 2].plot(df.t, df.a2, label=f'{n} a2')
titles = ['x-y plane (dot = start)', 'tracking error [m]', 's1', 'v_cmd [m/s]', 'w_cmd [rad/s]', 'gains alpha']
for a, t in zip(ax.flat, titles):
    a.set_title(t); a.grid(True); a.legend(fontsize=7)
    if t != titles[0]:
        a.set_xlabel('t [s]')
        for ph_t in first.t[first.phase.diff().fillna(0) != 0]:
            a.axvline(ph_t, color='gray', lw=0.8)
ax[0, 0].set_aspect('equal'); ax[0, 0].set_xlabel('x [m]'); ax[0, 0].set_ylabel('y [m]')
plt.tight_layout(); plt.savefig('comparison.png', dpi=130); print('saved comparison.png'); plt.show()

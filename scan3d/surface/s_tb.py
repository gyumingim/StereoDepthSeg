#!/usr/bin/env python3
"""surface_20261205: print MonoSDF tensorboard scalars (mean of first / last 100 steps) for a run dir.  python s_tb.py EXP_TIMESTAMP_DIR"""
import sys, glob
import numpy as np
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

ev = EventAccumulator(glob.glob(sys.argv[1] + "/plots/logs")[0]); ev.Reload()
for t in sorted(ev.Tags()["scalars"]):
    v = np.array([e.value for e in ev.Scalars(t)]); s = ev.Scalars(t)[-1].step
    print(f"{t:28s} first100 {v[:100].mean():.4f} last100 {v[-100:].mean():.4f} step {s}")

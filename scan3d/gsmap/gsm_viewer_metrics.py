"""Fixed 12-view ruler on one perf folder: gsm_walk2_compare.metrics() unchanged, only its folder pointed at
site/view_compare/perf/<cycle>/ (filled by gsm_viewer_perf.py shots). CPU only (LPIPS alex on CPU, 4 threads).

  python gsm_viewer_metrics.py <cycle>      -> site/view_compare/perf/<cycle>/metrics.json (+ prints the summary)
"""
import os, sys
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
os.nice(10)
import gsm_walk2_compare as C

if __name__ == "__main__":
    C.VC = C.VC / "perf" / sys.argv[1]
    assert (C.VC / "views.json").exists(), C.VC
    C.metrics()

"""walk2 viewer perf cycles (121801): headless fps probe + 12-view stills, Windows python + Playwright + installed Edge (headless only).

  python gsm_viewer_perf.py fps  <cycle> <name> <url> [--reps=2] [--w=1280 --h=720 --dsf=2]
        walk2.html (non-compare mode, UI visible) at w x h CSS px, device scale dsf; waits for the splats, then runs
        window.__walk.fpsProbe() (fixed route: 5 capture-point jumps + in-place 360 turns, >= 300 frames) `reps` times.
        Frame rate uncapped (--disable-gpu-vsync --disable-frame-rate-limit) so settings can be told apart above 60 fps.
        Appends one JSON line per run to runs/realism_20261129/viewer/fps.jsonl (GL_RENDERER, nvidia-smi state, results).
  python gsm_viewer_perf.py shots <cycle> name=url [name=url ...]
        gsm_walk2_shots.compare() unchanged (same camera lock, 960x540, pixel ratio 1, settle rule), but writing into
        site/view_compare/perf/<cycle>/ (views.json, true_vXX.png, photo_vXX.png copied in first) so the fixed ruler
        gsm_walk2_compare.metrics() can be run on that folder alone (gsm_viewer_metrics.py, WSL).
Process priority: below normal (Edge children inherit it). One browser at a time. Never a visible window.
Headless Edge renders on the AMD Radeon iGPU of this PC (GL_RENDERER is logged): fps here are iGPU numbers, not the RTX 5080.
"""
import json, os, shutil, subprocess, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import psutil
psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
import gsm_walk2_shots as S
from playwright.sync_api import sync_playwright

SITE = Path(S.SITE)
PERF = SITE / 'view_compare' / 'perf'
RUN = HERE.parent / 'runs' / 'realism_20261129' / 'viewer'
FPS_ARGS = S.ARGS + ['--disable-gpu-vsync', '--disable-frame-rate-limit']


def opt(name, d):
    for a in sys.argv:
        if a.startswith(f'--{name}='):
            return type(d)(a.split('=', 1)[1])
    return d


def gpu_state():
    try:
        q = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,power.draw', '--format=csv,noheader'],
                           capture_output=True, text=True, timeout=20).stdout.strip()
        a = subprocess.run(['nvidia-smi', '--query-compute-apps=pid', '--format=csv,noheader'], capture_output=True, text=True, timeout=20).stdout.split()
        return {'nvidia': q, 'compute_apps': len(a), 'cpu_pct': psutil.cpu_percent(interval=1.0)}
    except Exception as e:  # noqa: BLE001
        return {'err': str(e)}


def fps(cycle, name, url):
    reps, w, h, dsf = opt('reps', 2), opt('w', 1280), opt('h', 720), opt('dsf', 2.0)
    log = {'console_errors': [], 'page_errors': [], 'failed_requests': [], 'responses': []}
    out = []
    with sync_playwright() as p:
        b = p.chromium.launch(channel='msedge', headless=True, args=FPS_ARGS if opt('uncap', 0) else S.ARGS)   # 11-30: uncapped flags stalled rAF for minutes -> off by default; fps from work time
        ctx = b.new_context(viewport={'width': w, 'height': h}, device_scale_factor=dsf)
        pg = ctx.new_page(); S.watch(pg, log)
        t0 = time.time(); pg.goto(S.BASE + url)
        pg.wait_for_function('window.__walk && window.__walk.splatReady', timeout=600_000); ready = round(time.time() - t0, 1)
        pg.wait_for_timeout(3000)
        for r in range(reps):
            g0 = gpu_state()
            # 11-30: warm = route passes not counted (first pass had a 52 s stall), sync = 1-px readPixels per frame so frame times
            # include the GPU work (without it headless rAF ran at 0.2 ms median = frames not waiting for the GPU)
            # 11-30: tmax = give up after tmax s (a thrown error inside the animation loop stops three.js rAF -> probe never resolves)
            res = pg.evaluate('''o => Promise.race([window.__walk.fpsProbe(o), new Promise(r => setTimeout(() => r({timeout: true,
                state: window.__walk.probeState ? window.__walk.probeState() : null, errors: window.__walk.errors.slice(0, 5)}), o.tmax * 1000))])''',
                {'warm': opt('warm', 1), 'sync': bool(opt('sync', 0)), 'pause': opt('pause', 0.0), 'tmax': opt('tmax', 600.0)})
            if res.get('timeout'):
                res.update(frames=0, mean_fps=None, low1_fps=None, median_ms=None, canvas=None, gl=None)
            row = {'made': time.strftime('%F %T'), 'cycle': cycle, 'name': name, 'url': url, 'rep': r, 'viewport': [w, h, dsf],
                   'splat_ready_s': ready, 'uncap': opt('uncap', 0), 'gpu_before': g0, 'igpu': pg.evaluate('window.__walk.igpu'), **res,
                   'errors_js': pg.evaluate('window.__walk.errors')}
            bad = [x for x in log['responses'] if x[0] >= 400]
            row['console_errors'], row['page_errors'], row['http_errors'] = log['console_errors'][:5], log['page_errors'][:5], bad[:5]
            if r == 0:   # V1 check: what the page shows to the user
                row['gpu_text'] = pg.evaluate("document.getElementById('gpu').textContent")
                row['gpu_warn_class'] = pg.evaluate("document.getElementById('gpu').classList.contains('warn')")
            with open(RUN / 'fps.jsonl', 'a', encoding='utf-8') as f:   # 11-30: one line per rep, written at once (power-loss safe)
                f.write(json.dumps(row, ensure_ascii=False) + '\n')
            out.append(row); print(json.dumps({k: row[k] for k in ('name', 'rep', 'frames', 'mean_fps', 'low1_fps', 'max_ms', 'work_fps', 'work_low1_fps', 'work_median_ms', 'work_max_ms', 'warm_max_ms', 'switches', 'sw_max_ms', 'n_over_50ms', 'canvas') if k in row}), flush=True)
            print('  gl', row['gl'], '| gpu', g0, flush=True)
        try:   # 11-30: with vsync off on the iGPU the page screenshot can time out -> optional
            pg.screenshot(path=str(RUN / cycle / f'fps_{name}.png'), timeout=60_000)
        except Exception as e:  # noqa: BLE001
            print('screenshot skipped', str(e)[:80], flush=True)
        ctx.close(); b.close()
    bad = [x for x in log['responses'] if x[0] >= 400]
    print('errors', log['console_errors'][:5], log['page_errors'][:5], bad[:5], flush=True)


def shots(cycle, pairs):
    d = PERF / cycle; d.mkdir(parents=True, exist_ok=True)
    vc = SITE / 'view_compare'
    shutil.copyfile(vc / 'views.json', d / 'views.json')
    for f in list(vc.glob('true_v[0-9][0-9].png')) + list(vc.glob('photo_v[0-9][0-9].png')) + [vc / 'true.json']:
        if not (d / f.name).exists():
            shutil.copyfile(f, d / f.name)
    S.VC = str(d)
    names = []
    for a in pairs:
        k, u = a.split('=', 1); S.VARIANTS[k] = u; names.append(k)
    S.compare(names)


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    (RUN / args[1]).mkdir(parents=True, exist_ok=True)
    if args[0] == 'fps':
        fps(args[1], args[2], args[3])
    elif args[0] == 'shots':
        shots(args[1], args[2:])

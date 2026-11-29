"""Headless browser captures for the walk2 compare (Windows python + Playwright, installed Edge, headless: never opens a window).

  python gsm_walk2_shots.py compare [variant ...]   12 views of view_compare/views.json, exact camera (pose + Kr intrinsics, 960x540,
                                                    pixel ratio 1, black background, UI and capture dots hidden) -> view_compare/<variant>_vXX.png
  python gsm_walk2_shots.py phone                   walk2.html at a phone viewport (390x844, touch, lite file), load times with and
                                                    without 4x CPU throttle, one screenshot -> view_compare/phone_*.png
Variants: old = walk.html (GaussianSplats3D 0.4.7, flat 3DGS .splat, SH 0; served unchanged except two hook lines patched in on the fly
          so the camera can be set: walk.html on disk is not modified)
          spark = walk2.html Spark 2.4, 2DGS surfels, SH 3, float32 centres (desktop default), fade off
          sparkfade = same with the path fade on (what a desktop user sees)
          spark3d = Spark, enable2DGS off (flat 3DGS of the same file)
          sparklite = phone file (400k, SH 1, 16-bit packed)
          mesh = walk2.html mesh mode (textured mesh, the hidden skeleton)
Needs the site at http://127.0.0.1:8821/ and the GPU slot (gsm_walk2_compare.py hold) unless --no-slot.
"""
import json, os, sys, time
import numpy as np
from playwright.sync_api import sync_playwright

BASE = 'http://127.0.0.1:8821/'
SITE = r'C:\Users\a3162\scan3d_handoff\site'
VC = os.path.join(SITE, 'view_compare')
ARGS = ['--use-angle=d3d11', '--enable-gpu', '--ignore-gpu-blocklist']
VARIANTS = {
    'old': 'walk.html?q=full',
    'spark': 'walk2.html?cmp=1&q=full&fade=0',
    'sparkfade': 'walk2.html?cmp=1&q=full&fade=1',
    'spark3d': 'walk2.html?cmp=1&q=full&gs=3d&fade=0',
    'sparklite': 'walk2.html?cmp=1&q=lite&fade=0',
    'mesh': 'walk2.html?cmp=1&q=lite&fade=0',
}
VIEWS_ONLY = set()
INIT = r"""
window.__noDots = true;
window.__setCV = (T, K, W, H) => { window.__cv = {T, K, W, H}; window.__cvN = 0;
  window.__cvLock = (cam, renderer, scene, THREE) => { const c = window.__cv;
    if (!window.__cvInit) { window.__cvInit = 1; renderer.setPixelRatio(1); renderer.setSize(c.W, c.H); scene.background = new THREE.Color(0); }
    const T = c.T, M = new THREE.Matrix4().set(T[0][0], -T[0][1], -T[0][2], T[0][3], T[1][0], -T[1][1], -T[1][2], T[1][3], T[2][0], -T[2][1], -T[2][2], T[2][3], 0, 0, 0, 1);
    cam.position.set(T[0][3], T[1][3], T[2][3]); cam.quaternion.setFromRotationMatrix(M); cam.updateMatrixWorld(true);
    const n = 0.03, f = 80, fx = c.K[0][0], fy = c.K[1][1], cx = c.K[0][2], cy = c.K[1][2];
    const P = new THREE.Matrix4().set(2 * fx / c.W, 0, 1 - 2 * cx / c.W, 0, 0, 2 * fy / c.H, 2 * cy / c.H - 1, 0, 0, 0, -(f + n) / (f - n), -2 * f * n / (f - n), 0, 0, -1, 0);
    cam.projectionMatrix.copy(P); cam.projectionMatrixInverse.copy(P).invert(); window.__cvN++; }; };
"""
PATCH = [("function applyCam() { const cp = Math.cos(st.pitch);",
          "function applyCam() { if (window.__cvLock) { window.__cvLock(cam, renderer, scene, THREE); return; } const cp = Math.cos(st.pitch);"),
         ("g.visible = d > 0.25 && d < 7", "g.visible = !window.__noDots && d > 0.25 && d < 7")]


def launch(p):
    return p.chromium.launch(channel='msedge', headless=True, args=ARGS)


def watch(pg, log):
    pg.on('console', lambda m: m.type == 'error' and log['console_errors'].append(m.text[:300]))
    pg.on('pageerror', lambda e: log['page_errors'].append(str(e)[:300]))
    pg.on('requestfailed', lambda r: log['failed_requests'].append(r.url))
    pg.on('response', lambda r: log['responses'].append([r.status, r.url.split('?')[0]]))


def patch_walk(route):
    r = route.fetch(); s = r.text()
    for a, b in PATCH:
        assert s.count(a) == 1, a
        s = s.replace(a, b)
    route.fulfill(response=r, body=s)


def gl_info(pg):
    return pg.evaluate("""() => { const c = document.createElement('canvas').getContext('webgl2'); if (!c) return 'no webgl2';
      const e = c.getExtension('WEBGL_debug_renderer_info'); return e ? c.getParameter(e.UNMASKED_RENDERER_WEBGL) : 'webgl2'; }""")


def shot(pg, path):
    pg.screenshot(path=path, clip={'x': 0, 'y': 0, 'width': 960, 'height': 540})


def compare(names):
    vj = json.load(open(os.path.join(VC, 'views.json')))
    log = {'made': time.strftime('%Y-%m-%d %H:%M:%S'), 'variants': {}, 'console_errors': [], 'page_errors': [], 'failed_requests': [], 'responses': []}
    import cv2
    with sync_playwright() as p:
        b = launch(p)
        for name in names:
            ctx = b.new_context(viewport={'width': 960, 'height': 540}, device_scale_factor=1)
            ctx.add_init_script(INIT)
            if name == 'old':
                ctx.route('**/walk.html*', patch_walk)
            pg = ctx.new_page(); watch(pg, log)
            t0 = time.time(); pg.goto(BASE + VARIANTS[name]); gl = gl_info(pg)
            if name == 'old':
                pg.add_style_tag(content='.ui,#joy{display:none!important}')
            pg.wait_for_function('window.__walk && window.__walk.splatReady', timeout=600_000)
            info = {'url': VARIANTS[name], 'gl': gl, 'splat_ready_s': round(time.time() - t0, 1),
                    'splat_info': pg.evaluate('window.__walk.splatInfo || null'), 'fade_frac': pg.evaluate('window.__walk.fadeFrac ?? null')}
            if name == 'mesh':
                pg.evaluate("window.__walk.setMode('mesh')"); t1 = time.time()
                pg.wait_for_function('window.__walk.meshReady', timeout=600_000); info['mesh_ready_s'] = round(time.time() - t1, 1)
            stab = []
            for k, v in enumerate([v for v in vj['views'] if not VIEWS_ONLY or v['id'] in VIEWS_ONLY]):
                pg.evaluate('([T, K, W, H]) => window.__setCV(T, K, W, H)', [v['T'], vj['K'], vj['W'], vj['H']])
                pg.wait_for_timeout(6000 if k == 0 else 3500)
                f = os.path.join(VC, f"{name}_{v['id']}.png"); shot(pg, f)
                pg.wait_for_timeout(1500); f2 = os.path.join(VC, '_tmp.png'); shot(pg, f2)
                a, c = cv2.imread(f).astype(np.float32), cv2.imread(f2).astype(np.float32)
                stab.append(round(float(np.abs(a - c).mean()), 3))
                if stab[-1] > 0.5:                      # not settled yet: keep the later frame
                    os.replace(f2, f)
                print(name, v['id'], 'settle diff', stab[-1], flush=True)
            info['settle_mean_abs_diff'] = stab; info['lock_calls'] = pg.evaluate('window.__cvN')
            info['errors_js'] = pg.evaluate('window.__walk.errors')
            log['variants'][name] = info; ctx.close()
        b.close()
    if os.path.exists(os.path.join(VC, '_tmp.png')): os.remove(os.path.join(VC, '_tmp.png'))
    log['responses'] = sorted({tuple(x) for x in log['responses']})
    old = {}
    fp = os.path.join(VC, 'shots.json')
    if os.path.exists(fp):
        old = json.load(open(fp))
        for k, v in old.get('variants', {}).items():
            log['variants'].setdefault(k, v)
    json.dump(log, open(fp, 'w'), indent=1, ensure_ascii=False)
    print(json.dumps({k: {kk: vv for kk, vv in v.items() if kk != 'settle_mean_abs_diff'} for k, v in log['variants'].items()}, indent=1))
    print('errors', log['console_errors'], log['page_errors'], log['failed_requests'], [r for r in log['responses'] if r[0] >= 400])


def phone():
    log = {'made': time.strftime('%Y-%m-%d %H:%M:%S'), 'runs': [], 'console_errors': [], 'page_errors': [], 'failed_requests': [], 'responses': []}
    with sync_playwright() as p:
        b = launch(p)
        for throttle in (1, 4):
            ctx = b.new_context(viewport={'width': 390, 'height': 844}, device_scale_factor=3, is_mobile=True, has_touch=True)
            pg = ctx.new_page(); watch(pg, log)
            cdp = ctx.new_cdp_session(pg); cdp.send('Emulation.setCPUThrottlingRate', {'rate': throttle})
            t0 = time.time(); pg.goto(BASE + 'walk2.html'); dom = time.time() - t0
            pg.wait_for_function('window.__walk && window.__walk.splatReady', timeout=600_000); ready = time.time() - t0
            pg.wait_for_timeout(3000)
            fps = pg.evaluate("""() => new Promise(r => { let n = 0; const t0 = performance.now(); const f = () => { n++; if (performance.now() - t0 < 4000) requestAnimationFrame(f); else r(n / 4); }; requestAnimationFrame(f); })""")
            run = {'cpu_throttle': throttle, 'goto_s': round(dom, 1), 'splat_ready_s': round(ready, 1), 'splat_load_ms_in_page': pg.evaluate('window.__walk.splatLoadMs'),
                   'splat_info': pg.evaluate('window.__walk.splatInfo'), 'fade_frac': pg.evaluate('window.__walk.fadeFrac'), 'fps_headless_desktop_gpu': fps,
                   'errors_js': pg.evaluate('window.__walk.errors'), 'gl': gl_info(pg)}
            f = os.path.join(VC, f'phone_t{throttle}.png'); pg.screenshot(path=f); run['shot'] = f
            if throttle == 1:
                pg.evaluate('window.__walk.toggleMap(true)'); pg.evaluate('window.__walk.setBig(true)'); pg.wait_for_timeout(800)
                pg.screenshot(path=os.path.join(VC, 'phone_map.png')); pg.evaluate('window.__walk.setBig(false)')
                pg.evaluate("window.__walk.setMode('mesh')"); t1 = time.time(); pg.wait_for_function('window.__walk.meshReady', timeout=600_000)
                run['mesh_ready_s'] = round(time.time() - t1, 1); pg.wait_for_timeout(1500); pg.screenshot(path=os.path.join(VC, 'phone_mesh.png'))
            log['runs'].append(run); print(run, flush=True); ctx.close()
        b.close()
    log['responses'] = sorted({tuple(x) for x in log['responses']})
    json.dump(log, open(os.path.join(VC, 'phone.json'), 'w'), indent=1, ensure_ascii=False)
    print('errors', log['console_errors'], log['page_errors'], log['failed_requests'], [r for r in log['responses'] if r[0] >= 400])


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if '--no-slot' not in sys.argv:
        assert os.path.exists(os.path.join(VC, '_slot_open')), 'GPU slot not open (run gsm_walk2_compare.py hold in WSL first)'
    for a in args[1:]:                       # diagnostic variants: name=url (relative to the site)
        if '=' in a.split('?')[0]:
            k, u = a.split('=', 1); VARIANTS[k] = u
    only = [a for a in sys.argv if a.startswith('--views=')]
    if only: VIEWS_ONLY.update(only[0][8:].split(','))
    if args[0] == 'compare':
        compare([a.split('=', 1)[0] if '=' in a.split('?')[0] else a for a in args[1:]] or list(VARIANTS))
    elif args[0] == 'phone':
        phone()

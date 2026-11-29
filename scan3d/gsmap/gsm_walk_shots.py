"""Headless checks for site/walk.html (Windows python + Playwright, never opens a visible window).

  python gsm_walk_shots.py bake     -> renders walk.html?bake=map and saves walk/minimap.jpg (ortho top view of the mesh)
  python gsm_walk_shots.py shots    -> screenshots: splat view, mesh view, minimap at 2 capture points, console errors -> walk/shots/
Needs the site served at http://127.0.0.1:8821/ .
"""
import base64, json, os, sys, time
from playwright.sync_api import sync_playwright

URL = 'http://127.0.0.1:8821/walk.html'
SITE = r'C:\Users\a3162\scan3d_handoff\site'
OUT = os.path.join(SITE, 'walk', 'shots')
ARGS = ['--use-angle=d3d11', '--enable-gpu', '--ignore-gpu-blocklist', '--enable-unsafe-swiftshader']


def launch(p):
    return p.chromium.launch(channel='msedge', headless=True, args=ARGS)   # installed Edge, headless (no window)


def gl_info(page):
    return page.evaluate("""() => { const c = document.createElement('canvas').getContext('webgl2'); if (!c) return 'no webgl2';
      const e = c.getExtension('WEBGL_debug_renderer_info'); return e ? c.getParameter(e.UNMASKED_RENDERER_WEBGL) : 'webgl2'; }""")


def bake():
    with sync_playwright() as p:
        b = launch(p); pg = b.new_page(viewport={'width': 800, 'height': 600})
        pg.goto(URL + '?bake=map'); print('GL:', gl_info(pg))
        pg.wait_for_function('window.__bake', timeout=300_000)
        url, wh = pg.evaluate('[window.__bake, window.__bakeWH]')
        open(os.path.join(SITE, 'walk', 'minimap.jpg'), 'wb').write(base64.b64decode(url.split(',', 1)[1]))
        print('minimap', wh); b.close()


def shots(caps=(30, 12), q='full'):
    os.makedirs(OUT, exist_ok=True)
    log = {'made': time.strftime('%Y-%m-%d %H:%M:%S'), 'url': URL, 'console_errors': [], 'page_errors': [], 'failed_requests': [], 'shots': []}
    with sync_playwright() as p:
        b = launch(p); pg = b.new_page(viewport={'width': 1280, 'height': 760})
        pg.on('console', lambda m: m.type == 'error' and log['console_errors'].append(m.text))
        pg.on('pageerror', lambda e: log['page_errors'].append(str(e)))
        pg.on('requestfailed', lambda r: log['failed_requests'].append(r.url))
        pg.on('response', lambda r: r.status >= 400 and log['failed_requests'].append(f'{r.status} {r.url}'))
        pg.goto(f'{URL}?q={q}'); log['gl'] = gl_info(pg)
        t = time.time(); pg.wait_for_function('window.__walk && window.__walk.splatReady', timeout=600_000); log['splat_load_s'] = round(time.time() - t, 1)

        def snap(name, wait=2500):
            pg.wait_for_timeout(wait)   # let the splat sort settle
            f = os.path.join(OUT, name + '.png'); pg.screenshot(path=f); log['shots'].append({'file': f, 'state': pg.evaluate('window.__walk.state')}); print(name)
        for k, i in enumerate(caps):
            pg.evaluate(f'window.__walk.jump({i}, true)'); pg.evaluate('window.__walk.toggleMap(true)')
            snap(f'splat_cap{i}', 8000 if k == 0 else 4000)   # first full sort of 1.8M splats on CPU takes a few s
            if k == 0:
                pg.evaluate("window.__walk.setMode('mesh')")
                t = time.time(); pg.wait_for_function('window.__walk.meshReady', timeout=600_000); log['mesh_load_s'] = round(time.time() - t, 1)
                snap(f'mesh_cap{i}')
                pg.evaluate('window.__walk.toggleGen()'); snap(f'mesh_gen_cap{i}'); pg.evaluate('window.__walk.toggleGen()')
                pg.evaluate("window.__walk.setMode('splat')")
            pg.evaluate('window.__walk.setBig(true)'); snap(f'map_big_cap{i}'); pg.evaluate('window.__walk.setBig(false)')
        # capture dots: look along the path, downwards
        pg.evaluate('''(() => { const W = window.__walk; W.jump(20, true); const s = W.state; })()''')
        pg.wait_for_timeout(300)
        pg.evaluate('''fetch('walk/walk_data.json').then(r => r.json()).then(d => { const a = d.captures[20].pos, b = d.captures[23].pos;
            window.__walk.look(Math.atan2(b[0] - a[0], b[2] - a[2]), -0.55); })''')
        snap('splat_dots_cap20', 4000)
        # walk test: hold W for 2 s from the last capture, record the movement and the floor-relative height
        s0 = pg.evaluate('window.__walk.state'); pg.keyboard.down('KeyW'); pg.wait_for_timeout(2000); pg.keyboard.up('KeyW'); pg.wait_for_timeout(1200)
        s1 = pg.evaluate('window.__walk.state'); log['walk_test'] = {'before': s0, 'after': s1}; snap('splat_after_walk')
        b.close()
    # phone: lite splats, touch, portrait
    with sync_playwright() as p:
        b = launch(p); ctx = b.new_context(viewport={'width': 412, 'height': 860}, device_scale_factor=2, is_mobile=True, has_touch=True)
        pg = ctx.new_page(); pg.on('pageerror', lambda e: log['page_errors'].append('phone ' + str(e)))
        pg.on('console', lambda m: m.type == 'error' and log['console_errors'].append('phone ' + m.text))
        pg.goto(URL); t = time.time(); pg.wait_for_function('window.__walk && window.__walk.splatReady', timeout=600_000); log['phone_lite_load_s'] = round(time.time() - t, 1)
        pg.evaluate(f'window.__walk.jump({caps[0]}, true)'); pg.wait_for_timeout(2500)
        f = os.path.join(OUT, f'phone_lite_cap{caps[0]}.png'); pg.screenshot(path=f); log['shots'].append({'file': f}); b.close()
    json.dump(log, open(os.path.join(OUT, 'shots.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print(json.dumps({k: log[k] for k in log if k != 'shots'}, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    bake() if sys.argv[1:] == ['bake'] else shots()

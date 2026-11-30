#!/usr/bin/env python3
"""realism 11-30 ORCH v5: material for the user's morning blind pick  base_s0  vs  c05b  (the user's pick is final).

Pairs (same pose, one render per map, left/right randomised with a fixed seed, hidden key in R/morning/key.json):
 (a) held-out G1 partner frames (161, never trained on; ba2 poses, appear/common.partner_frames): the 4 where c05b gained most and the 2
     where it lost most by per-frame LPIPS in R/c05b/heldout.npz (c05b - base_s0). Third panel = the real photo (REC_IMG).
 (b) open side poses 199, 104, 112, 102, 186, 189, 190 (ruler_v2/side_poses.npz T[open], as r_pose_render.py). No photo exists.
 (c) 4 white-wall / ceiling close-ups: training keyframes with the largest MoGe fill share (inputs/fused_moge_b F == 2), at least 25
     keyframes apart; camera moved 0.3 m along the horizontal camera-right and yawed 15 deg about the world vertical (ba2 y) back toward
     the original target (step right -> turn left), side alternating R, L, R, L (same rule as ruler/views.json off-path views).
 (d) off-path fly-through: 120 frames, 30 fps, 960x540; the 41-keyframe window with the largest mean fill share, positions and
     rotations smoothed (Gaussian, sigma 2 keyframes), interpolated uniformly in keyframe index, then shifted 25 cm along the horizontal
     camera-right (no yaw). H.264 via the imageio_ffmpeg ffmpeg binary (libx264, yuv420p, crf 18); fallback cv2 'mp4v'.
Renders: r_v2.Map (2DGS / 3DGS as trained, SH 3, near 0.02, far 20); R_NO_ISP=1 is set by the cmd (= what the viewer shows; neither map
has an ISP). No border fill: the raw render is shown (photo panel = undistorted photo).
Outputs: site/realism/morning/pair_NN.jpg (A | B [| photo]), fly_A.mp4, fly_B.mp4, pairs.json (captions, NO key); R/morning/key.json;
R/morning/raw/<map>/*.png (unlabelled renders); site/morning_pick.html.
  python r_morning_pick.py plan     CPU only: selection + key + pairs.json + HTML (placeholders until rendered)
  python r_morning_pick.py render   GPU: everything
"""
import json, os, shutil, subprocess, sys, time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "appear")); sys.path.insert(0, str(HERE.parent / "gsmap"))
from common import REC_IMG, cams, partner_frames  # noqa: E402

S = HERE.parent; R = S / "runs/realism_20261129"; N = S / "runs/gsmap_20261125_121801_v2"
MAPS = dict(base_s0=N / "ffsonly_ba2/b/gs/gaussians.pt", c05b=R / "c05b/gs/gaussians.pt")
FB = R / "inputs/fused_moge_b"; RV = R / "ruler_v2"
SITE = Path("/mnt/c/Users/a3162/scan3d_handoff/site"); OUT = SITE / "realism/morning"; MD = R / "morning"
SIDE = [199, 104, 112, 102, 186, 189, 190]; SEED = 20261130; NFLY, FPS, WIN = 120, 30, 20
W, H = 960, 540


def unit(v):
    return v / max(np.linalg.norm(v), 1e-12)


def roty_world(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def right_h(T):
    r = T[:3, 0].copy(); r[1] = 0; return unit(r)   # ba2 world: y = vertical (down)


def side_move(T, dist, yaw_deg, side):
    """step `side` (+1 right / -1 left) along horizontal camera-right, yaw about world y back toward the original target."""
    rh = right_h(T) * side; Tn = T.copy(); Tn[:3, 3] = T[:3, 3] + dist * rh
    if yaw_deg:
        for a in (np.radians(yaw_deg), -np.radians(yaw_deg)):
            Rn = roty_world(a) @ T[:3, :3]
            if Rn[:, 2] @ rh < 0:   # forward now leans against the step direction = back toward the target
                Tn[:3, :3] = Rn; break
    return Tn


def quat(Rm):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(Rm).as_quat()


def fill_share(kf):
    sh = {}
    for k in kf:
        p = FB / f"{int(k):05d}.npz"
        sh[int(k)] = float((np.load(p)["F"] == 2).mean()) if p.exists() else 0.0
    return sh


def fly_path(kf, T, sh):
    from scipy.ndimage import gaussian_filter1d
    from scipy.spatial.transform import Rotation, Slerp
    s = np.array([sh[int(k)] for k in kf]); m = np.convolve(s, np.ones(2 * WIN + 1) / (2 * WIN + 1), mode="valid")
    c = int(np.argmax(m)) + WIN; lo, hi = c - WIN, c + WIN + 1
    P = gaussian_filter1d(T[:, :3, 3], 2, axis=0, mode="nearest")
    q = np.array([quat(t[:3, :3]) for t in T])
    for i in range(1, len(q)):                       # sign continuity before smoothing
        if q[i] @ q[i - 1] < 0: q[i] = -q[i]
    q = gaussian_filter1d(q, 2, axis=0, mode="nearest"); q /= np.linalg.norm(q, axis=1, keepdims=True)
    idx = np.arange(lo, hi); u = np.linspace(lo, hi - 1, NFLY)
    sl = Slerp(idx, Rotation.from_quat(q[lo:hi])); Rs = sl(u).as_matrix()
    Ps = np.stack([np.interp(u, idx, P[lo:hi, j]) for j in range(3)], 1)
    out = []
    for Rm, p in zip(Rs, Ps):
        t = np.eye(4); t[:3, :3] = Rm; t[:3, 3] = p; out.append(side_move(t, 0.25, 0, +1))
    return out, dict(kf_window=[int(kf[lo]), int(kf[hi - 1])], kf_index=[lo, hi - 1], mean_fill=float(m[c - WIN]),
                     path_m=float(np.linalg.norm(np.diff(Ps, axis=0), axis=1).sum()))


def plan():
    kf, T, K, (w, h), _ = cams(); assert (w, h) == (W, H)
    items = []
    z = np.load(R / "c05b/heldout.npz"); fr = z["frames"]; d = z["c05b__lpips"] - z["base_s0__lpips"]; o = np.argsort(d)
    _, TF = partner_frames()
    def spread(order, k, gap=30):   # skip near-duplicate frames (neighbouring partner frames show the same spot)
        out = []
        for i in order:
            if all(abs(int(fr[i]) - int(fr[j])) >= gap for j in out): out.append(int(i))
            if len(out) == k: break
        return out
    for kind, sel in (("gain", spread(o, 4)), ("loss", spread(o[::-1], 2))):
        for i in sel:
            f = int(fr[i])
            items.append(dict(sec="a", kind=kind, frame=f, d_lpips=round(float(d[i]), 4), lpips_base_s0=round(float(z["base_s0__lpips"][i]), 4),
                              lpips_c05b=round(float(z["c05b__lpips"][i]), 4), T=TF[f], K=K, photo=str(REC_IMG / f"{f:05d}.jpg")))
    sp = np.load(RV / "side_poses.npz"); P = sp["T"][sp["open"]]
    for i in SIDE:
        items.append(dict(sec="b", kind="side", pose=i, T=P[i], K=sp["K"].astype(np.float64)))
    sh = fill_share(kf); order = np.argsort([-sh[int(k)] for k in kf]); pick = []
    for ci in order:
        if all(abs(int(ci) - p) >= 25 for p in pick): pick.append(int(ci))
        if len(pick) == 4: break
    for j, ci in enumerate(pick):
        side = 1 if j % 2 == 0 else -1
        items.append(dict(sec="c", kind="closeup", kf=int(kf[ci]), fill=round(sh[int(kf[ci])], 3), side="R" if side > 0 else "L",
                          T=side_move(T[ci], 0.30, 15, side), K=K))
    fly, finfo = fly_path(kf, T, sh)
    rng = np.random.default_rng(SEED); m_ = len(items) + 1   # balanced: half the pairs (+video) swapped, random order
    sw = rng.permutation(np.arange(m_) < m_ // 2)
    names = list(MAPS)
    for n, (it, s) in enumerate(zip(items, sw[:-1]), 1):
        it["n"] = n; it["A"], it["B"] = (names[1], names[0]) if s else (names[0], names[1])
    flykey = dict(zip("AB", (names[1], names[0]) if sw[-1] else (names[0], names[1])))
    pub = lambda it: {k: v for k, v in it.items() if k not in ("T", "K", "A", "B", "photo", "lpips_base_s0", "lpips_c05b")}  # noqa: E731
    MD.mkdir(parents=True, exist_ok=True); OUT.mkdir(parents=True, exist_ok=True)
    key = dict(made=time.strftime("%F %T"), script=__file__, seed=SEED, maps={k: str(v) for k, v in MAPS.items()},
               pairs=[dict(pub(it), A=it["A"], B=it["B"], lpips_base_s0=it.get("lpips_base_s0"), lpips_c05b=it.get("lpips_c05b")) for it in items],
               fly=dict(flykey, **finfo), rule=__doc__)
    (MD / "key.json").write_text(json.dumps(key, indent=1))
    man = dict(made=key["made"], pairs=[pub(it) for it in items], fly=finfo, heldout=dict(n_frames=int(len(d)), n_better=int((d < 0).sum())), note="left/right key is in R/morning/key.json (not here)")
    (OUT / "pairs.json").write_text(json.dumps(man, indent=1))
    write_html(man)
    return items, fly, flykey


def to_bgr(rgb):
    a = rgb.cpu().numpy() if hasattr(rgb, "cpu") else rgb
    return (np.clip(a, 0, 1)[..., ::-1] * 255 + 0.5).astype(np.uint8)


def label(im, t):
    im = im.copy(); cv2.putText(im, t, (16, 52), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 0), 8, cv2.LINE_AA)
    cv2.putText(im, t, (16, 52), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (255, 255, 255), 3, cv2.LINE_AA); return im


class Vid:
    def __init__(self, path):
        self.path = path; self.p = None; self.cv = None
        try:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
            self.p = subprocess.Popen([exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(FPS),
                                       "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-preset", "medium",
                                       "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)
            self.codec = "h264 (libx264)"
        except Exception as e:   # noqa: BLE001
            print("ffmpeg unavailable, cv2 mp4v fallback:", e); self.cv = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
            self.codec = "mp4v (cv2)"

    def write(self, im):
        if self.p: self.p.stdin.write(np.ascontiguousarray(im).tobytes())
        else: self.cv.write(im)

    def close(self):
        if self.p:
            self.p.stdin.close(); rc = self.p.wait(); assert rc == 0, f"ffmpeg rc {rc}"
        else: self.cv.release()


def render(items, fly, flykey, Kfly):
    import torch
    import r_v2 as V
    raw = {}
    for nm, path in MAPS.items():
        mp = V.Map(str(path)); assert (mp.W, mp.H) == (W, H); rd = MD / "raw" / nm; rd.mkdir(parents=True, exist_ok=True); raw[nm] = {}
        for it in items:
            rgb, _, _ = mp.render(np.linalg.inv(it["T"]), it["K"], ed=False); im = to_bgr(rgb); raw[nm][it["n"]] = im
            cv2.imwrite(str(rd / f"pair_{it['n']:02d}.png"), im)
        v = Vid(MD / f"fly_{nm}.mp4")
        for t in fly:
            rgb, _, _ = mp.render(np.linalg.inv(t), Kfly, ed=False); v.write(to_bgr(rgb))
        v.close(); print("rendered", nm, mp.info, "video", v.codec, flush=True)
        del mp; torch.cuda.empty_cache()
    for it in items:
        pan = [label(raw[it["A"]][it["n"]], "A"), label(raw[it["B"]][it["n"]], "B")]
        if it.get("photo"):
            pan.append(label(cv2.imread(it["photo"]), "photo"))
        sep = np.full((H, 6, 3), 40, np.uint8); row = pan[0]
        for p in pan[1:]: row = np.hstack([row, sep, p])
        cv2.imwrite(str(OUT / f"pair_{it['n']:02d}.jpg"), row, [cv2.IMWRITE_JPEG_QUALITY, 90])
    for ab, nm in flykey.items():
        shutil.copyfile(MD / f"fly_{nm}.mp4", OUT / f"fly_{ab}.mp4")
    print("wrote", OUT, len(items), "pairs + fly_A/fly_B")


SEC = dict(
    a=("가려 둔 사진 자리 (학습에 안 쓴 사진 6 장)",
       "학습에 한 번도 안 쓴 실제 사진 위치에서 두 지도를 그렸습니다. 오른쪽 'photo' 가 진짜 사진입니다. "
       "점수(LPIPS, 낮을수록 사진과 닮음)로 c05b 후보가 가장 많이 좋아진 4 장과 가장 많이 나빠진 2 장을 일부러 같이 넣었습니다 (어느 쪽이 후보인지는 숨김). "
       "전체 @@NF@@ 장 중 후보가 점수로 나은 장면은 @@NB@@ 장이고, 나빠진 장면은 가장 나쁜 것도 차이가 작습니다."),
    b=("옆 시점 7 곳 (사진 없음)",
       "걸어간 길에서 벗어난 자리에서 본 모습입니다. 진짜 사진이 없으니 '방이 진짜처럼 보이는지' 만 보세요. 지난 검사에서 가장 나빴던 자리(186, 189, 190)도 들어 있습니다."),
    c=("흰 벽·천장 가까이 4 곳",
       "후보가 AI 깊이로 빈 곳을 가장 많이 메운 장면(흰 벽·천장)에서 옆으로 30 cm 옮기고 15° 돌려 봤습니다. 벽이 평평하고 뚫림·번짐·뒤가 비쳐 보임이 없는지 보세요."),
)


def write_html(man):
    cards = []
    for sec in "abc":
        t, expl = SEC[sec]; expl = expl.replace("@@NF@@", str(man["heldout"]["n_frames"])).replace("@@NB@@", str(man["heldout"]["n_better"])); cards.append(f'<h2>{t}</h2><p class="dim">{expl}</p>')
        for it in man["pairs"]:
            if it["sec"] != sec: continue
            n = it["n"]
            if sec == "a":
                cap = (f"사진 {it['frame']:05d} · 점수로 후보가 " + ("좋아진 장면" if it["kind"] == "gain" else "<b class=bad>나빠진 장면</b>")
                       + f" (LPIPS 차 {it['d_lpips']:+.3f})")
            elif sec == "b":
                cap = f"옆 시점 {it['pose']}"
            else:
                cap = f"키프레임 {it['kf']:05d} · AI 메움 {it['fill'] * 100:.0f} % · {'오른쪽' if it['side'] == 'R' else '왼쪽'}으로 30 cm"
            lab = "A | B | photo" if sec == "a" else "A | B"
            cards.append(f'''<div class="pair" id="p{n:02d}"><div class="cap"><b>#{n:02d}</b> {cap} <span class="dim">({lab})</span></div>
<a href="realism/morning/pair_{n:02d}.jpg" target="_blank"><img loading="lazy" src="realism/morning/pair_{n:02d}.jpg" alt="pair {n:02d}" onerror="this.parentNode.outerHTML='<div class=ph>그림 아직 없음 — 밤 큐(cmd_morning_pick)가 돌면 생깁니다</div>'"></a>
<div class="pick" data-n="{n:02d}"><label><input type="radio" name="q{n:02d}" value="A"> A</label><label><input type="radio" name="q{n:02d}" value="B"> B</label><label><input type="radio" name="q{n:02d}" value="같음"> 같음</label></div></div>''')
    f = man["fly"]
    cards.append(f'''<h2>벗어난 길로 날아 보기 (4 초 영상 2 개)</h2><p class="dim">AI 메움이 가장 많은 구간(키프레임 {f['kf_window'][0]:05d}–{f['kf_window'][1]:05d}, 약 {f['path_m']:.1f} m)을 걸은 길에서 옆으로 25 cm 비켜서 지나갑니다. '같이 재생' 으로 두 영상을 동시에 보세요.</p>
<div class="pair" id="pfly"><div class="vids"><figure><figcaption>A</figcaption><video id="vA" src="realism/morning/fly_A.mp4" muted loop playsinline controls preload="metadata"></video></figure>
<figure><figcaption>B</figcaption><video id="vB" src="realism/morning/fly_B.mp4" muted loop playsinline controls preload="metadata"></video></figure></div>
<button id="sync" type="button">같이 재생 / 멈춤</button>
<div class="pick" data-n="fly"><label><input type="radio" name="qfly" value="A"> A</label><label><input type="radio" name="qfly" value="B"> B</label><label><input type="radio" name="qfly" value="같음"> 같음</label></div></div>''')
    total = len(man["pairs"]) + 1
    html = HTML.replace("@@CARDS@@", "\n".join(cards)).replace("@@TOTAL@@", str(total)).replace("@@MADE@@", man["made"])
    (SITE / "morning_pick.html").write_text(html, encoding="utf-8")


HTML = r'''<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>아침 눈가림 고르기</title>
<style>
:root{--bg:#fff;--fg:#1a1a1a;--dim:#666;--line:#ddd;--good:#0a7a33;--bad:#b3261e;--card:#f6f6f4;--acc:#1b5fd1}
@media (prefers-color-scheme:dark){:root:not([data-theme=light]){--bg:#151515;--fg:#eee;--dim:#999;--line:#333;--good:#5cd38a;--bad:#ff8a80;--card:#1f1f1f;--acc:#7fb0ff}}
:root[data-theme=dark]{--bg:#151515;--fg:#eee;--dim:#999;--line:#333;--good:#5cd38a;--bad:#ff8a80;--card:#1f1f1f;--acc:#7fb0ff}
*{box-sizing:border-box} body{background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,sans-serif;margin:0 auto;max-width:1200px;padding:16px}
h1{font-size:1.4em;margin:.2em 0} h2{font-size:1.15em;margin-top:1.6em;border-top:1px solid var(--line);padding-top:.8em}
.concl{background:var(--card);border-left:4px solid var(--acc);padding:12px 14px;font-size:1.08em}
.dim{color:var(--dim)} .bad{color:var(--bad)} .box{background:var(--card);padding:10px 12px;margin:10px 0}
.pair{background:var(--card);padding:8px;margin:12px 0;border-radius:6px} .cap{margin-bottom:6px}
.pair img{width:100%;height:auto;display:block;border-radius:3px} .ph{padding:40px 10px;text-align:center;border:1px dashed var(--line);color:var(--dim)}
.pick{display:flex;gap:18px;margin-top:8px;font-size:1.05em} .pick label{cursor:pointer;padding:4px 10px;border:1px solid var(--line);border-radius:4px}
.pick label:has(input:checked){border-color:var(--acc);outline:2px solid var(--acc)}
.vids{display:flex;gap:8px;flex-wrap:wrap} .vids figure{flex:1 1 300px;margin:0} .vids video{width:100%;background:#000;border-radius:3px} figcaption{font-weight:700}
button{font:inherit;padding:6px 14px;margin-top:6px;cursor:pointer;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:4px}
#sum{position:sticky;top:0;z-index:2;border:1px solid var(--line)} textarea{width:100%;font:13px/1.4 ui-monospace,monospace;background:var(--bg);color:var(--fg);border:1px solid var(--line)}
table{border-collapse:collapse} td,th{border:1px solid var(--line);padding:3px 10px}
</style></head><body>
<p><a href="realism_progress.html">← 전체 진행</a></p>
<h1>아침 눈가림 고르기: 기준 지도 vs 후보 c05b</h1>
<div class="concl"><b>어느 쪽이 더 진짜 방 같나요? 고른 것이 다음 기준이 됩니다.</b><br>
장면마다 A 와 B 중 더 진짜 같은 쪽을 고르세요 (차이를 모르겠으면 '같음'). 어느 쪽이 후보인지는 숨겨 두었고 장면마다 좌우를 무작위로 바꿨습니다.
다 고른 뒤 맨 아래 글을 복사해서 보내 주시면 됩니다.</div>
<div class="box"><b>후보 c05b 는?</b> 카메라 깊이(FFS)가 빈 곳을 AI 깊이(MoGe-2, 정리한 것)로 메워 학습한 지도. 점수로는 지금까지 가장 좋았지만
(가려 둔 사진 161 장 평균 LPIPS -0.013), 미리 적은 자동 승격 규칙(6 구간 중 4 이상 좋아짐)을 3/6 으로 하나 모자라게 놓쳤습니다.
<b class="bad">솔직한 약점:</b> 무작위 구간 하나는 반복 4 번 모두 조금 나빠졌고, '벽 뒤가 비쳐 보임' 이 1.74 % → 1.96 % 로 조금 늘었습니다. 그래서 사람 눈으로 정합니다.</div>
<div class="box" id="sum"><b>지금까지:</b> <span id="cnt">A 0 · B 0 · 같음 0 · 안 고름 @@TOTAL@@</span>
<details><summary>보낼 글 (복사)</summary><textarea id="out" rows="4" readonly></textarea>
<textarea id="note" rows="2" placeholder="하고 싶은 말 (선택)"></textarea><button id="copy" type="button">복사</button> <button id="reset" type="button">모두 지우기</button> <span id="msg" class="dim"></span></details></div>
@@CARDS@@
<p class="dim">자료 만든 때: @@MADE@@ · 그림: realism/r_morning_pick.py (같은 자세에서 두 지도를 그대로 렌더, 보정 없음; 'photo' 는 실제 사진). 좌우 답은 서버의 runs/realism_20261129/morning/key.json 에만 있습니다.</p>
<script>
(function(){
  var KEY='morning_pick_v1', st={};
  try{st=JSON.parse(localStorage.getItem(KEY)||'{}')||{};}catch(e){st={};}
  function save(){try{localStorage.setItem(KEY,JSON.stringify(st));}catch(e){}}
  var picks=document.querySelectorAll('.pick');
  function upd(){
    var c={A:0,B:0,'같음':0},parts=[],miss=0;
    picks.forEach(function(p){var n=p.getAttribute('data-n'),v=st[n];if(v){c[v]++;parts.push(n+'='+(v==='같음'?'S':v));}else{miss++;parts.push(n+'=-');}});
    document.getElementById('cnt').textContent='A '+c.A+' · B '+c.B+' · 같음 '+c['같음']+' · 안 고름 '+miss;
    var note=st._note||'';
    document.getElementById('out').value='morning_pick base_s0 vs c05b: '+parts.join(' ')+' | A '+c.A+' B '+c.B+' S '+c['같음']+' none '+miss+(note?' | note: '+note:'');
  }
  picks.forEach(function(p){var n=p.getAttribute('data-n');
    p.querySelectorAll('input').forEach(function(i){if(st[n]===i.value)i.checked=true;i.addEventListener('change',function(){st[n]=i.value;save();upd();});});});
  var nt=document.getElementById('note');nt.value=st._note||'';nt.addEventListener('input',function(){st._note=nt.value;save();upd();});
  document.getElementById('copy').addEventListener('click',function(){var o=document.getElementById('out'),m=document.getElementById('msg');
    try{navigator.clipboard.writeText(o.value).then(function(){m.textContent='복사됨';},function(){o.select();try{document.execCommand('copy');m.textContent='복사됨';}catch(e){m.textContent='직접 선택해서 복사하세요';}});}
    catch(e){o.select();try{document.execCommand('copy');m.textContent='복사됨';}catch(e2){m.textContent='직접 선택해서 복사하세요';}}});
  document.getElementById('reset').addEventListener('click',function(){if(!confirm('고른 것을 모두 지울까요?'))return;st={};save();
    document.querySelectorAll('.pick input').forEach(function(i){i.checked=false;});nt.value='';upd();});
  var a=document.getElementById('vA'),b=document.getElementById('vB');
  document.getElementById('sync').addEventListener('click',function(){try{if(a.paused||b.paused){a.currentTime=0;b.currentTime=0;a.play();b.play();}else{a.pause();b.pause();}}catch(e){}});
  upd();
})();
</script>
</body></html>
'''


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "plan"
    items, fly, flykey = plan()
    print(json.dumps([{k: v for k, v in it.items() if k not in ("T", "K", "A", "B", "photo")} for it in items]))
    if mode == "render":
        render(items, fly, flykey, cams()[2])


if __name__ == "__main__":
    main()

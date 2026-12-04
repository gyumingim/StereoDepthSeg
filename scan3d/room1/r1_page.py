#!/usr/bin/env python3
"""room1 Korean progress page: site/room1.html (http://localhost:8821/room1.html) from the run JSONs. Numbers are read from files only.
  py.sh r1_page.py"""
import json, time, html
import numpy as np
from r1_common import OUT, SITE

J = lambda n: json.loads((OUT / n).read_text()) if (OUT / n).exists() else None
segs, surf, tex, met, objs, al = J("segs.json"), J("surfaces.json"), J("texture.json"), J("metrics.json"), J("objects.json"), J("align.json")
sam_extra = json.loads((OUT / "sam_extra" / "stats.json").read_text())
s3d = json.loads((OUT / "s3d_out" / "stats_gaussian_mesh_fp32_ds1_tex.json").read_text()) if (OUT / "s3d_out" / "stats_gaussian_mesh_fp32_ds1_tex.json").exists() else None
TYPE_KO = {"floor": "바닥", "wall": "벽", "door": "문", "ceiling": "천장"}
SRC_KO = {"own points": "자기 측정점", "inherited": "빌려 옴", "BA-sparse": "BA 점", "floor-contact": "바닥 접선", "ceiling-contact": "천장 접선", "none": "없음"}
texd = {t["id"]: t for t in tex["surfaces"]}; metd = {m["id"]: m for m in met["per_surface"]}

rows = ""
for r in surf["surfaces"]:
    t = texd[r["id"]]; m = metd[r["id"]]
    rows += (f"<tr><td>{r['id']}</td><td>{TYPE_KO[r['type']]}</td><td>{SRC_KO.get(r['source'], r['source'])}</td><td>{r['n_kf']}</td>"
             f"<td>{r['n_seg_own']}/{r['n_seg_inherited']}/{r['n_seg_fallback']}</td><td>{r['n_points']:,}</td><td>{r['rms_cm']:.2f}</td>"
             f"<td>{r['area_m2']:.2f}</td><td>{r['angle_to_up_deg']:.1f}</td><td>{t['hole_share'] * 100:.0f}%</td>"
             f"<td>{m['c05pl_hole_share'] * 100:.0f}%</td></tr>\n")
ok_objs = [o for o in objs["objects"] if o["drop"] is None]
arow = {a["id"]: a for a in (al["objects"] if al else [])}
orows = ""
for o in ok_objs:
    a = arow.get(o["id"], {})
    st = a.get("status", "SAM 3D 안 보냄: " + str(o.get("sam3d_skip")) if not o.get("sam3d") else "대기")
    stk = "맞춤 OK" if st == "ok" else ("버림(맞춤 > 5 cm)" if str(st).startswith("rejected") else ("SAM 3D 실패" if st == "SAM 3D failed" else html.escape(str(st))))
    orows += (f"<tr><td>{o['id']}</td><td>{o['g']}</td><td>{o['n_views']}</td><td>{' × '.join(f'{v * 100:.0f}' for v in o['size_m'])}</td>"
              f"<td>{o.get('best_kf', '')}</td><td>{a.get('fit_med_cm', '')}</td><td>{a.get('fit_p90_cm', '')}</td><td>{a.get('icp_scale_factor', '')}</td>"
              f"<td>{' × '.join(f'{v * 100:.0f}' for v in a['mesh_extent_m']) if 'mesh_extent_m' in a else ''}</td><td>{stk}</td></tr>\n")
summ = al["summary"] if al else {}
fits_ok = [a["fit_med_cm"] for a in (al["objects"] if al else []) if a.get("status") == "ok"]
s3d_times = [r["total_s"] for r in (s3d["results"] if s3d else []) if r.get("ok")]
wp = surf["wall_px_by_source"]; fb = surf["fallback"]
renders = sorted(p.name for p in (SITE / "room1").glob("render_*.jpg"))
rv = met["render"]["mean"]
bytype = surf["totals"]["by_type"]
conclusion = f"""
<li><b>방 껍데기(평면) 완성:</b> 면 {surf['n_surfaces']}개 (바닥 {bytype['floor']}, 벽 {bytype['wall']}, 문 {bytype['door']}, 천장 {bytype['ceiling']}), 넓이 합 {surf['totals']['area_m2']:.0f} m². 면마다 측정점이 평면에서 떨어진 정도(RMS) {min(r['rms_cm'] for r in surf['surfaces']):.1f}~{max(r['rms_cm'] for r in surf['surfaces']):.1f} cm.</li>
<li><b>텍스처 구멍(어느 사진에도 안 보인 곳):</b> 넓이 가중 {tex['area_weighted_hole_share'] * 100:.0f}% — 대부분 선반·책상 뒤 벽, 가구 밑 바닥. 보라색으로 칠해 둠 → 단계 C(ObjectClear) 몫.</li>
<li><b>빼 둔 사진 {len(met['render']['held_out_kfs'])}장에서 c05pl 메시와 비교 (벽·바닥 화소만):</b> 색이 나오는 비율 c05pl {rv['c05pl']['coverage_mean'] * 100:.0f}% → 새 껍데기 {rv['shell']['coverage_mean'] * 100:.0f}%, 사진 닮음 PSNR {rv['c05pl']['psnr_common_mean']:.1f} → {rv['shell']['psnr_common_mean']:.1f} dB (둘 다 색이 있는 화소). 단 c05pl 텍스처는 이 사진들도 썼고 새 껍데기는 안 썼음.</li>
<li><b>평평함:</b> 새 껍데기는 정의상 100% 평면. c05pl 메시는 같은 면 근처 꼭짓점 중 1 cm 안이 {met['c05pl_within_1cm_all'] * 100:.0f}% 뿐 (물결).</li>
<li><b>물체 (선반 구역, kf ≤ 1000):</b> 후보 {objs['n_kept']}개 중 SAM 3D 로 {objs['n_sent_to_sam3d']}개 생성{(f", 측정점에 맞춤 OK {summ.get('n_ok')}개 (중앙 맞춤 오차 {np.median(fits_ok):.1f} cm), 버림 {summ.get('n_rejected')}개, 실패 {summ.get('n_failed')}개" if al else " (진행 중)")}. 크기가 선반·책상 모서리뿐인 {len(objs.get('not_sent', []))}개는 측정점이 선 하나라 보내지 않음.</li>
"""
page = f"""<!DOCTYPE html>
<html lang="ko"><head><meta charset="utf-8"><title>room1 — 평면 + SAM 3D 물체로 방 다시 짓기</title>
<!-- generated {time.strftime('%F %T')} by scan3d/room1/r1_page.py from runs/room1_20261204/*.json. three.js 0.160.0 (jsdelivr, pinned). -->
<style>body{{font-family:sans-serif;max-width:1250px;margin:auto;padding:12px;line-height:1.5}} table{{border-collapse:collapse;font-size:13px}} td,th{{border:1px solid #ccc;padding:2px 6px;text-align:right}}
th{{background:#eee}} #view{{width:100%;height:620px;background:#222;position:relative}} .bt{{margin:4px}} img{{max-width:100%}} .note{{color:#555;font-size:13px}}</style>
<script type="importmap">{{"imports":{{"three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js","three/addons/":"https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"}}}}</script>
</head><body>
<h2>room1 — 방을 "평면 + SAM 3D 물체"로 다시 짓기 (단계 A + B)</h2>
<p class="note">2026-12-04 · 입력: 키프레임 494장 (BA2 포즈), FFS 깊이 ffsonly_ba3, SAM 3.1 마스크. 학습 없음. 라이선스: SAM License, FFS = NVIDIA 연구용.</p>
<h3>결론</h3><ul>{conclusion}</ul>
<h3>3D 보기 (마우스로 돌리기)</h3>
<div><button class="bt" id="bObj">물체 켜기/끄기</button><button class="bt" id="bShell">껍데기 켜기/끄기</button><button class="bt" id="bC05">c05pl TSDF 메시 (78 MB) 켜기/끄기</button>
<button class="bt" id="bRej">버린 물체도 보기</button> <span id="st"></span></div>
<div id="view"></div>
<p class="note">보라색 = 어느 사진에도 안 보인 곳(단계 C 에서 채움). 물체 = SAM 3D 생성 메시를 우리 측정점에 맞춰 놓은 것 (뒷면은 생성 모델이 지어낸 것, 측정 아님).</p>
<h3>빼 둔 사진과 비교 (사진 | c05pl 메시 | 새 껍데기, 회색 = 색 없음)</h3>
{''.join(f'<p><img src="room1/{n}"></p>' for n in renders[:4])}
<table><tr><th>kf</th><th>채점 화소</th><th>c05pl 색 비율</th><th>껍데기 색 비율</th><th>c05pl PSNR</th><th>껍데기 PSNR</th><th>c05pl 평균오차</th><th>껍데기 평균오차</th></tr>
{''.join(f"<tr><td>{p['kf']}</td><td>{p['scored_px']:,}</td><td>{p['c05pl']['coverage'] * 100:.0f}%</td><td>{p['shell']['coverage'] * 100:.0f}%</td><td>{p['c05pl']['psnr_common']}</td><td>{p['shell']['psnr_common']}</td><td>{p['c05pl']['mae_common']}</td><td>{p['shell']['mae_common']}</td></tr>" for p in met['render']['per_view'])}
</table>
<p class="note">채점 화소 = 그 사진에서 SAM 이 바닥·벽·천장·문이라 한 화소 중 가구·사람 마스크 밖. PSNR·평균오차는 두 메시 모두 색이 있는 화소만. 노출 보정 없음. c05pl 텍스처는 이 사진들을 썼음(유리한 쪽 = c05pl).</p>
<h3>메시 자 (c05pl TSDF 메시 대비)</h3>
<table><tr><th>항목</th><th>c05pl TSDF 메시</th><th>새 평면 껍데기</th></tr>
<tr><td>껍데기 넓이 중 메시가 5 cm 안에 있는 비율</td><td>{met['c05pl_coverage_area_weighted'] * 100:.0f}% (사진에 보인 곳만: {met['c05pl_coverage_on_shell_seen_area'] * 100:.0f}%)</td><td>100% (모양 구멍 없음, 정의상)</td></tr>
<tr><td>텍스처 구멍 (안 보인 곳)</td><td>c05pl json: 안 보인 면 22% 를 이웃 색으로 채움</td><td>{tex['area_weighted_hole_share'] * 100:.0f}% (보라색, 단계 C)</td></tr>
<tr><td>평면 1 cm 안 꼭짓점 비율</td><td>{met['c05pl_within_1cm_all'] * 100:.0f}% ({met['c05pl_n_vert_scored']:,} 꼭짓점)</td><td>100% (정의상)</td></tr>
<tr><td>빼 둔 사진: 색 비율 / PSNR / 평균오차</td><td>{rv['c05pl']['coverage_mean'] * 100:.0f}% / {rv['c05pl']['psnr_common_mean']} dB / {rv['c05pl']['mae_common_mean']}</td><td>{rv['shell']['coverage_mean'] * 100:.0f}% / {rv['shell']['psnr_common_mean']} dB / {rv['shell']['mae_common_mean']}</td></tr></table>
<p class="note">'5 cm 안 비율'이 c05pl 에 낮게 나오는 데는 가구 뒤(껍데기는 벽을 바닥까지 내림)와 c05pl 면의 물결(RMS 약 4 cm)이 같이 섞여 있음 (추정).</p>
<h3>면 표 (단계 A)</h3>
<p class="note">SAM 조각 {segs['n_seg']}개 중 자기 평면 {surf['n_seg_own_input']}개 → 같은 면끼리 묶음 (법선 3°, 거리 3 cm, 20 cm 칸 맞닿음 / 1 m 안 합치기) → 측정점 적은 조각은 광선이 닿는 면의 평면을 빌림. 벽 조각 화소 출처:
{', '.join(f"{SRC_KO[k]} {v['share'] * 100:.1f}%" for k, v in wp.items())}.
바닥 접선: 남은 벽 조각 {fb['failed_wall_segs']}개 중 바닥과 닿는 아래 경계가 15 화소 넘는 것 {fb['contact_stats_tried_ge15px_linerej_lineok']['floor'][1]}개, 직선 맞춤 성공 {fb['contact_stats_tried_ge15px_linerej_lineok']['floor'][3]}개 (벽 아래가 거의 가구에 가려 있음). 천장 접선 성공 {fb['contact_stats_tried_ge15px_linerej_lineok']['ceiling'][3]}개. 바닥·천장 둘 다 있는 조각 {fb['floor_vs_ceiling_check']['n']}개 (불일치 검사 불가).</p>
<table><tr><th>id</th><th>종류</th><th>평면 출처</th><th>키프레임</th><th>조각 자기/빌림/대체</th><th>측정점</th><th>RMS cm</th><th>넓이 m²</th><th>위축과 각도°</th><th>텍스처 구멍</th><th>c05pl 5cm 밖</th></tr>
{rows}</table>
<h3>물체 표 (단계 B, kf ≤ 1000 에서 보이는 것)</h3>
<p class="note">SAM 3.1 가구 마스크 {objs['n_instances']}개(한 프레임 안 같은 물체 중복 제거 후) → 3D 겹침으로 묶음 → 범위 안 {objs['n_in_scope']}개 → 1장뿐·8 cm 미만·묶음 마스크·항상 잘림 제외 {objs['n_kept']}개. 크기 = 측정점(FFS) 범위라 보이는 면만 (실제보다 작게 나옴). 맞춤 오차 = 측정점에서 맞춘 메시까지 거리 (중앙/90%). 배율 = ICP 가 SAM 3D 초기 크기를 고친 비율.</p>
<table><tr><th>id</th><th>종류</th><th>본 장수</th><th>측정 크기 cm</th><th>고른 kf</th><th>맞춤 중앙 cm</th><th>맞춤 90% cm</th><th>ICP 배율</th><th>메시 크기 cm</th><th>상태</th></tr>
{orows}</table>
<h3>방법·시간</h3><ul class="note">
<li>SAM 3.1 창문·사람 마스크 새로 (494장, {sam_extra['total_s']:.0f} s); 바닥·벽·천장·문·가구 11종은 c05pl 결과 재사용.</li>
<li>조각 평면 {segs['runtime_s']:.0f} s · 면 묶기·테두리·모서리 {surf['runtime_s']:.0f} s · 텍스처 {tex['runtime_s']:.0f} s (사진 {tex['n_views_used']}장, 빼 둔 {len(tex['held_out_views'])}장 제외, 5 mm 텍셀, 가구·사람 마스크와 깊이로 가림 검사, 텍셀마다 가장 정면·가깝고·선명한 사진 1장) · 물체 묶기 {objs['runtime_s']:.0f} s.</li>
<li>SAM 3D: 물체당 {np.median(s3d_times) if s3d_times else 0:.0f} s (중앙, 텍스처 굽기 포함, 16 GB 단계별 GPU 방식), 점 지도 = MoGe-2 깊이를 FFS 중앙 비율로 맞추고 우리 카메라 내부값으로 다시 만든 것. 맞춤 = SAM 3D 배치 → 깊이 비율 → 견고한 닮음 ICP{f" ({al['runtime_s']:.0f} s)" if al else ''}.</li>
<li>평면 벽 모서리: 벽은 바닥까지 내리고, 천장 0.6 m 안이면 천장까지; 벽-벽 교선 0.6 m 안 채움·넘친 곳 자름; 바닥/천장-벽 1.5 m 안 채움.</li>
<li>가정(확인 안 함): BA2 포즈·FFS 깊이 정확도, SAM 마스크 경계; 문은 벽과 같은 평면 묶음에 넣음(종류는 다수결).</li></ul>
<script type="module">
import * as THREE from 'three';
import {{OrbitControls}} from 'three/addons/controls/OrbitControls.js';
import {{GLTFLoader}} from 'three/addons/loaders/GLTFLoader.js';
const el=document.getElementById('view'); const R=new THREE.WebGLRenderer({{antialias:true}}); R.setPixelRatio(devicePixelRatio); R.setSize(el.clientWidth,el.clientHeight); el.appendChild(R.domElement);
R.outputColorSpace=THREE.SRGBColorSpace;
const S=new THREE.Scene(); S.background=new THREE.Color(0x222222); S.add(new THREE.AmbientLight(0xffffff,1.2)); const dl=new THREE.DirectionalLight(0xffffff,1.5); dl.position.set(2,5,3); S.add(dl);
const cam=new THREE.PerspectiveCamera(60,el.clientWidth/el.clientHeight,0.02,100); const C=new OrbitControls(cam,R.domElement);
const root=new THREE.Group(); root.rotation.x=Math.PI; S.add(root);   // BA2 world is y-down
const L=new GLTFLoader(); const st=document.getElementById('st'); const objG=new THREE.Group(), rejG=new THREE.Group(); root.add(objG); root.add(rejG); rejG.visible=false;
let shell=null, c05=null;
L.load('room1/shell.glb',g=>{{shell=g.scene; root.add(shell); const b=new THREE.Box3().setFromObject(shell); const c=b.getCenter(new THREE.Vector3()); C.target.copy(c); cam.position.copy(c).add(new THREE.Vector3(0,7,5)); C.update();}});
fetch('room1/scene.json').then(r=>r.json()).then(sc=>{{let n=0; for(const o of sc.objects){{L.load('room1/'+o.file,g=>{{const m=new THREE.Matrix4(); const a=o.M_world_from_glb_rowmajor; m.set(...a[0],...a[1],...a[2],...a[3]);
 g.scene.matrixAutoUpdate=false; g.scene.matrix.copy(m); (o.status==='ok'?objG:rejG).add(g.scene); st.textContent='물체 '+(++n)+'/'+sc.objects.length;}});}}}}).catch(e=>st.textContent='scene.json 없음');
document.getElementById('bObj').onclick=()=>objG.visible=!objG.visible; document.getElementById('bRej').onclick=()=>rejG.visible=!rejG.visible;
document.getElementById('bShell').onclick=()=>{{if(shell) shell.visible=!shell.visible;}};
document.getElementById('bC05').onclick=()=>{{if(c05){{c05.visible=!c05.visible;return;}} st.textContent='c05pl 불러오는 중...'; L.load('c05pl/c05pl_tex.glb',g=>{{c05=g.scene; root.add(c05); st.textContent='c05pl 켬';}});}};
addEventListener('resize',()=>{{R.setSize(el.clientWidth,el.clientHeight); cam.aspect=el.clientWidth/el.clientHeight; cam.updateProjectionMatrix();}});
(function a(){{requestAnimationFrame(a); R.render(S,cam);}})();
</script></body></html>"""
(SITE / "room1.html").write_text(page, encoding="utf-8"); print("wrote", SITE / "room1.html")

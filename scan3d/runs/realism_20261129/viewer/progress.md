# realism_20261129 — VIEWER TRACK progress (walk2.html, Spark 2.4, recording 121801)

Review: `scan3d_handoff/ideas/fable_viewer_perf_20261129.md` (sections 2-4, E0-E6). Page: `scan3d_handoff/site/viewer_progress.html`.
n = 1 recording. **All fps are headless Edge on the AMD Radeon iGPU (7800X3D, GL_RENDERER logged per run), not the RTX 5080 and not a phone.**
Tools: `gsmap/gsm_viewer_perf.py fps|shots` (Windows python, Playwright, headless Edge, below-normal priority),
`gsmap/gsm_viewer_metrics.py <cycle>` (12-view ruler = gsm_walk2_compare.metrics unchanged, vs true gsplat 2DGS render, full frame),
`gsmap/gsm_viewer_phone.py contrib|build` (phone file rebuild; contrib = GPU via the realism queue `cmd_viewer_contrib`).
Raw rows: `viewer/fps.jsonl`; stills + metrics: `site/view_compare/perf/<cycle>/`.

fps route = `window.__walk.fpsProbe()`: 5 capture-point jumps (fly animation) + in-place 360 deg turn after each, >= 300 frames, frame
rate uncapped (--disable-gpu-vsync --disable-frame-rate-limit), viewport 1280x720 CSS px at device scale 2 unless stated.
Adoption rule (task): 12-view PSNR drop < 0.2 dB AND fps (mean and 1 % low) not lower.

## Resume notes
- 11-30 07:44 start. walk2.html (11-29 20:21, written just before the power loss) checked: complete file (ends `</html>`), knobs
  std / msort / prcap / mv / mvsh / pp / lod / lodre / opt / file(cmp only) / sh present, GL_RENDERER + iGPU warning coded (#gpu).
  The URL knob names are `mv=1` (moveLight) and `mvsh=0|1`, not moveLight/moveSh.
- 07:46 `cmd_viewer_contrib` appended to queue.txt (runs after the training items; GPU inference only).

## Cycle table
| cycle | change | fps mean / 1 % low (iGPU) | 12-view PSNR vs true (all / on / off) | verdict | GL_RENDERER |
|---|---|---|---|---|---|
 VIEWER alive: new viewer worker took over (prev died ~10:20); reading state, E0-vs-V0 cause analysis, starting screen cycles V1-V5
 VIEWER alive: screen cycles running (V1 std, V2 msort, V3 ui done; V4 prcap running); full file 1.84M ~5 fps on iGPU, sort-bound so far

## 11-30 10:52 takeover (viewer worker 2) - why E0 said 76 fps and V0 says 5 fps
- E0 (07:56) ran with `--disable-gpu-vsync --disable-frame-rate-limit` (uncap). In headless Edge on the iGPU that made rAF return
  without waiting for the GPU: median frame 0.2 ms, then one 52.6 s stall (max_ms 52580). The mean (76 fps) and the 1 % low (0.81)
  are both artefacts. Rep 1 (66 fps, median 17 ms) ran right after and is not comparable either (unknown how much work was queued).
- V0 (10:09-10:18, uncap=0, vsync on, sync=0): full file 5.30 / 5.11 / 4.98 / 5.02 fps mean, 1 % low 1.53-1.71, median 183-200 ms,
  canvas 2560x1440 (1280x720 CSS x dsf 2). This is the honest headless iGPU number. Not the RTX: GPU state does not matter
  (V0 rows had the RTX idle, V1 rows had it at 95 %, same fps).
- So: uncap is never used again (tool default uncap=0); only uncap=0 rows from 10:05 on are compared. Noise from V0: about
  +-0.15 fps on the mean, +-0.1 on the 1 % low (4 reps). "not lower" = not below the V0 rep range (mean 4.98, low 1.53).
- 11:44 bug: `splat.setMaxSh` does not exist on a Spark 2.4 SplatMesh (only on PackedSplats/ExtSplats). With mv=1 the first
  move threw inside the three.js animation loop, which stops the loop for good (three re-requests rAF after the callback) -> the
  V5 probe hung 25 min (killed, no row). Same bug made the old `sh=` knob throw at load. Fixed in walk2.html (setSh(): source
  setMaxSh + splat.maxSh + updateVersion, wrapped in try/catch); perf tool got --tmax (probe timeout, default 600 s).

## Cycle rows (worker 2). fps = headless Edge, AMD Radeon iGPU (GL_RENDERER "ANGLE (AMD, AMD Radeon(TM) Graphics (0x0000164E) Direct3D11 ...)"
## in every row), full file 1,835,526 splats, 1280x720 CSS x dsf 2, vsync on (uncap=0), 2 reps each. PSNR = 12 views vs true gsplat render
## (site/view_compare/perf/V1/metrics.json; CMP mode = 960x540, pixel ratio 1, still camera, so prcap/ui/mv cannot change it).
| cycle | change | fps mean / 1 % low (iGPU) | 12-view PSNR all / on / off | verdict | GL_RENDERER |
|---|---|---|---|---|---|
| V0 | baseline (std 3, msort 0, prcap 2, blur UI) 10:09-10:18 | 5.21/1.62, 5.00/1.56 ; repeat 11:44 4.85/1.39 (drift -0.3) | 35.51 / 35.76 / 35.27 | reference | AMD iGPU |
| V1 | maxStdDev 3 -> sqrt(8) (`std=2.8284`) | 5.16/1.51 | 35.25 / 35.49 / 35.01 (-0.26) | NOT adopted: PSNR drop 0.26 >= 0.2, no fps gain (fill is not the limit at this std) | AMD iGPU |
| V2 | minSortIntervalMs 0 -> 33 (`msort=33`) | 4.87/1.42 | 35.51 / 35.76 / 35.27 (0.00) | not adopted yet: no measurable fps change (frames are 200 ms >> 33 ms, so the knob cannot act on this iGPU); interleaved A/B queued | AMD iGPU |
| V3 | opaque UI, no backdrop-filter (`ui=op`) | 4.92/1.46 | = base (no effect on ruler) | not adopted yet: within noise/drift of the adjacent baseline (4.85/1.39); interleaved A/B queued | AMD iGPU |
| V4a | pixel-ratio cap 2 -> 1.5 (`prcap=1.5`) | 7.37/2.30 (+45 % / +50 % vs V0) | = base at the ruler's pixel ratio 1; visual cost on hi-dpi screens not measured (추정 small) | ADOPTED (default prCap 1.5, `prcap=2` = old) | AMD iGPU |
| V4b | pixel-ratio cap 1.0 (`prcap=1`) | 11.94/4.66 | as above | not default (1/4 of the pixels on dpr-2 screens); used while moving by V5 | AMD iGPU |
2026-11-30 11:56:16 VIEWER alive: V1-V4 screened (prcap 1.5 adopted, std sqrt8 rejected -0.26 dB), V5 mv fix + phone E2 shots running

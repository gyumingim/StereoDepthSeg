# c04 — ladder rung 3: + PPISP per-photo appearance (written before running)

Hypothesis: per-photo exposure / white balance / vignetting / CRF modelled by PPISP (gsm_isp.py ppisp = pure-torch port of nv-tlabs/ppisp,
Apache-2.0, from appear_20261129) keeps brightness flicker out of the Gaussians, so walls look even and colours natural.
Change vs rung 2 config: `--isp ppisp --exposure 0` (the ISP replaces the per-image RGB gain + offset; same pairing as appear E1,
mixed variable stated). Novel views (ruler) use the per-camera part only (vignetting + CRF), identity per-frame.
Built on the best 3DGS config so far (c03 config if c03 beat c02 on R1 LPIPS, else c02 config) — decided from the numbers and logged.
Run: `scan3d/realism/run_c.sh c04 "<that config> --isp ppisp --exposure 0"`.
Gate: RULER.md template vs the CURRENT baseline; also reported vs the config it was built on.
Context: appear E1 (ppisp on 2DGS) results are logged as c00 and inform the prediction.

# twin0r2 - second same-seed re-run of twin0 on the current code (written 2026-12-01 02:57:07 ORCH v7, before running).
Reading only, rule fixed now: if twin0r2 G2 open lpips lies within the range of the other four baseline runs extended by 1 pooled SD
(0.2149 - 0.0018 .. 0.2194 + 0.0018) -> run-to-run noise accepted, baseline = mean of all 5 runs for the pooled reading, the label
"baseline under check" is removed from c05c / c27. If twin0r2 is >= 0.2194 (as high as twin0r or higher) AND twin2 (20:52, also current
code) is counted: current-code runs {twin2 0.2163, twin0r 0.2194, twin0r2} vs early runs {twin0 0.2149, twin1 0.2163} are compared;
a current-minus-early mean gap > 0.0035 is treated as DRIFT -> candidates since 20:32 are re-read against current-code baselines only.

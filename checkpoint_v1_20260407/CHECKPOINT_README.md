## Checkpoint V1 - 2026-04-07

UAV INS/GPS 5-Filter Comparison Project - Baseline Snapshot

This checkpoint captures the fully working state of the VBAKF-NG filter optimization project, including Monte Carlo validation and publication-quality figures. All subsequent work branches should start from a copy of this directory.

---

### Project Summary

Five error-state Kalman filters for INS/GPS integrated navigation under GPS anomaly scenarios (multipath, outage, degradation). The VBAKF-NG filter combines VB Normal-Gamma online R estimation with NIS-based adaptive Q scaling, achieving best performance in 10/13 statistical metrics across 50 Monte Carlo runs.

### Filter List

1. **EKF** - Standard error-state (PSINS kfupdate)
2. **UKF** - Error-state with fading memory (lambda = 1.00005)
3. **CKF** - Error-state with conservative Q (1.02x inflation)
4. **VBKF-NG** - VB Normal-Gamma online R estimation (rho = 0.95, N = 5)
5. **VBAKF-NG** - VB-NG R + NIS-adaptive Q (asymmetric forgetting, channel-specific)

### GPS Anomaly Scenarios

| Scenario | Time Range | Description |
|---|---|---|
| Multipath-1 | 130 ~ 180 s | 15x GPS noise, 50s duration |
| GPS Outage | 250 ~ 310 s | Complete signal loss, 60s |
| Degradation | 380 ~ 460 s | Triangular ramp 1x -> 8x -> 1x, 80s |
| Multipath-2 | 490 ~ 520 s | 12x GPS noise, 30s duration |

### VBAKF-NG Key Parameters

```
VB R estimation:
  vb_rho_a        = 0.94      (anomaly forgetting factor)
  vb_rho_recovery = 0.85      (recovery forgetting, faster)
  vb_N_a          = 10        (max VB iterations)
  vb_a0           = 25        (Gamma shape prior, moderate confidence)
  vb_b0           = a0 * R0   (nominal b, pull-back target in recovery)

Adaptive VB iteration:
  vb_N_min        = 3         (min iterations before convergence check)
  vb_tol          = 1e-4      (relative convergence tolerance)

NIS-adaptive Q:
  q_alpha         = 0.30      (Q scale-up rate, slower)
  q_alpha_down    = 0.70      (Q decay rate, faster)
  q_idx           = 7:9       (position channels only)
  chi2_thresh     = 16.27     (chi2inv(0.999, 3))
  q_cap           = 15.0      (max Q scale factor)

GPS outage Q decay:
  During outage: exponential decay toward q_scale = 1.0
  Using q_alpha_down = 0.70
```

### File Inventory

| File | Description |
|---|---|
| `vbakf_ng_update.m` | Core VBAKF-NG update function (adaptive VB + asymmetric R forgetting + NIS Q) |
| `vbkf_ng_update.m` | VBKF-NG update function (VB R estimation only) |
| `vbkf_ng_predict.m` | VB prediction step (a, b parameter propagation) |
| `main_UAV_SINS_GPS_5Filter.m` | Single-run 5-filter comparison (7 figures, auto-export) |
| `main_UAV_SINS_GPS_5Filter_MC.m` | 50-run Monte Carlo comparison (3 statistical figures) |
| `ckf.m` | Cubature Kalman Filter implementation |
| `ckf_tu_total.m` | CKF time update (total state) |
| `ukf_tu_nl.m` | UKF nonlinear time update |
| `ukf_tu_total.m` | UKF time update (total state) |
| `sins_total_propagate.m` | SINS total-state propagation |
| `sinserr_nl.m` | SINS error model (nonlinear) |
| `UAV_trj_gen.m` | UAV trajectory generation |
| `results_5filter.mat` | Single-run results (errors, R/Q diagnostics) |
| `results_5filter_MC.mat` | Monte Carlo results (50 runs, mean/std statistics) |
| `UAV_INS_GPS_Technical_Document.docx` | Technical documentation |
| `UAV_INS_GPS_Technical_Document.md` | Technical documentation (Markdown) |

### Key Results (50-run MC)

- VBAKF-NG wins 10/13 metrics (overall + anomaly periods)
- Adaptive VB iteration: mean ~3.1 iterations (vs fixed 10), ~70% computation savings
- Asymmetric R forgetting: fast recovery after GPS anomaly ends
- Channel-specific Q scaling: protects attitude estimation from cross-coupling

### Figure Quality

All plots use Times New Roman font (size 11/12/13), LaTeX interpreter for variable names (italic), anomaly period shading, and 5-filter color scheme suitable for journal publication.

### How to Use This Checkpoint

To branch from this state for new work:
1. Copy the entire `checkpoint_v1_20260407` folder to a new location
2. Or work directly in `UAV_SINS_GPS/` and restore from this checkpoint if needed
3. All `.m` files are self-contained and depend only on PSINS toolbox

# UAV SINS/GPS Integrated Navigation Simulation

MATLAB simulation code for the UAV integrated SINS/GPS navigation system with robust adaptive filtering.

## Quick Start

Recommended entry point for first-time users:

```matlab
>> main_UAV_SINS_GPS_6Filter
```

This runs the full 6-filter comparison with GPS anomaly scenarios and generates all figures.

---

## File Structure

### Main Scripts (Entry Points - Run These)

| Script | Description | Runtime |
|--------|-------------|---------|
| `main_UAV_SINS_GPS_6Filter.m` | **Recommended first run.** 6-filter comparison (EKF/UKF/CKF/VBKF/VBAKF/VBAKF-DCS) with GPS anomaly scenarios. Generates all paper figures. | ~5 min |
| `main_UAV_SINS_GPS_5Filter.m` | Same as above but 5 filters (no DCS version). Slightly faster. | ~4 min |
| `main_UAV_SINS_GPS_5Filter_MC.m` | Monte Carlo version of 5Filter. Runs 50 independent trials for statistical comparison. | ~30 min |
| `main_UAV_SINS_GPS_6Filter_MC.m` | Monte Carlo version of 6Filter. | ~40 min |
| `main_UAV_SINS_GPS_EKF_UKF_CKF.m` | Baseline comparison: EKF vs UKF vs CKF only. Best for understanding basic filter differences. | ~3 min |
| `main_UAV_SINS_GPS_TotalState.m` | Total-state vs error-state formulation comparison. | ~4 min |
| `main_UAV_SINS_GPS_VBKF.m` | Standalone VBKF test with parameter sensitivity analysis. | ~3 min |

### Core Algorithm Functions (Called by Main Scripts)

| Function | Purpose | Called By |
|----------|---------|-----------|
| `UAV_trj_gen.m` | Generate UAV flight trajectory (climb, cruise, S-turn, orbit, return) | All main scripts |
| `ckf.m` | Cubature Kalman Filter (error-state) | main_5Filter, main_6Filter, main_EKF_UKF_CKF |
| `ckf_tu_total.m` | CKF with total-state formulation | main_TotalState |
| `sinserr_nl.m` | SINS nonlinear error model propagation | main_EKF_UKF_CKF, main_5/6Filter |
| `sins_total_propagate.m` | SINS total-state propagation | main_TotalState |
| `ukf_tu_nl.m` | UKF with nonlinear error-state | main_EKF_UKF_CKF, main_5/6Filter |
| `ukf_tu_total.m` | UKF with total-state formulation | main_TotalState |
| `vbkf_ng_predict.m` | VB Kalman filter prediction step | main_5/6Filter, main_VBKF |
| `vbkf_ng_update.m` | VB Kalman filter update step (Normal-Gamma R estimation) | main_5/6Filter, main_VBKF |
| `vbakf_ng_update.m` | VB Adaptive KF update (adds NIS-adaptive Q) | main_5/6Filter |
| `vbakf_ng_dcs_update.m` | VBAKF + Dynamic Covariance Scaling (robust kernel) | main_6Filter |

### Python Scripts (Optional - For Paper Figures)

| Script | Purpose |
|--------|---------|
| `draw_paper_diagrams.py` | Generate high-quality vector figures for the paper |
| `regenerate_fig1.py` | Re-generate figure 1 (trajectory overview) |
| `generate_paper_pdf.py` | Compile paper from LaTeX sources |

### Output Files (Generated Automatically)

| File | Description |
|------|-------------|
| `results_5filter.mat` / `results_6filter.mat` | Filter comparison results |
| `results_5filter_MC.mat` / `results_6filter_MC.mat` | Monte Carlo statistical results |
| `paper_figures/*.png` | Generated figures |

### Other Files

| File | Note |
|------|------|
| `UAV_INS_GPS_Technical_Document.*` | Technical specification document |
| `VBAKF_NG_DCS_paper.*` | Paper manuscript (LaTeX/PDF) |
| `checkpoint_v1_20260407/` | Backup of previous version |
| `paper_figures/` | Pre-generated figures (will be overwritten when you run main scripts) |

---

## Dependencies

- **MATLAB R2016a or later**
- **PSINS toolbox** (v1.51 or later) - Strapdown inertial navigation toolbox
  - Download: https://www.psins.org.cn
  - Required functions: `glvs`, `psinstypedef`, `trjsegment`, `trjsimu`, `kfupdate`, etc.

## Execution Order

### For a quick demonstration:
1. Open `main_UAV_SINS_GPS_6Filter.m`
2. Run (F5 or press Run button)
3. Check generated figures in `paper_figures/`

### For Monte Carlo statistical validation:
1. Open `main_UAV_SINS_GPS_6Filter_MC.m`
2. Run (takes ~40 minutes for 50 runs)
3. Results saved to `results_6filter_MC.mat`

### For understanding basic filter differences:
1. Open `main_UAV_SINS_GPS_EKF_UKF_CKF.m`
2. Switch `SCENARIO = 'mems'` or `'tactical'` (line 36)
3. Run and compare filter outputs

## Citation

If you use this code in your research, please cite:

> Wu, P., Liu, Q., Feng, S., Li, Y., & Wang, C. (2025). Robust Variational Bayesian Adaptive Kalman Filtering Based on Dynamic Covariance Scaling: Probabilistic Reinterpretation, Decoupled Inference, and Theoretical Analysis. *IEEE Transactions on Signal Processing* (Under Review).

## Contact

For questions or issues, please contact: wupeng409@hrbeu.edu.cn

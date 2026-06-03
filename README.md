# UAV SINS/GPS Integrated Navigation Simulation

This repository contains the MATLAB simulation code for the UAV integrated SINS/GPS navigation system with robust adaptive filtering.

## Overview

The code implements and compares multiple filtering algorithms for UAV integrated navigation under heavy-tailed and non-stationary noise conditions:

- **EKF**: Extended Kalman Filter
- **UKF**: Unscented Kalman Filter
- **CKF**: Cubature Kalman Filter
- **VBKF**: Variational Bayesian Kalman Filter
- **VBAKF**: Variational Bayesian Adaptive Kalman Filter
- **NG-VBAKF-DCS**: Natural Gradient Variational Bayesian Adaptive Kalman Filter with Dynamic Covariance Scaling

## File Structure

```
.
├── main_UAV_SINS_GPS_5Filter.m      # Simulation with 5 filters comparison
├── main_UAV_SINS_GPS_5Filter_MC.m   # Monte Carlo simulation (5 filters)
├── main_UAV_SINS_GPS_6Filter.m      # Simulation with 6 filters comparison
├── main_UAV_SINS_GPS_6Filter_MC.m   # Monte Carlo simulation (6 filters)
├── main_UAV_SINS_GPS_EKF_UKF_CKF.m  # Basic EKF/UKF/CKF comparison
├── main_UAV_SINS_GPS_TotalState.m   # Total-state formulation
├── main_UAV_SINS_GPS_VBKF.m         # VBKF standalone test
├── UAV_trj_gen.m                     # UAV trajectory generator
├── ckf.m / ckf_tu_total.m           # CKF implementation
├── ukf_tu_nl.m / ukf_tu_total.m      # UKF implementation
├── vbakf_ng_dcs_update.m            # NG-VBAKF-DCS update
├── vbakf_ng_update.m                # NG-VBAKF update
├── vbkf_ng_predict.m / vbkf_ng_update.m  # VBKF core
├── sins_total_propagate.m / sinserr_nl.m # SINS propagation models
├── draw_paper_diagrams.py            # Python script for paper figures
├── generate_paper_pdf.py             # Paper PDF generation
├── paper_figures/                    # Generated figures
├── checkpoint_v1_20260407/           # Previous checkpoint version
└── README.md                          # This file
```

## Requirements

- MATLAB R2016a or later
- Signal Processing Toolbox (recommended)
- Python 3.8+ (optional, for figure generation)

## Quick Start

1. Clone or download this repository
2. Open MATLAB and navigate to the repository directory
3. Run `main_UAV_SINS_GPS_5Filter.m` for a quick demonstration
4. Results will be saved as `.mat` files and figures in `paper_figures/`

## Main Simulation Scripts

| Script | Description |
|--------|-------------|
| `main_UAV_SINS_GPS_5Filter.m` | Compare 5 filters: EKF, UKF, CKF, VBKF, NG-VBAKF-DCS |
| `main_UAV_SINS_GPS_6Filter.m` | Compare 6 filters (adds NG-VBAKF) |
| `main_UAV_SINS_GPS_5Filter_MC.m` | Monte Carlo simulation with 5 filters |
| `main_UAV_SINS_GPS_6Filter_MC.m` | Monte Carlo simulation with 6 filters |

## Citation

If you use this code in your research, please cite:

> Wu, P., Liu, Q., Feng, S., Li, Y., & Wang, C. (2025). Robust Variational Bayesian Adaptive Kalman Filtering Based on Dynamic Covariance Scaling: Probabilistic Reinterpretation, Decoupled Inference, and Theoretical Analysis. *IEEE Transactions on Signal Processing* (Under Review).

## Contact

For questions or issues, please contact: wupeng409@hrbeu.edu.cn

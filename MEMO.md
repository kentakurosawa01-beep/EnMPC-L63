# Implementation decisions

- The implementation is based on the December 2024 research version.
- Model: Lorenz-63 with `[x,y,z,u_x,u_y,u_z]`
- State estimation: ETKF
- Control estimation: ETKS-based EnMPC
- Available objectives: the penalty objective `x > 0` and trajectory tracking
- The ETKS control analysis keeps the ETKF physical analysis unchanged.
- The nature run receives the mean control-analysis increment.
- Ensemble members advance from their individual control analyses.
- The ETKF uses the configured observation/objective variances explicitly.
- Penalty and trajectory-tracking objectives are available from the same entry
  point. Tracking uses the bundled `kawasaki_data/x_tru.mat` reference and keeps
  `u_tru.mat` as associated reference data.
- Pure MPC, L96, and particle methods are outside this minimal example.
- Concrete experiment settings are kept in `run_example.m`, not duplicated here.
- Redistribution permission for the bundled reference data must be confirmed.
- A software license must be chosen before publication.

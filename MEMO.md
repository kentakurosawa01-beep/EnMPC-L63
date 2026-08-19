# Implementation decisions

- Reference implementation: `../20241216_EnMPC_paper_v2`
- Model: Lorenz-63 with `[x,y,z,u_x,u_y,u_z]`
- State estimation: ETKF
- Control estimation: ETKS-based EnMPC with the penalty objective `x > 0`
- The ETKS control analysis keeps the ETKF physical analysis unchanged.
- The nature run receives the mean control-analysis increment.
- Ensemble members advance from their individual control analyses.
- The ETKF uses the configured observation/objective variances explicitly.
- Penalty and trajectory-tracking objectives are available from the same entry
  point. Tracking uses the bundled `kawasaki_data/x_tru.mat` reference and keeps
  `u_tru.mat` as associated reference data.
- Pure MPC, L96, and particle methods are outside this minimal example.
- A software license must be chosen before publication.

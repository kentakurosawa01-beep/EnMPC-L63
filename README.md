# EnMPC Lorenz-63 example

This repository contains a compact MATLAB control simulation experiment based on
the December 2024 EnMPC research code. An ETKF estimates the current Lorenz-63
state, and an ensemble-transform Kalman smoother (ETKS) estimates three control
components from either the penalty objective `x > 0` or a reference trajectory.

This is a focused example, not a complete reproduction of every experiment in
Kurosawa et al. (2025).

## Run

MATLAB R2026a was used for verification. No additional toolbox is required.

```matlab
out = run_example('penalty');
out = run_example('tracking');
```

Calling `run_example` without an argument runs the penalty example. Tracking uses
the bundled `kawasaki_data/x_tru.mat` trajectory. The corresponding
`u_tru.mat` control is returned for reference but is not assimilated.

The figure compares controlled and uncontrolled `x`, shows the three control
components, and plots both Lorenz-63 trajectories in three dimensions. The returned structure also contains observations, forecast and
analysis means, control-analysis means, control increments, RMSE, success rates,
configuration, and model parameters. Tracking output additionally includes the
reference state, its associated control, and controlled and uncontrolled tracking
RMSE.

## Method

The augmented ensemble is `[x, y, z, u_x, u_y, u_z]`.

At every cycle:

1. Observations of the controlled nature run are assimilated with an ETKF.
2. The physical analysis is held fixed while ETKS-based EnMPC updates the three
   control variables over the prediction horizon. The objective is either the
   penalty output or the bundled reference `x,y,z` trajectory.
3. The mean control-analysis increment is added to the nature run.
4. The controlled nature run and every control-analysis ensemble member advance
   one model step.

Default settings follow the December 2024 research implementation. Penalty and
tracking modes may use different objective-error settings, as specified in
`run_example.m`. The ETKF uses the configured observation and objective-error
variances explicitly. Success rates and RMSE are evaluated after the initial
transient interval defined by `cfg.eval_start`.

## Data

The bundled reference trajectory and associated control are used only by tracking
mode. Confirm that these data may be redistributed under the chosen repository
license before public release.

## Files

- `run_example.m`: configuration, execution, and plot
- `enmpc_l63.m`: CSE, ETKF/ETKS, penalty, and Lorenz-63 model
- `kawasaki_data/x_tru.mat`: reference trajectory for tracking
- `kawasaki_data/u_tru.mat`: control associated with the reference trajectory

## Reference

Kurosawa, K., Okazaki, A., Kawasaki, F., and Kotsuki, S. (2025):
Ensemble-based model predictive control using data assimilation techniques,
*Nonlinear Processes in Geophysics*, 32, 293-307.
https://doi.org/10.5194/npg-32-293-2025

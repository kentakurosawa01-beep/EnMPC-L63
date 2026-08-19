function out = run_example(mode)
% Lorenz-63 CSE with ETKF state estimation and ETKS-based EnMPC.

if nargin == 0
    mode = 'tracking'; %'penalty';
end

root = fileparts(mfilename('fullpath'));
addpath(root);

cfg.seed = 1;
cfg.nstep = 1800;
cfg.truth_spinup = 9759;
cfg.ens_size = 10;
cfg.horizon = 60;
cfg.eval_start = 401;
cfg.penalty_a = 0.2;
cfg.R_obs = 1;
cfg.R_obj = 0.01;
cfg.etkf_rho = 1.02;
cfg.rtpp = 0.1;
cfg.mode = mode;

if strcmp(mode, 'tracking')
    xdata = load(fullfile(root, 'kawasaki_data', 'x_tru.mat'), 'x_tru');
    udata = load(fullfile(root, 'kawasaki_data', 'u_tru.mat'), 'u_tru');
    cfg.reference = xdata.x_tru(1:end-1, :)';
    cfg.reference_control = udata.u_tru';
    cfg.R_obj = 1.0;  % effective value used by the December 2024 ETKF code
end

out = enmpc_l63(cfg);

fprintf('controlled x > 0:   %.3f\n', out.success_rate);
fprintf('uncontrolled x > 0: %.3f\n', out.success_rate_unc);
fprintf('mean DA RMSE:        %.3f\n', out.mean_rmse);
if strcmp(mode, 'tracking')
    fprintf('tracking RMSE:       %.3f\n', out.tracking_rmse);
    fprintf('uncontrolled RMSE:   %.3f\n', out.tracking_rmse_unc);
end

figure('Color', 'w');
tiledlayout(2, 2, 'TileSpacing', 'compact');

nexttile;
plot(out.t, out.x_unc, 'Color', [0.65 0.65 0.65]);
hold on;
plot(out.t, out.x, 'k');
if strcmp(mode, 'tracking')
    plot(out.t, out.reference(1, :), 'r--');
end
yline(0, 'k--');
ylabel('x');
if strcmp(mode, 'tracking')
    legend('uncontrolled', 'controlled', 'reference', 'Location', 'best');
else
    legend('uncontrolled', 'controlled', 'Location', 'best');
end

nexttile(3);
plot(out.t, out.u_x, out.t, out.u_y, out.t, out.u_z);
xlabel('time');
ylabel('control');
legend('u_x', 'u_y', 'u_z', 'Location', 'best');

nexttile(2, [2 1]);
plot3(out.x_unc, out.y_unc, out.z_unc, 'Color', [0.75 0.75 0.75]);
hold on;
plot3(out.x, out.y, out.z, 'k');
if strcmp(mode, 'tracking')
    plot3(out.reference(1, :), out.reference(2, :), out.reference(3, :), 'r--');
end
xlabel('x');
ylabel('y');
zlabel('z');
if strcmp(mode, 'tracking')
    legend('uncontrolled', 'controlled', 'reference', 'Location', 'best');
else
    legend('uncontrolled', 'controlled', 'Location', 'best');
end
title('Lorenz-63 trajectory');
grid on;
view([-70.5000 15])
end

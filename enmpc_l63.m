function out = enmpc_l63(cfg)
% Lorenz-63 control simulation experiment based on the December 2024 code.

p.dt = 0.01;
p.sigma = 10;
p.rho = 28;
p.beta = 8/3;

rng(cfg.seed, 'twister');

nr = [randn(3, 1); zeros(3, 1)];
for k = 1:cfg.truth_spinup
    nr = l63_step(nr, p);
end
nr_unc = nr;
Xf = randn(6, cfg.ens_size);

n = cfg.nstep;
state = zeros(6, n);
state_unc = zeros(6, n);
forecast_mean = zeros(6, n);
analysis_mean = zeros(6, n);
control_analysis_mean = zeros(6, n);
obs = zeros(3, n);
input = zeros(3, n);
rmse = zeros(1, n);

H = [eye(3), zeros(3)];

for t = 1:n
    prior = Xf;
    obs(:, t) = nr(1:3) + sqrt(cfg.R_obs) * randn(3, 1);

    Xa = etkf(prior, H * prior, obs(:, t), cfg.R_obs, cfg.etkf_rho);
    Xa(4:6, :) = prior(4:6, :);

    Xc = etks_control(Xa, cfg, p, t);
    Xc(1:3, :) = Xa(1:3, :);

    du = mean(Xc(4:6, :) - Xa(4:6, :), 2);
    nr(4:6) = nr(4:6) + du;

    state(:, t) = nr;
    state_unc(:, t) = nr_unc;
    forecast_mean(:, t) = mean(prior, 2);
    analysis_mean(:, t) = mean(Xa, 2);
    control_analysis_mean(:, t) = mean(Xc, 2);
    input(:, t) = du;
    rmse(t) = sqrt(mean((nr(1:3) - analysis_mean(1:3, t)).^2));

    Ea = Xc - mean(Xc, 2);
    Ef = prior - mean(Xa, 2);
    Xc = mean(Xc, 2) + (1 - cfg.rtpp) * Ea + cfg.rtpp * Ef;

    nr = l63_step(nr, p);
    nr_unc = l63_step(nr_unc, p);
    Xf = l63_step(Xc, p);
end

idx = cfg.eval_start:n;
out.t = p.dt * (0:n-1);
out.x = state(1, :);
out.y = state(2, :);
out.z = state(3, :);
out.u_x = state(4, :);
out.u_y = state(5, :);
out.u_z = state(6, :);
out.x_unc = state_unc(1, :);
out.y_unc = state_unc(2, :);
out.z_unc = state_unc(3, :);
out.obs = obs;
out.forecast_mean = forecast_mean;
out.analysis_mean = analysis_mean;
out.control_analysis_mean = control_analysis_mean;
out.control_increment = input;
out.rmse = rmse;
out.mean_rmse = mean(rmse(idx));
out.success_rate = mean(out.x(idx) > 0);
out.success_rate_unc = mean(out.x_unc(idx) > 0);
out.success_steps = [idx(1), idx(end)];
if strcmp(cfg.mode, 'tracking')
    out.reference = cfg.reference(:, 1:n);
    out.reference_control = cfg.reference_control(:, 1:n);
    d = state(1:3, :) - out.reference;
    d_unc = state_unc(1:3, :) - out.reference;
    out.tracking_rmse = sqrt(mean(d(:, idx).^2, 'all'));
    out.tracking_rmse_unc = sqrt(mean(d_unc(:, idx).^2, 'all'));
end
out.cfg = cfg;
if isfield(out.cfg, 'reference')
    out.cfg = rmfield(out.cfg, 'reference');
end
if isfield(out.cfg, 'reference_control')
    out.cfg = rmfield(out.cfg, 'reference_control');
end
out.param = p;
end

function Xc = etks_control(Xa, cfg, p, t)
X = Xa;
if strcmp(cfg.mode, 'tracking')
    hx = zeros(3 * (cfg.horizon + 1), cfg.ens_size);
    target = zeros(3 * (cfg.horizon + 1), 1);
    for k = 0:cfg.horizon
        rows = 3*k + (1:3);
        hx(rows, :) = X(1:3, :);
        target(rows) = cfg.reference(:, t + k);
        if k < cfg.horizon
            X = l63_step(X, p);
        end
    end
else
    hx = zeros(cfg.horizon + 1, cfg.ens_size);
    for k = 1:cfg.horizon + 1
        hx(k, :) = penalty(X(1, :), cfg.penalty_a);
        if k <= cfg.horizon
            X = l63_step(X, p);
        end
    end
    target = zeros(cfg.horizon + 1, 1);
end
Xc = etkf(Xa, hx, target, cfg.R_obj, cfg.etkf_rho);
end

function Xa = etkf(Xf, hx, y, R, rho)
Ne = size(Xf, 2);
xm = mean(Xf, 2);
xp = Xf - xm;
ym = mean(hx, 2);
yp = hx - ym;

if isscalar(R)
    Rinv_yp = yp / R;
    Rinv_dep = (y - ym) / R;
else
    Rinv_yp = R \ yp;
    Rinv_dep = R \ (y - ym);
end

Pa = ((Ne - 1) / rho * eye(Ne) + yp' * Rinv_yp) \ eye(Ne);
wa = Pa * yp' * Rinv_dep;
Wa = real(sqrtm((Ne - 1) * Pa));
Xa = xm + xp * (Wa + wa);
end

function v = penalty(x, a)
q = -a * x;
v = (max(q, 0) + log1p(exp(-abs(q)))) / a;
end

function X = l63_step(X, p)
x = X(1, :);
y = X(2, :);
z = X(3, :);
ux = X(4, :);
uy = X(5, :);
uz = X(6, :);
X(1, :) = x + p.dt * (p.sigma * (y - x) + ux);
X(2, :) = y + p.dt * (x .* (p.rho - z) - y + uy);
X(3, :) = z + p.dt * (x .* y - p.beta * z + uz);
end

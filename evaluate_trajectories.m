%% ====================================================================
%% CLEAN MULTI-TRAJECTORY EVALUATION & PLOTTING SCRIPT (SAFE)
%% ====================================================================
clear; clc;

% Set 'circular', 'helical', 'lemniscate', 'square', or 'zigzag' (for plot title & Z-axis limit)
traj_name = 'helical'; 
stop_time = '60'; % Use '25(circular), 120(square), 160(zigzag), '60'(helica/lemniscate)

%% 1. LOAD TRAINED ANFIS MODELS
if exist('trained_quad_anfis.mat', 'file') == 2
    load('trained_quad_anfis.mat');
    fprintf('Loaded trained_quad_anfis.mat successfully.\n');
else
    error('trained_quad_anfis.mat not found in current folder.');
end

%% 2. RUN SIMULATIONS (READ-ONLY ON .SLX FILES)
fprintf('Running Pure PID baseline (%ss)...\n', stop_time);
out_pid = sim('quadcopter_model_org_Training', 'StopTime', stop_time);
pid_flight = out_pid.simout.Data(:, 1:3);

fprintf('Running ANFIS-PID adaptive controller (%ss)...\n', stop_time);
out_anfis = sim('quadcopter_model_org', 'StopTime', stop_time);
anfis_flight = out_anfis.simout.Data(:, 1:3);
ref_flight   = out_anfis.refout.Data(:, 1:3);
t            = out_anfis.simout.Time;

%% 3. PLOT 3D & 2D TRAJECTORY COMPARISON (EXACT AXIS LIMITS)
figure('Name', ['Trajectory Comparison: ' upper(traj_name)], 'Color', 'w', 'Position', [100, 100, 1100, 500]);

% Subplot 1: 3D Trajectory Space
subplot(1, 2, 1);
plot3(ref_flight(:,1), ref_flight(:,2), ref_flight(:,3), 'k--', 'LineWidth', 2.0); hold on;
plot3(pid_flight(:,1), pid_flight(:,2), pid_flight(:,3), 'b-', 'LineWidth', 1.5);
plot3(anfis_flight(:,1), anfis_flight(:,2), anfis_flight(:,3), 'r-', 'LineWidth', 1.5);
grid on; box on;
xlabel('X Position (m)'); ylabel('Y Position (m)'); zlabel('Z Position (m)');
title(['\bf 3D Tracking: ' upper(traj_name)]);
legend('Desired Reference', 'Pure PID Baseline', 'ANFIS-PID Adaptive', 'Location', 'best');
xlim([-15 15]);
ylim([-15 15]);
if strcmpi(traj_name, 'helical')
    zlim([0 70]);
else
    z_max = max([ref_flight(:,3); pid_flight(:,3); anfis_flight(:,3)]) * 1.1;
    zlim([0 max(1.5, z_max)]);
end
pbaspect([1 1 1]);
view(-37.5, 30);

% Subplot 2: 2D Top-Down View (X vs Y Flight Envelope)
subplot(1, 2, 2);
plot(ref_flight(:,1), ref_flight(:,2), 'k--', 'LineWidth', 2.0); hold on;
plot(pid_flight(:,1), pid_flight(:,2), 'b-', 'LineWidth', 1.5);
plot(anfis_flight(:,1), anfis_flight(:,2), 'r-', 'LineWidth', 1.5);
grid on; box on;
xlabel('X Position (m)'); ylabel('Y Position (m)');
title(['\bf 2D Top View: ' upper(traj_name)]);
legend('Desired Reference', 'Pure PID Baseline', 'ANFIS-PID Adaptive', 'Location', 'best');
xlim([-15 15]);
ylim([-15 15]);
axis square;

%% 4. COMPUTE METRICS (TR, TS, OP, ITAE)
fprintf('\n====================================================================\n');
fprintf('   PERFORMANCE METRICS FOR TRAJECTORY: %s\n', upper(traj_name));
fprintf('====================================================================\n');

labels = {'X-Axis', 'Y-Axis', 'Z-Axis'};
for idx = 1:3
    fprintf('\n------------------ Channel: %s ------------------\n', labels{idx});
    r = ref_flight(:, idx);
    p_val = pid_flight(:, idx);
    a_val = anfis_flight(:, idx);
    
    itae_pid   = trapz(t, t .* abs(r - p_val));
    itae_anfis = trapz(t, t .* abs(r - a_val));
    
    target_90 = 0.9 * max(abs(r));
    idx_tr_p = find(abs(p_val) >= target_90, 1);
    idx_tr_a = find(abs(a_val) >= target_90, 1);
    tr_pid   = ifThenElse(isempty(idx_tr_p), NaN, t(idx_tr_p));
    tr_anfis = ifThenElse(isempty(idx_tr_a), NaN, t(idx_tr_a));
    
    max_r = max(abs(r));
    if max_r == 0, max_r = 1; end
    op_pid   = max(0, ((max(abs(p_val)) - max_r) / max_r) * 100);
    op_anfis = max(0, ((max(abs(a_val)) - max_r) / max_r) * 100);
    
    if idx == 3 && ~strcmpi(traj_name, 'helical')
        error_band = 0.02 * max_r;
        idx_ts_p = find(abs(p_val - r) > error_band, 1, 'last');
        idx_ts_a = find(abs(a_val - r) > error_band, 1, 'last');
        ts_pid   = ifThenElse(isempty(idx_ts_p), 0, t(idx_ts_p));
        ts_anfis = ifThenElse(isempty(idx_ts_a), 0, t(idx_ts_a));
    else
        ts_pid   = NaN; 
        ts_anfis = NaN;
    end
    
    fprintf('  Metric      |   Pure PID Baseline   |   ANFIS-PID Adaptive  \n');
    fprintf('  ------------|-----------------------|-----------------------\n');
    fprintf('  TR (s)      |   %19.4f |   %19.4f\n', tr_pid, tr_anfis);
    fprintf('  TS (s)      |   %19.4f |   %19.4f\n', ts_pid, ts_anfis);
    fprintf('  OP (%%)     |   %19.3f |   %19.3f\n', op_pid, op_anfis);
    fprintf('  ITAE        |   %19.2f |   %19.2f\n', itae_pid, itae_anfis);
end
fprintf('====================================================================\n');

function val = ifThenElse(cond, trueVal, falseVal)
    if cond, val = trueVal; else, val = falseVal; end
end

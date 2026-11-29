
%% ================================================================
% OBSERVER TEST - Observer_Test_Leon.slx
% Simulation with From Workspace inputs and observer error plots
% ================================================================

fprintf('\nStarting Observer Test...\n');

%% Simulation settings
model = 'Observer_Test_Leon';

Ts_obs = 1e-3;       % Sampling time [s]
T_end  = 20;         % Simulation duration [s]

t = (0:Ts_obs:T_end)';

%% Input 1: Reference engine speed
w_ref_test = 100;    % rad/s

omega_ref_ws = timeseries( ...
    w_ref_test * ones(size(t)), t);

%% Input 2: Electrical load
% Load switches ON at 5 s and OFF at 12 s

P_load = zeros(size(t));
P_load(t >= 5 & t < 12) = 1200;

P_load_ws = timeseries(P_load, t);

%% Load Simulink model
load_system(model);

% Configure output saving
set_param(model, ...
    'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', ...
    'SaveFormat', 'Dataset');

%% Pass workspace variables to Simulink
simIn = Simulink.SimulationInput(model);

simIn = simIn.setVariable('omega_ref_ws', omega_ref_ws);
simIn = simIn.setVariable('P_load_ws', P_load_ws);

simIn = simIn.setModelParameter( ...
    'StopTime', num2str(T_end));

%% Run simulation
fprintf('Simulating %s...\n', model);

out = sim(simIn);

fprintf('Simulation completed.\n');

%% Retrieve measured and estimated engine speed
yout = out.yout;

omega_meas = yout.get('omega_e_meas').Values;
omega_obs  = yout.get('omega_e_obs').Values;

%% Extract time and data
t_meas = omega_meas.Time;
w_meas = squeeze(omega_meas.Data);

t_obs = omega_obs.Time;
w_obs = squeeze(omega_obs.Data);

%% Check time vectors and dimensions
if numel(t_meas) ~= numel(t_obs)
    error('Measured and observer signals have different lengths.');
end

if max(abs(t_meas - t_obs)) > 1e-9
    error('Measured and observer signals have different time vectors.');
end

if numel(w_meas) ~= numel(w_obs)
    error('Measured and observer signals have different dimensions.');
end

%% Calculate observer error
e_obs = w_meas - w_obs;

%% Calculate RMSE
RMSE = sqrt(mean(e_obs.^2));

fprintf('\nObserver performance:\n');
fprintf('Engine speed RMSE: %.6f rad/s\n', RMSE);

%% Plot 1: Measured vs estimated engine speed
figure('Name','Observer - Speed Comparison');

plot(t_meas, w_meas, 'b', 'LineWidth', 1.3);
hold on;
plot(t_obs, w_obs, 'r--', 'LineWidth', 1.3);

grid on;
xlabel('Time [s]');
ylabel('Engine speed [rad/s]');
title('Measured vs Observer Engine Speed');
legend('Measured speed', 'Observer speed');

%% Plot 2: Observer estimation error
figure('Name','Observer - Estimation Error');

plot(t_meas, e_obs, 'k', 'LineWidth', 1.2);

grid on;
xlabel('Time [s]');
ylabel('Error [rad/s]');
title('Observer Estimation Error: \omega_{e,meas} - \omega_{e,obs}');

%% Plot 3: Absolute observer error
figure('Name','Observer - Absolute Error');

plot(t_meas, abs(e_obs), 'LineWidth', 1.2);

grid on;
xlabel('Time [s]');
ylabel('Absolute error [rad/s]');
title('Absolute Observer Estimation Error');

%% Plot 4: RMSE
figure('Name','Observer - RMSE');

bar(RMSE);
grid on;
ylabel('RMSE [rad/s]');
title('Observer Estimation Accuracy');
set(gca, 'XTickLabel', {'Engine speed'});

fprintf('\nObserver evaluation finished.\n');

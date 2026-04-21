%% EW306 Final Project: Differentially-Driven Vehicle Control
% Author: Drew Landis
clear; clc; close all;

%% --- 1. The DDV Blueprint & World Map ---
% Physical constants for our robot
r = 0.05;           % Wheel radius in meters
L = 0.2;            % Axle half-width (Keeping this a scalar to avoid crashes!)
Vstar = 2.5;        % Constant cruising speed
w0_star = 2*Vstar/r; % Target summed wheel speed

xd = 10; yd = 20;   % The endpoint
xw = 30; yw = 20;   % The waypoint landmark
tfin = 20;          % Give it 20 seconds to get there

xt = xd; 
yt = yd; 

% Start conditions: slightly off-center to test the regulator
hdg0 = 0; x0 = 0.1; y0 = -0.2; 
hdg_star = atan2(yd, xd); % The ideal angle to the target

% Toggle noise: Off (0) for the early sweep, On (1) for ESF tasks
Nf = 1; 

% Linearized State-Space Matrices (The "Physics Engine")
A = [0, 0, 0; 
    -Vstar*sin(hdg_star), 0, 0; 
     Vstar*cos(hdg_star), 0, 0];

B = [r/L, 0; 
     0, (r/2)*cos(hdg_star); 
     0, (r/2)*sin(hdg_star)];

%% --- 2. Design Selection ---
% Choose task:
% 5 = Location Only | 6 = Range & Bearing Observer | 7 = Geometric Estimate
current_task = 5; 

% Regulator Gain: How aggressive do we steer? 
% Try values: 1, 2, 5, 10, 25
wnr = input('Enter wn for regulator design (e.g., 5): '); 
pc = [1, 1.75*wnr, 2.15*wnr^2, wnr^3]; % ITAE 3rd order tuning
K = place(A, B, roots(pc)); 

%% --- 3. The Observer (The "Estimator") ---
wn_obs = 10; % Usually 5-10x faster than the regulator
po = [1, 1.75*wn_obs, 2.15*wn_obs^2, wn_obs^3]; 

if current_task == 5
    % Option 2: Direct (x,y) measurement, we estimate heading
    C_mat = [0 1 0; 0 0 1]; 
elseif current_task == 6 || current_task == 7
    % Option 7: Linearizing around a specific operating point (5, 10)
    x_op = 5; y_op = 10; 
    rho_star = sqrt((x_op - xw)^2 + (y_op - yw)^2);
    C_mat = [0, (x_op - xw)/rho_star, (y_op - yw)/rho_star; ...
             0, (yw - y_op)/(rho_star^2), (x_op - xw)/(rho_star^2)]; 
end

% Compute Observer Gain (L_obs) - renaming this prevents matrix dimension errors
L_obs = place(A', C_mat', roots(po))'; 
xh0 = [hdg_star; 0; 0]; % Our "best guess" for the starting state

% Feed these into the State-Space block inside the 'Observer' subsystem
Aobsrvr = A - L_obs*C_mat;
Bobsrvr = L_obs;
Cobsrvr = eye(3);
Dobsrvr = zeros(3, size(C_mat, 1));

%% --- 4. Simulation & Data Extraction ---
fprintf('Running simulation for Task %d...\n', current_task);
out = sim('ddv_kinematic_FP_AY26.slx'); 

% Pull the data into simple variables
try
    time = out.tout;
    x_v = out.x.Data; y_v = out.y.Data; h_v = out.hdg.Data;
    wr = out.WR.Data; wl = out.WL.Data;
catch
    % Backup extraction if 'Single Simulation Output' is unchecked
    time = tout;
    x_v = x.Data; y_v = y.Data; h_v = hdg.Data;
    wr = WR.Data; wl = WL.Data;
end
fprintf('TASK %d SIMULATION DONE.\n', current_task);

%% --- 5. Crunching the Numbers (Performance Metrics) ---
% Check the heading tracking (2% threshold)
hdg_metrics = stepinfo(h_v, time, hdg_star, ...
    'SettlingTimeThreshold', 0.02, ...
    'RiseTimeLimits', [0.10 0.90]);

% Check final distance from target
dist_err = sqrt((x_v(end) - xd)^2 + (y_v(end) - yd)^2);

fprintf('\n--- Results for wn = %d ---\n', wnr);
fprintf('Settling Time: %.4f s\n', hdg_metrics.SettlingTime);
fprintf('Overshoot: %.4f %%\n', hdg_metrics.Overshoot);
fprintf('Final Position Error: %.4f m\n', dist_err);

%% --- 6. Visuals & Plots ---
% Start the animation (Click Command Window and hit Enter when prompted)
DDV_visualization(x_v, y_v, h_v); 

% Static Analysis Figure
figure('Name', ['Task ' num2str(current_task) ' Performance']);
sgtitle(['DDV Analysis: \omega_n = ' num2str(wnr)]);

subplot(311); plot(x_v, y_v, 'b', 'LineWidth', 1.5); hold on;
plot([0 xd], [0 yd], 'r--', 'LineWidth', 1.2); 
plot(xw, yw, 'mx', 'MarkerSize', 12, 'LineWidth', 2);
xlabel('X (m)'); ylabel('Y (m)');
title('World Frame Path');
legend('Achieved', 'Desired', 'Waypoint'); grid on;

subplot(312); plot(time, h_v, 'b', 'LineWidth', 1.5); hold on;
yline(hdg_star, 'r--', 'LineWidth', 1.2);
ylabel('Heading (rad)'); title('Heading Tracking');
legend('Achieved \psi', 'Desired \psi^*'); grid on;

subplot(313); plot(time, wr, 'r', time, wl, 'b');
xlabel('Time (s)'); ylabel('Rad/s'); title('Wheel Speeds');
legend('Right Wheel', 'Left Wheel'); grid on;
%% --- MASTER OVERLAY GENERATOR (Tasks 5, 6, and 7) ---
% This section walks you through running all three tasks back-to-back 
% and generates the final comparison plot automatically.

fprintf('\n====================================================\n');
fprintf('   STARTING MASTER OVERLAY GENERATOR (TASKS 5-7)\n');
fprintf('====================================================\n');
fprintf('Keep your Simulink window open next to your Command Window.\n');

%% --- TASK 5 RUN ---
fprintf('\n[STEP 1: TASK 5 - LOCATION ONLY]\n');
fprintf('1. Uncomment the Observer.\n');
fprintf('2. Connect "Location only measurement" to Add3 (+).\n');
fprintf('3. Connect "xy_only_OP" to Add3 (-).\n');
input('-> Press ENTER here when Simulink is configured... ');

% Update math for Task 5
C_mat = [0 1 0; 0 0 1]; 
L_obs = place(A', C_mat', roots(po))'; 
Aobsrvr = A - L_obs*C_mat; Bobsrvr = L_obs; Dobsrvr = zeros(3, 2);

out = sim('ddv_kinematic_FP_AY26.slx');
try x5 = out.x.Data; y5 = out.y.Data; catch, x5 = x.Data; y5 = y.Data; end
fprintf('Task 5 data saved!\n');

%% --- TASK 6 RUN ---
fprintf('\n[STEP 2: TASK 6 - RANGE & BEARING OBSERVER]\n');
fprintf('1. Keep the Observer uncommented.\n');
fprintf('2. Connect "Range/bearing measurement" to Add3 (+).\n');
fprintf('3. Connect "Range/bearing OP" to Add3 (-).\n');
input('-> Press ENTER here when Simulink is configured... ');

% Update math for Task 6
x_op = 5; y_op = 10; 
rho_star = sqrt((x_op - xw)^2 + (y_op - yw)^2);
C_mat = [0, (x_op - xw)/rho_star, (y_op - yw)/rho_star; ...
         0, (yw - y_op)/(rho_star^2), (x_op - xw)/(rho_star^2)];
L_obs = place(A', C_mat', roots(po))'; 
Aobsrvr = A - L_obs*C_mat; Bobsrvr = L_obs; Dobsrvr = zeros(3, 2);

out = sim('ddv_kinematic_FP_AY26.slx');
try x6 = out.x.Data; y6 = out.y.Data; catch, x6 = x.Data; y6 = y.Data; end
fprintf('Task 6 data saved!\n');

%% --- TASK 7 RUN ---
fprintf('\n[STEP 3: TASK 7 - GEOMETRIC ESTIMATE]\n');
fprintf('1. Comment out the Observer (Commented Through).\n');
fprintf('2. Route "Range/bearing measurement" through "Geometric location estimate" to Add3 (+).\n');
fprintf('3. Connect "xy_only_OP" back to Add3 (-).\n');
input('-> Press ENTER here when Simulink is configured... ');

% Math updates aren't needed here since the Observer is bypassed
out = sim('ddv_kinematic_FP_AY26.slx');
try x7 = out.x.Data; y7 = out.y.Data; catch, x7 = x.Data; y7 = y.Data; end
fprintf('Task 7 data saved! Generating plot...\n');

%% --- MASTER OVERLAY GENERATOR (Tasks 5, 6, and 7) ---
% This section walks you through running all three tasks back-to-back 
% and generates the final comparison plot automatically.

fprintf('\n====================================================\n');
fprintf('   STARTING MASTER OVERLAY GENERATOR (TASKS 5-7)\n');
fprintf('====================================================\n');
fprintf('Keep your Simulink window open next to your Command Window.\n');

%% --- TASK 5 RUN ---
fprintf('\n[STEP 1: TASK 5 - LOCATION ONLY]\n');
fprintf('1. Uncomment the Observer.\n');
fprintf('2. Connect "Location only measurement" to Add3 (+).\n');
fprintf('3. Connect "xy_only_OP" to Add3 (-).\n');
input('-> Press ENTER here when Simulink is configured... ');

% Update math for Task 5
C_mat = [0 1 0; 0 0 1]; 
L_obs = place(A', C_mat', roots(po))'; 
Aobsrvr = A - L_obs*C_mat; Bobsrvr = L_obs; Dobsrvr = zeros(3, 2);

out = sim('ddv_kinematic_FP_AY26.slx');
try x5 = out.x.Data; y5 = out.y.Data; catch, x5 = x.Data; y5 = y.Data; end
fprintf('Task 5 data saved!\n');

%% --- TASK 6 RUN ---
fprintf('\n[STEP 2: TASK 6 - RANGE & BEARING OBSERVER]\n');
fprintf('1. Keep the Observer uncommented.\n');
fprintf('2. Connect "Range/bearing measurement" to Add3 (+).\n');
fprintf('3. Connect "Range/bearing OP" to Add3 (-).\n');
input('-> Press ENTER here when Simulink is configured... ');

% Update math for Task 6
x_op = 5; y_op = 10; 
rho_star = sqrt((x_op - xw)^2 + (y_op - yw)^2);
C_mat = [0, (x_op - xw)/rho_star, (y_op - yw)/rho_star; ...
         0, (yw - y_op)/(rho_star^2), (x_op - xw)/(rho_star^2)];
L_obs = place(A', C_mat', roots(po))'; 
Aobsrvr = A - L_obs*C_mat; Bobsrvr = L_obs; Dobsrvr = zeros(3, 2);

out = sim('ddv_kinematic_FP_AY26.slx');
try x6 = out.x.Data; y6 = out.y.Data; catch, x6 = x.Data; y6 = y.Data; end
fprintf('Task 6 data saved!\n');

%% --- TASK 7 RUN ---
fprintf('\n[STEP 3: TASK 7 - GEOMETRIC ESTIMATE]\n');
fprintf('1. Comment out the Observer (Commented Through).\n');
fprintf('2. Route "Range/bearing measurement" through "Geometric location estimate" to Add3 (+).\n');
fprintf('3. Connect "xy_only_OP" back to Add3 (-).\n');
input('-> Press ENTER here when Simulink is configured... ');

% Math updates aren't needed here since the Observer is bypassed
out = sim('ddv_kinematic_FP_AY26.slx');
try x7 = out.x.Data; y7 = out.y.Data; catch, x7 = x.Data; y7 = y.Data; end
fprintf('Task 7 data saved!\n');

%% --- PLOTTING THE OVERLAY ---
figure('Name', 'Master Sensing Comparison', 'Position', [100, 100, 800, 500]);

plot(x5, y5, 'b-', 'LineWidth', 1.5); hold on;
plot(x6, y6, 'g--', 'LineWidth', 1.5);
plot(x7, y7, 'm:', 'LineWidth', 2);
plot([0 xd], [0 yd], 'k--', 'LineWidth', 1); 
plot(x0, y0, 'ko', 'MarkerFaceColor', 'k'); 
plot(xw, yw, 'kx', 'MarkerSize', 12, 'LineWidth', 2); 

xlabel('X Position (m)'); ylabel('Y Position (m)');
title('Path Comparison: Sensing Options 2 vs. 7 vs. Geometric');
legend('Task 5: Location Observer', 'Task 6: Range & Bearing Observer', ...
       'Task 7: Geometric Estimate', 'Operating Trajectory', ...
       'Start', 'Waypoint', 'Location', 'best');
grid on;

fprintf('\nDone! Check your new figure window.\n');
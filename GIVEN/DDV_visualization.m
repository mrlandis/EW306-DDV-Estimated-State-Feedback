function DDV_visualization(X,Y,HDG) % ,wnr,wno
% This script simulates the motion of a DDV with a circle for its location 
% and an arrow for its heading. There are three inputs are the simulated location and
% heading variables (X,Y,HDG). The function will generate a figure to
% display the DDV motion. There is a pause to allow resizing of the plot
% figure. You must press enter to begin the visualization.

% --- 1. Setup Simulation Data (Vehicle Path) ---
% close all
% clear,clc

% Vehicle constants
R_body = 0.2; % Radius of the vehicle body (for the circle plot)
arrow_scale = 0.4; % Base length of the heading arrow

N = size(X,2);
n = ceil(N*rand);
X_coords = X(:,n);
Y_coords = Y(:,n);
Headings = HDG(:,n);


%% --- 2. Initialize Plot ---

figure('Name', 'DDV Visualization');
ax = gca;

% title(ax, ['DDV Visualization for regulator: \omega_{nr} = ' num2str(wnr) ' rad/s' ', observer: \omega_{no} = ' num2str(wno) ' rad/s']);
title(ax, 'DDV Visualization');
xlabel(ax, 'X Position');
ylabel(ax, 'Y Position');
axis(ax, 'equal');
grid(ax, 'on');

xlim(ax, [floor(min(X_coords))-1, ceil(max(X_coords))+1]);
ylim(ax, [floor(min(Y_coords))-1, ceil(max(Y_coords))+1]);

% Initialize plot handles to empty
plot_handles = {[], [], []}; % {circle_h, quiver_h, trajectory_h}

% Pause to resize figure
disp('Resize figure window then press enter.')
pause
%% --- 3. Animation Loop ---

for k = 1:length(X_coords)
    
    % Current position
    x = X_coords(k);
    y = Y_coords(k);
    theta = Headings(k);

    % Quiver components (U, V) based on heading and desired arrow length
    u = arrow_scale * cos(theta);
    v = arrow_scale * sin(theta);
    
    % Call the external plotting function to update the figure
    [circle_h, quiver_h, trajectory_h] = plot_circle_and_quiver(ax, x, y, u, v, R_body, arrow_scale, plot_handles);
    
    % Update the handles for the next iteration
    plot_handles = {circle_h, quiver_h, trajectory_h};
    
    % Pause to control animation speed (e.g., 50ms)
    pause(0.01); 
end
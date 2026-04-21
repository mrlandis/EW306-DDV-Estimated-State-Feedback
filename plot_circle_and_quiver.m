function [circle_handle, quiver_handle, trajectory_handle] = plot_circle_and_quiver(ax, x, y, u, v, R_body, arrow_length, varargin)
% PLOT_CIRCLE_AND_QUIVER draws a circle (vehicle body) and a quiver (heading)
% with the same center point. It is designed to update existing plots.
%
% Inputs:
% ax                - Axes handle to draw on.
% x, y              - Center coordinates of the circle and start of the quiver.
% u, v              - Vector components (length and direction) for the quiver.
% R_body            - Radius of the circle (vehicle body size).
% arrow_length      - Base length for the quiver arrow.
% varargin          - Optional: Handles for [circle_h, quiver_h, trajectory_h]
%                     to update existing plots instead of creating new ones.
%
% Outputs:
% circle_handle     - Handle for the circle plot (viscircles object, which is complex).
% quiver_handle     - Handle for the quiver plot object.
% trajectory_handle - Handle for the trajectory line plot.
    % --- Handle Initialization and Argument Parsing ---
    
    % Default return values
    circle_handle = [];
    quiver_handle = [];
    trajectory_handle = [];
    
    % Check for existing handles in varargin
    if nargin > 6 && ~isempty(varargin{1})
        handles = varargin{1};
        circle_handle = handles{1};
        quiver_handle = handles{2};
        trajectory_handle = handles{3};
    end
    % --- 1. Update Vehicle Body (Circle) ---
    
    % viscircles is difficult to update directly. The standard way is to delete and redraw.
    % Check if the circle handle is not empty AND is valid before deletion
    if ~isempty(circle_handle) && isvalid(circle_handle)
        delete(circle_handle);
    end
    hold on
    % Use viscircles for a clean circle visualization
    % The axes handle 'ax' is passed as the first positional argument.
    circle_handle = viscircles(ax, [x, y], R_body, ...
        'Color', [0 32 91]/256, ... % Navy blue 
        'LineWidth', 2);
        
    % --- 2. Update Heading Arrow (Quiver) ---
    
    % The quiver uses the (u, v) components to represent the heading vector
    % Check if handle is empty OR invalid (deleted)
    if isempty(quiver_handle) || ~isvalid(quiver_handle)
        % Create new quiver plot
        quiver_handle = quiver(ax, x, y, u, v, 0, ...
            'Color', [197 183 131]/256, ... % Navy gold
            'LineWidth', 3, ...
            'MaxHeadSize', 0.8, ...
            'Parent', ax);
    else
        % Update existing quiver plot properties
        quiver_handle.XData = x;
        quiver_handle.YData = y;
        quiver_handle.UData = u;
        quiver_handle.VData = v;
    end
    
    % --- 3. Update Trajectory (Line plot) ---
    
    % Check if handle is empty OR invalid (deleted)
    if isempty(trajectory_handle) || ~isvalid(trajectory_handle)
        % Create new trajectory line
        trajectory_handle = plot(ax, x, y, 'k--', 'Parent', ax, 'LineWidth', 1);
    else
        % Append the new position to the existing trajectory line
        trajectory_handle.XData(end+1) = x;
        trajectory_handle.YData(end+1) = y;
    end
    
    % Ensure the plot is drawn
    drawnow limitrate;
end
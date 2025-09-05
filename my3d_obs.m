function my3d_obs(v,PlotTraj)
x = PlotTraj{v+1}(1,:);
y = PlotTraj{v+1}(2,:);
z = PlotTraj{v+1}(3,:);


% Center and radius of the first cylinder
c1 = [100, 150, 0]; % Center of the first cylinder [x, y, z]
r1 = 10; % Radius of the first cylinder

% Center and radius of the second cylinder
c2 = [400, 460, 0]; % Center of the second cylinder [x, y, z]
r2 = 10; % Radius of the second cylinder

% Generate points on the lateral surface of the cylinders
theta = linspace(0, 2*pi, 100); % Angle values
z1 = linspace(c1(3) - r1, c1(3) + r1, 200); % Z-coordinates of the first cylinder
[x1, y1, z1] = cylinder(r1, 200); % X, Y, Z-coordinates of the first cylinder
x1 = x1 + c1(1); % Shift X-coordinates by c1(1)
y1 = y1 + c1(2); % Shift Y-coordinates by c1(2)
z1 = z1*(c1(3) + r1 - c1(3) + r1+ 0.5)/2 + c1(3) + r1/2+0.25; % Scale and shift Z-coordinates to match the height and position of the first cylinder
z2 = linspace(c2(3) - r2, c2(3) + r2, 200); % Z-coordinates of the second cylinder
[x2, y2, z2] = cylinder(r2, 200); % X, Y, Z-coordinates of the second cylinder
x2 = x2 + c2(1); % Shift X-coordinates by c2(1)
y2 = y2 + c2(2); % Shift Y-coordinates by c2(2)
z2 = z2*(c2(3) + r2 - c2(3) + r2+ 0.5)/2 + c2(3) + r2/2 +0.25; % Scale and shift Z-coordinates to match the height and position of the second cylinder

% Plot the cylinders
figure; % Create a new figure
hold on; % Enable hold on to overlay plots
surf(x1, y1, z1, 'FaceColor', 'red', 'EdgeColor', 'none', 'FaceAlpha', 1); % Plot the first cylinder
surf(x2, y2, z2, 'FaceColor', 'red', 'EdgeColor', 'none', 'FaceAlpha', 0.5); % Plot the second cylinder
plot3(x, y, z, 'b-o', 'LineWidth', 2);  % Plot trajectory with blue solid lines and circular markers
axis equal; % Set the axis to be equal in scale
title('3D Trajectory');
grid on;  % Add grid
xlabel('X'); % Label for X-axis
ylabel('Y'); % Label for Y-axis
zlabel('Z'); % Label for Z-axis
view(3); % Set the view to 3D
legend('Cylinder 1', 'Cylinder 2'); % Add legend




% 
% % Center and radius of the first cylinder
% c1 = [1, 2, 3]; % Center of the first cylinder [x, y, z]
% r1 = 2; % Radius of the first cylinder
% 
% % Center and radius of the second cylinder
% c2 = [4, 5, 6]; % Center of the second cylinder [x, y, z]
% r2 = 1.5; % Radius of the second cylinder
% 
% % Generate points on the lateral surface of the cylinders
% theta = linspace(0, 2*pi, 100); % Angle values
% x1 = c1(1) + r1*cos(theta); % X-coordinates of the first cylinder
% y1 = c1(2) + r1*sin(theta); % Y-coordinates of the first cylinder
% z1 = c1(3) * ones(size(theta)); % Z-coordinates of the first cylinder
% x2 = c2(1) + r2*cos(theta); % X-coordinates of the second cylinder
% y2 = c2(2) + r2*sin(theta); % Y-coordinates of the second cylinder
% z2 = c2(3) * ones(size(theta)); % Z-coordinates of the second cylinder
% 
% % Plot the cylinders
% figure; % Create a new figure
% hold on; % Enable hold on to overlay plots
% surf(x1, y1, z1, 'FaceColor', 'blue', 'EdgeColor', 'none', 'FaceAlpha', 0.5); % Plot the first cylinder
% surf(x2, y2, z2, 'FaceColor', 'red', 'EdgeColor', 'none', 'FaceAlpha', 0.5); % Plot the second cylinder
% plot3(x, y, z, 'b-o', 'LineWidth', 2);  % Plot trajectory with blue solid lines and circular markers
% title('3D Trajectory');
% grid on;  % Add grid
% axis equal; % Set the axis to be equal in scale
% xlabel('X'); % Label for X-axis
% ylabel('Y'); % Label for Y-axis
% zlabel('Z'); % Label for Z-axis
% view(3); % Set the view to 3D
% legend('Cylinder 1', 'Cylinder 2'); % Add legend
end

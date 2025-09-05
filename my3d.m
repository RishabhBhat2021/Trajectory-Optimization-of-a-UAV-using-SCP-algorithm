% Generate example data
function my3d(v,PlotTraj)
x = PlotTraj{v+1}(1,:);
y = PlotTraj{v+1}(2,:);
z = PlotTraj{v+1}(3,:);

%%
% Plot 3D trajectory
figure;
plot3(x, y, z, 'b-o', 'LineWidth', 2);  % Plot trajectory with blue solid lines and circular markers
xlabel('X');
ylabel('Y');
zlabel('Z');
title('3D Trajectory');
grid on;  % Add grid
axis equal;  % Set equal scaling for x, y, and z axes
end
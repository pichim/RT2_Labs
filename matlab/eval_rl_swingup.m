
load data_rl_swingup.mat % save data_rl_swingup data

t = data.time;
y = data.values;

figure('Name', 'Rotary pendulum');
tiledlayout(3, 1, 'TileSpacing', 'compact');
ax = gobjects(3, 1);

ax(1) = nexttile;
plot(t, y(:, 1:2));
ylabel('Current [A]');
legend('Requested', 'Measured', 'Location', 'best');
grid on;

ax(2) = nexttile;
plot(t, y(:, 3:4));
ylabel('Angle [rad]');
legend('Arm angle', 'Pendulum upright error', 'Location', 'best');
grid on;

ax(3) = nexttile;
plot(t, y(:, 5:6));
ylabel('Angular velocity [rad/s]');
xlabel('Time [s]');
legend('Arm', 'Pendulum', 'Location', 'best');
grid on;

linkaxes(ax, 'x');
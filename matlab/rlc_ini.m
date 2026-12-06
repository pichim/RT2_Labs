clc, clear all
addpath app/
%% Open Gui

% run GPA_nucleo_UART_exported.m

% You might want to use the following code later.

% fprintf('Matrix<float, 1, 2> K(%1.4ff, %1.4ff);\n', K(1), K(2));

% fprintf('m_A << %1.3ff, %1.3ff, %1.3ff, %1.3ff;\n', A(1,1), A(1,2), A(2,1), A(2,2));
% fprintf('m_B << %1.3ff, %1.3ff;\n', B(1), B(2));
% fprintf('m_C << %1.3ff, %1.3ff;\n', C(1,1), C(1,2));
% fprintf('m_H << %1.3ff, %1.3ff;\n', H(1), H(2));


%% Model

% Note:
% - DAC voltage range: 0.65 to 2.65 V
% - Current range: (0, 30) mA

% Parameters
L_ = 33e-3;
C_ = 14.1e-6;
R_ = 330;
RL_ = 26;

% State Space Model
A = [-1/(R_*C_), 1/C_  ;
     -1/L_    , -RL_/L_];
B = [0; 1/L_];
C = eye(2);
D = 0;
sys = ss(A, B, C, D);

% Voltage transfer function: v_out / v_in
Gu = minreal(tf(1, [L_*C_, L_/R_ + RL_*C_, 1 + RL_/R_]))
dcgain(Gu)
tf(sys(1,1))

% Current transfer function: i_L / v_in (not measured)
Gi = minreal(tf([C_, 1/R_], [L_*C_, L_/R_ + RL_*C_, 1 + RL_/R_]))
dcgain(Gi)
tf(sys(2,1))

[aa, bb, cc, dd] = linmod('rlc_sim');
sys_ = ss(aa, bb, cc, dd);
sys_.A - A
sys_.B - B
sys_.C - C
sys_.D - D

load G_est_00.mat % save G_est_00 G_est

figure(1)
bode(G_est, Gu, c2d(Gu, 1/10e3))


%% State space controller and full-state observer

p_ol = -abs(eig(A));
K = acker(A, B, p_ol)
fprintf('Matrix<float, 1, 2> K(%1.4ff, %1.4ff);\n', K(1), K(2));

Cu = C(1,:); % only the capacitor voltage is measured
V = -1 / (Cu * ((A - B*K) \ B))
fprintf('const float V = %1.4ff;\n', V);

H = acker(A.', Cu.', 1.5 * p_ol)'
fprintf('m_A << %1.3ff, %1.3ff, %1.3ff, %1.3ff;\n', A(1,1), A(1,2), A(2,1), A(2,2));
fprintf('m_B << %1.3ff, %1.3ff;\n', B(1), B(2));
fprintf('m_C << %1.3ff, %1.3ff;\n', Cu(1), Cu(2));
fprintf('m_H << %1.3ff, %1.3ff;\n', H(1), H(2));

load data_00.mat % save data_00 data

figure(2)
subplot(311)
plot(data.time, data.values(:,[1 2 4])), grid on
ylabel('Voltage (V)')
legend('Setpoint', ...
    'Output 1 measured', ...
    'Output 1 estimated', ...
    'Location', 'best')
subplot(312)
plot(data.time, data.values(:,5)), grid on
ylabel('Current (A)')
legend('Output 2 estimated', ...
    'Location', 'best')
subplot(313)
plot(data.time, data.values(:,3)), grid on
ylabel('Voltage (V)'), xlabel('Time (sec)')
legend('Control Input measured', ...
    'Location', 'best')


%% Observer with input disturbance

% The third state is a constant disturbance [V] added to the DAC voltage
Ae  = [A, B; 0, 0, 0];
Be  = [B; 0];
Cue = [Cu, 0];

He = acker(Ae.', Cue.', 2.0 * [p_ol; p_ol(1)])'
fprintf('m_A << %1.3ff, %1.3ff, %1.3ff, %1.3ff, %1.3ff, %1.3ff, %1.3ff, %1.3ff, %1.3ff;\n', ...
    Ae(1,1), Ae(1,2), Ae(1,3), Ae(2,1), Ae(2,2), Ae(2,3), Ae(3,1), Ae(3,2), Ae(3,3));
fprintf('m_B << %1.3ff, %1.3ff, %1.3ff;\n', Be(1), Be(2), Be(3));
fprintf('m_C << %1.3ff, %1.3ff, %1.3ff;\n', Cue(1), Cue(2), Cue(3));
fprintf('m_H << %1.3ff, %1.3ff, %1.3ff;\n', He(1), He(2), He(3));

load data_01.mat % save data_01 data

figure(3)
subplot(311)
plot(data.time, data.values(:,[1 2 4 6])), grid on
ylabel('Voltage (V)')
legend('Setpoint', ...
    'Output 1 measured', ...
    'Output 1 estimated', ...
    'Disturbance input estimated', ...
    'Location', 'best')
subplot(312)
plot(data.time, data.values(:,5)), grid on
ylabel('Current (A)')
legend('Output 2 estimated', ...
    'Location', 'best')
subplot(313)
plot(data.time, data.values(:,3)), grid on
ylabel('Voltage (V)'), xlabel('Time (sec)')
legend('Control Input measured', ...
    'Location', 'best')


%% State space controller with integral action

% The third state is the integral of the capacitor voltage error
Ai = [A, zeros(2,1); -Cu, 0];
Bi = [B; 0];
Ki = acker(Ai, Bi, [p_ol; p_ol(1)])
fprintf('Matrix<float, 1, 3> K(%1.4ff, %1.4ff, %1.4ff);\n', Ki(1), Ki(2), Ki(3));

load data_02.mat % save data_02 data

figure(4)
subplot(311)
plot(data.time, data.values(:,[1 2 4 6])), grid on
ylabel('Voltage (V)')
legend('Setpoint', ...
    'Output 1 measured', ...
    'Output 1 estimated', ...
    'Disturbance input estimated', ...
    'Location', 'best')
subplot(312)
plot(data.time, data.values(:,5)), grid on
ylabel('Current (A)')
legend('Output 2 estimated', ...
    'Location', 'best')
subplot(313)
plot(data.time, data.values(:,3)), grid on
ylabel('Voltage (V)'), xlabel('Time (sec)')
legend('Control Input measured', ...
    'Location', 'best')

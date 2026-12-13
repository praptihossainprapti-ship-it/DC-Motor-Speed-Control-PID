
%% DC Motor Speed Control Using PID Controller
% Author: Prapti Hossain
% Project: DC Motor Mathematical Modelling and PID Control

clc;
clear;
close all;

%% 1. DC Motor Parameters

J = 0.01;       % Moment of inertia (kg.m^2)
b = 0.1;        % Viscous friction coefficient
K = 0.01;       % Motor constant
R = 1;          % Armature resistance (Ohm)
L = 0.5;        % Armature inductance (H)

%% 2. DC Motor Transfer Function

% G(s) = K / [(Js+b)(Ls+R)+K^2]

num = K;

% Corrected denominator syntax
den = [J*L (J*R + L*b) (b*R + K^2)];

G = tf(num, den);

disp('DC Motor Transfer Function:');
G

%% 3. Simulation Settings

t = 0:0.01:5;
reference_speed = 1;

%% 4. Open Loop Response

open_loop_response = step(G, t);

%% 5. PID Controller Design

Kp = 100;
Ki = 200;
Kd = 10;

C = pid(Kp, Ki, Kd);

disp('PID Controller:');
C

%% 6. Closed Loop System

T = feedback(C*G, 1);

closed_loop_response = step(T, t);

%% 7. Plot Open Loop vs Closed Loop

figure;

plot(t, open_loop_response, 'r--', 'LineWidth', 2);
hold on;

plot(t, closed_loop_response, 'b', 'LineWidth', 2);

plot(t, ones(size(t)), 'k:', 'LineWidth', 1.5);

grid on;

xlabel('Time (seconds)');
ylabel('Motor Speed (rad/s)');

title('DC Motor Speed Control Using PID Controller');

legend('Open Loop', 'Closed Loop PID', 'Reference Speed');

%% 8. Performance Analysis

info = stepinfo(T);

steady_state_error = abs(reference_speed - dcgain(T));

fprintf('\nPID Controller Performance\n');

fprintf('Rise Time: %.4f seconds\n', info.RiseTime);

fprintf('Settling Time: %.4f seconds\n', info.SettlingTime);

fprintf('Overshoot: %.2f percent\n', info.Overshoot);

fprintf('Steady State Error: %.6f\n', steady_state_error);

%% 9. Separate Response Plots

figure;

subplot(2,1,1);
plot(t, open_loop_response, 'r', 'LineWidth', 2);
grid on;
title('Open Loop DC Motor Response');
xlabel('Time (seconds)');
ylabel('Speed (rad/s)');

subplot(2,1,2);
plot(t, closed_loop_response, 'b', 'LineWidth', 2);
grid on;
title('Closed Loop PID Response');
xlabel('Time (seconds)');
ylabel('Speed (rad/s)');

%% 10. Stability Analysis

if isstable(T)
    disp('The closed-loop system is stable.');
else
    disp('The closed-loop system is unstable.');
end

disp('Simulation completed successfully.');

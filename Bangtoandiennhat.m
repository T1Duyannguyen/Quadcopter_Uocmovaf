%% BẢN ĐỀ ÁN UAV TOÀN DIỆN (CHƯƠNG 1 - 12) 
% SV thực hiện: Duy Ân
% Hệ thống: Động lực học và Điều khiển Drone 
clear all; clc; close all;

fprintf('==========================================================\n');
fprintf('   BÁO CÁO THÔNG SỐ TOÁN HỌC HỆ THỐNG UAV (C1 - C12)      \n');
fprintf('==========================================================\n\n');

%% [CHƯƠNG 2 & 3]: HỆ TỌA ĐỘ VÀ MA TRẬN XOAY (ROTATION MATRIX)
% Định nghĩa trạng thái định hướng (Euler angles)
phi   = deg2rad(10); % Roll
theta = deg2rad(5);  % Pitch
psi   = deg2rad(45); % Yaw

% 1. Ma trận xoay từ Body sang Inertial (R_b_i) - Ma trận mày đã hỏi
R_b_i = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi)+sin(phi)*sin(psi);
         cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi)+cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi);
         -sin(theta),         sin(phi)*cos(theta),                          cos(phi)*cos(theta)];

% 2. Mối liên hệ Euler Rates và Body Rates (Kinematics)
% p, q, r là vận tốc góc đo từ IMU
Gamma_inv = [1, 0, -sin(theta);
             0, cos(phi), sin(phi)*cos(theta);
             0, -sin(phi), cos(phi)*cos(theta)];

%% [CHƯƠNG 3 & 4]: LỰC, MÔ-MEN VÀ GÓC TẤN/TRƯỢT
% Vận tốc hệ thân (u, v, w) và Gió (wn, we, wd)
u = 15; v = 0.5; w = 0.2; 
Va = sqrt(u^2 + v^2 + w^2); % Airspeed

% 3. Tính góc tấn (alpha) và góc trượt (beta) - Quan trọng để thuyết phục hội đồng
alpha = atan2(w, u);
beta  = asin(v / Va);

% 4. Lực và Mô-men (Aerodynamic Forces & Moments)
m = 1.2; g = 9.81; L = 0.225;
kf = 3.13E-5; km = 7.5E-7;
Cd = 0.1; Cq = 0.05; % Hệ số cản

F_gravity_b = R_b_i' * [0; 0; m*g]; % Trọng lực chuyển về hệ thân
F_drag = -Cd * Va * [u; v; w];      % Lực cản không khí

%% [CHƯƠNG 5 & 6]: TUYẾN TÍNH HÓA VÀ PID CONTROL
% Đối với Quadrotor, hàm truyền Roll/Pitch đơn giản hóa: 1/(I*s^2)
Ix = 0.0123;
P_roll = tf([1], [Ix, 0, 0]);

% Bộ điều khiển Duy Ân thiết kế
Kp_rp = 1.2; Ki_rp = 0.01; Kd_rp = 0.6;
C_rp = pid(Kp_rp, Ki_rp, Kd_rp);
T_roll = feedback(C_rp * P_roll, 1);

%% [CHƯƠNG 7 & 8]: ƯỚC LƯỢNG TRẠNG THÁI (EKF)
% Phương trình dự đoán trạng thái (Simplified)
% x_hat_dot = f(x_hat, u)
Q_noise = diag([0.01, 0.01, 0.01]); % Nhiễu hệ thống
P_cov = eye(3); 
P_dot = Q_noise; % Đạo hàm hiệp phương sai trong EKF

%% [CHƯƠNG 10, 11, 12]: DẪN ĐƯỜNG VÀ NÉ VẬT CẢN (PATH & OBSTACLE)
% 5. Bám đường (Path Following - Vector Field)
e_py = 5; k_path = 0.1; chi_inf = pi/2;
chi_q = deg2rad(45);
chi_d = chi_q - chi_inf*(2/pi)*atan(k_path*e_py);

% 6. Né vật cản (Potential Field Force)
dist_obs = 3; d_crit = 10; eta = 150;
F_rep = (dist_obs < d_crit) * (eta * (1/dist_obs - 1/d_crit) * (1/dist_obs^2));

%% ==========================================================
% XUẤT DỮ LIỆU TOÁN HỌC (ĐỂ DUY ÂN TRÌNH BÀY HỘI ĐỒNG)
% ==========================================================
fprintf('1. MA TRẬN XOAY BODY -> INERTIAL (R_b_i):\n'); disp(R_b_i);
fprintf('2. GÓC TẤN (Alpha): %.4f rad (%.2f deg)\n', alpha, rad2deg(alpha));
fprintf('3. GÓC TRƯỢT (Beta): %.4f rad (%.2f deg)\n', beta, rad2deg(beta));
fprintf('4. TRỌNG LỰC TRONG HỆ THÂN (F_gb):\n'); disp(F_gravity_b);
fprintf('5. HÀM TRUYỀN HỆ THỐNG ROLL (C5):\n'); display(P_roll);
fprintf('6. GÓC HƯỚNG BÁM ĐƯỜNG YÊU CẦU (chi_d): %.2f deg\n', rad2deg(chi_d));
fprintf('7. LỰC ĐẨY NÉ VẬT CẢN (C12): %.4f N\n', F_rep);

% Vẽ biểu đồ chứng minh PID ổn định
figure;
subplot(2,1,1); step(T_roll); title('Phản hồi bước PID - Chứng minh tính ổn định (C6)'); grid on;
subplot(2,1,2);
e = -20:0.1:20; chi_plot = chi_q - chi_inf*(2/pi)*atan(k_path*e);
plot(e, rad2deg(chi_plot), 'r', 'LineWidth', 2);
title('Vector trường bám đường - Chương 11');
xlabel('Sai số lệch đường (m)'); ylabel('Góc hướng yêu cầu (deg)'); grid on;
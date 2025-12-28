% Người thực hiện kiểm tra: Duy Ân
% Mục tiêu: Thiết kế và kiểm tra thông số UAV 

clear; clc; close all;

fprintf('--- ĐANG CHẠY TOÀN BỘ HỆ THỐNG TÍNH TOÁN (C1 - C12) ---\n\n');

%% ========================================================================
% [CHƯƠNG 1, 2, 3]: KHỞI TẠO VẬT LÝ VÀ ĐỘNG LỰC HỌC VẬT RẮN
% ========================================================================
% --- Thông số khối lượng và Quán tính (Inertia) ---
m = 13.5;           % [kg] Khối lượng máy bay
Jx = 0.824;         % [kg.m2] Quán tính trục x (lăn)
Jy = 1.135;         % [kg.m2] Quán tính trục y (chúi)
Jz = 1.759;         % [kg.m2] Quán tính trục z (lệch)
Jxz = 0.120;        % [kg.m2] Quán tính liên kết x-z
g = 9.81;           % [m/s2] Gia tốc trọng trường

% --- Trạng thái hiện tại (State Vector) ---
Va    = 25;         % [m/s] Vận tốc khí (Airspeed)
phi   = deg2rad(10);% [rad] Góc Roll (nghiêng cánh)
theta = deg2rad(5); % [rad] Góc Pitch (nghiêng mũi)
psi   = deg2rad(45);% [rad] Góc Yaw (hướng mũi)
p = 0.1; q = 0; r = 0; % [rad/s] Vận tốc góc trong hệ thân (body rates)

% --- Công thức C2-C3: Ma trận xoay từ Hệ Thân sang Hệ Quán tính (R_b_i) ---
R_b_i = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi)+sin(phi)*sin(psi);
         cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi)+cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi);
         -sin(theta),         sin(phi)*cos(theta),                          cos(phi)*cos(theta)];

%% ========================================================================
% [CHƯƠNG 4]: LỰC VÀ MÔ-MEN KHÍ ĐỘNG HỌC (AERODYNAMICS)
% ========================================================================
% --- Tham số môi trường và hình học ---
rho = 1.225;    % [kg/m3] Mật độ không khí (mực nước biển)
S   = 0.55;     % [m2] Diện tích bề mặt cánh
b   = 2.893;    % [m] Sải cánh (Wing span)
c   = 0.1899;   % [m] Dây cung cánh trung bình (Chord)

% --- Biến trạng thái khí động ---
alpha = deg2rad(2);  % [rad] Góc tấn (Angle of Attack)
beta  = deg2rad(1);  % [rad] Góc trượt ngang (Sideslip)
delta_e = deg2rad(-2); % [rad] Độ lệch cánh tà ngang (Elevator)
delta_a = deg2rad(5);  % [rad] Độ lệch cánh liệng (Aileron)

% --- Hệ số Lực (C4) ---
CL = 0.28 + 3.45 * alpha;        % Hệ số nâng (CL = CL0 + CL_alpha * alpha)
CD = 0.03 + 0.30 * alpha^2;      % Hệ số cản (CD = CD0 + k * alpha^2)
Lift = 0.5 * rho * Va^2 * S * CL; % [N] Lực nâng
Drag = 0.5 * rho * Va^2 * S * CD; % [N] Lực cản

% --- Hệ số Mô-men (C4) ---
Cm = -0.0233 - 0.38*alpha - 0.5*delta_e; % Hệ số Pitching
Cl = 0.001 - 0.12*beta + 0.25*delta_a;   % Hệ số Rolling
Moment_Pitch = 0.5 * rho * Va^2 * S * c * Cm; % [N.m]
Moment_Roll  = 0.5 * rho * Va^2 * S * b * Cl; % [N.m]

%% ========================================================================
% [CHƯƠNG 5 & 6]: ĐIỀU KHIỂN PID (AUTOPILOT DESIGN)
% ========================================================================
% --- Tuyến tính hóa Roll (C5) ---
Cp_p = -0.52; Cp_delta_a = 0.25;
a_phi_1 = -0.5*rho*Va^2*S*b*Cp_p*(b/(2*Va));
a_phi_2 = 0.5*rho*Va^2*S*b*Cp_delta_a;

% --- Thiết kế PID cho vòng Roll (C6) ---
zeta_phi = 0.707;     
omega_n_phi = 5.0;    
kp_phi = (omega_n_phi^2)/a_phi_2;
kd_phi = (2*zeta_phi*omega_n_phi - a_phi_1)/a_phi_2;

%% ========================================================================
% [CHƯƠNG 7, 8, 9]: CẢM BIẾN, EKF VÀ CAMERA
% ========================================================================
% --- C7: Ước lượng Pitch từ Gia tốc kế ---
accel_x = 0.85; accel_z = -9.75;
theta_hat_accel = atan2(accel_x, sqrt(accel_z^2)); % [rad]

% --- C8: Ma trận hiệp phương sai EKF ---
P = eye(12); Q = diag(ones(1,12))*0.01; F = eye(12);
P_predict = F*P*F' + Q; 

% --- C9: Thị giác máy (Camera Projection) ---
f_len = 0.01; 
P_obj = [10; 5; 100]; 
u_pixel = f_len * (P_obj(1)/P_obj(3)); 

%% ========================================================================
% [CHƯƠNG 10, 11, 12]: DẪN ĐƯỜNG VÀ TRÁNH VẬT CẢN
% ========================================================================
% --- C10: Tính khoảng cách rẽ Waypoint (Fillet) ---
R_min = 40; q_prev = [1;0;0]; q_curr = [0;1;0];
varrho = acos(-dot(q_prev, q_curr));
d_fillet = R_min / tan(varrho/2);

% --- C11: Bám đường thẳng (Path Following) ---
chi_q = deg2rad(45); e_py = 10; 
chi_inf = deg2rad(90); k_path = 0.1;
chi_d = chi_q - chi_inf*(2/pi)*atan(k_path*e_py); 

% --- C12: Tránh vật cản (Potential Field) ---
dist_obs = 5; d_crit = 10; eta = 100;
if dist_obs < d_crit
    F_repulsive = eta * (1/dist_obs - 1/d_crit) * (1/dist_obs^2);
else
    F_repulsive = 0;
end

%% ========================================================================
% XUẤT KẾT QUẢ TỔNG HỢP
% ========================================================================
fprintf('--- TỔNG KẾT THÔNG SỐ THIẾT KẾ CHO DUY ÂN ---\n');
fprintf('C4  : Lực nâng (Lift): %.2f N | Lực cản (Drag): %.2f N\n', Lift, Drag);
fprintf('C6  : PID Roll -> Kp: %.4f, Kd: %.4f\n', kp_phi, kd_phi);
fprintf('C10 : Khoảng cách cần rẽ sớm: %.2f m\n', d_fillet);
fprintf('C11 : Góc hướng bám đường: %.2f deg\n', rad2deg(chi_d));
fprintf('C12 : Lực đẩy né vật cản: %.2f\n', F_repulsive);
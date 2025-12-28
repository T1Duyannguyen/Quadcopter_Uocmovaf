
clear; clc; close all;

fprintf('--- ĐANG TÍNH TOÁN TOÀN BỘ HỆ THỐNG UAV (C1 - C12) ---\n\n');

%% [CHƯƠNG 1, 2, 3]: KHỞI TẠO VẬT LÝ VÀ ĐỘNG LỰC HỌC
% Thông số máy bay Aerosonde (Phụ lục E)
m = 13.5;           % Khối lượng (kg)
Jx = 0.824; Jy = 1.135; Jz = 1.759; Jxz = 0.120;
Gamma = Jx*Jz - Jxz^2;
g = 9.81;

% Trạng thái ban đầu (State vector)
Va = 25;            % Airspeed (m/s)
phi = deg2rad(10);  % Roll
theta = deg2rad(5); % Pitch
psi = deg2rad(45);  % Yaw
p = 0.1; q = 0; r = 0; % Vận tốc góc (body frame)

% Công thức C2-C3: Ma trận xoay Thân -> Quán tính (R_b_i)
R_b_i = [cos(theta)*cos(psi), sin(phi)*sin(theta)*cos(psi)-cos(phi)*sin(psi), cos(phi)*sin(theta)*cos(psi)+sin(phi)*sin(psi);
         cos(theta)*sin(psi), sin(phi)*sin(theta)*sin(psi)+cos(phi)*cos(psi), cos(phi)*sin(theta)*sin(psi)-sin(phi)*cos(psi);
         -sin(theta),         sin(phi)*cos(theta),                          cos(phi)*cos(theta)];

%% [CHƯƠNG 4]: LỰC KHÍ ĐỘNG HỌC & ĐỘNG CƠ
rho = 1.225; S = 0.55; b = 2.893; c = 0.1899;
alpha = deg2rad(2); % Góc tấn
CL = 0.28 + 3.45*alpha; % Hệ số nâng
CD = 0.03 + 0.30*alpha^2; % Hệ số cản
Lift = 0.5 * rho * Va^2 * S * CL;
Drag = 0.5 * rho * Va^2 * S * CD;

%% [CHƯƠNG 5 & 6]: TUYẾN TÍNH HÓA & THIẾT KẾ PID (SUCCESSIVE LOOP CLOSURE)
% Thông số đạo hàm ổn định cho Roll (ví dụ)
Cp_p = -0.52; Cp_delta_a = 0.25;
a_phi_1 = -0.5*rho*Va^2*S*b*Cp_p*(b/(2*Va));
a_phi_2 = 0.5*rho*Va^2*S*b*Cp_delta_a;

% Thiết kế PID dựa trên Bandwidth (omega_n) và Damping (zeta)
zeta_phi = 0.707; omega_n_phi = 5.0; 
kp_phi = (omega_n_phi^2)/a_phi_2;
kd_phi = (2*zeta_phi*omega_n_phi - a_phi_1)/a_phi_2;

%% [CHƯƠNG 7 & 8]: CẢM BIẾN & ƯỚC LƯỢNG TRẠNG THÁI (EKF)
% Giả lập nhiễu cảm biến GPS (C7)
gps_error = 0.5 * randn(1); 
% Bước dự đoán EKF (C8): P = F*P*F' + Q
P = eye(12); Q = diag(ones(1,12))*0.01; 
F = eye(12); % Jacobian đơn giản hóa
P_next = F*P*F' + Q;

%% [CHƯƠNG 9]: THỊ GIÁC MÁY TÍNH (COMPUTER VISION)
% Tọa độ vật thể (X,Y,Z) sang tọa độ điểm ảnh (epsilon_x, epsilon_y)
f = 0.01; % Tiêu cự
cam_X = 5; cam_Y = 2; cam_Z = 50;
pixel_u = f * cam_X / cam_Z;
pixel_v = f * cam_Y / cam_Z;

%% [CHƯƠNG 10]: LẬP KẾ HOẠCH ĐƯỜNG BAY (PATH MANAGER)
% Tính toán Waypoint và rẽ sớm (Fillet)
R_min = 30;
q_prev = [1; 0; 0]; q_curr = [0; 1; 0]; % Rẽ vuông góc
varrho = acos(-dot(q_prev, q_curr));
d_fillet = R_min / tan(varrho/2);

%% [CHƯƠNG 11]: BÁM ĐƯỜNG BAY (PATH FOLLOWING)
% Vector hướng mong muốn để bám đường thẳng
chi_q = deg2rad(45); e_py = 5; % Sai số lệch đường 5m
chi_inf = deg2rad(90); k_path = 0.1;
chi_d = chi_q - chi_inf*(2/pi)*atan(k_path*e_py);

%% [CHƯƠNG 12]: TRÁNH VẬT CẢN (OBSTACLE AVOIDANCE)
% Lực đẩy Potential Field
dist_obs = 8; dist_crit = 10; % Vật cản trong phạm vi 10m
if dist_obs < dist_crit
    Force_rep = 50 * (1/dist_obs - 1/dist_crit) * (1/dist_obs^2);
else
    Force_rep = 0;
end

%% --- TỔNG KẾT XUẤT RA SCREEN ---
fprintf('C2-3: Ma trận xoay R_b_i đã được khởi tạo.\n');
fprintf('C4: Lực nâng máy bay: %.2f N\n', Lift);
fprintf('C5-6: Bộ điều khiển Roll: Kp = %.4f, Kd = %.4f\n', kp_phi, kd_phi);
fprintf('C7-8: Hiệp phương sai EKF P_next(1,1) = %.4f\n', P_next(1,1));
fprintf('C9: Tọa độ camera (u,v): (%.4f, %.4f)\n', pixel_u, pixel_v);
fprintf('C10: Khoảng cách rẽ Waypoint: %.2f m\n', d_fillet);
fprintf('C11: Góc hướng bám đường chi_d: %.2f deg\n', rad2deg(chi_d));
fprintf('C12: Lực đẩy né vật cản: %.2f\n', Force_rep);

% Vẽ đồ thị minh họa cho Chương 11 (Path Following)
error_range = -20:0.1:20;
chi_plot = chi_q - chi_inf*(2/pi)*atan(k_path*error_range);
figure; plot(error_range, rad2deg(chi_plot));
xlabel('Sai số lệch đường (m)'); ylabel('Góc hướng yêu cầu (deg)');
title('C11: Chiến lược bám đường thẳng'); grid on;
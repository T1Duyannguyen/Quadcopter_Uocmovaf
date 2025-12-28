%% FESTIVAL PERFORMANCE: WIND-RESISTANT DRONE 
clear all; close all; clc;

dt = 0.01; t_end = 20; t = 0:dt:t_end;
target_h = 15; % Bay cao 15m trình diễn

% --- GIẢ LẬP NHIỄU GIÓ THỰC TẾ ---
% Gió thổi giật (Wind Gust) tại giây thứ 10
wind_force = zeros(size(t));
wind_force(t > 10 & t < 12) = -5.0; % Gió nhấn chìm drone xuống 5 Newton

% Thông số Master đã được "Sim-to-Real" tối ưu
Kp = 25; Ki = 8; Kd = 15; 
h = 0; v = 0; integral = 0; last_h = 0;
h_hist = zeros(size(t));

for i = 1:length(t)
    err = target_h - h;
    integral = integral + err * dt;
    der = -(h - last_h) / dt;
    
    % PID Master + Bù trọng lực
    u = Kp*err + Ki*integral + Kd*der + 9.81;
    u = max(0, min(u, 40)); % Motor cực mạnh để chống gió
    
    % VẬT LÝ THỰC TẾ (CÓ GIÓ ĐỘT NGỘT)
    acc = (u + wind_force(i)) - 9.81; 
    v = v + acc*dt;
    h = h + v*dt;
    
    h_hist(i) = h;
    last_h = h;
end

%% --- VẼ BIỂU ĐỒ TỰ HÀO QUỐC GIA ---
figure('Color', [0.1 0.1 0.1]);
plot(t, h_hist, 'Color', [0 1 0], 'LineWidth', 3); hold on;
yline(target_h, 'r--', 'Vị trí trình diễn', 'Color', 'w', 'LineWidth', 2);
fill([10 12 12 10], [0 0 20 20], 'w', 'FaceAlpha', 0.1, 'EdgeColor', 'none');
text(10.5, 18, 'GIÓ GIẬT MẠNH', 'Color', 'w', 'FontWeight', 'bold');

title('DRONE TRÌNH DIỄN LỄ HỘI: BẤT CHẤP GIÓ GIẬT', 'Color', 'w');
xlabel('Thời gian (s)', 'Color', 'w'); ylabel('Độ cao (m)', 'Color', 'w');
grid on; set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');
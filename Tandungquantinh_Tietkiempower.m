%% MASTER DRONE: FULL PID & COASTING OPTIMIZATION
clear all; close all; clc;

% --- THÔNG SỐ CẤU HÌNH ---
dt = 0.01; t_end = 25; t = 0:dt:t_end;
Kp = 18; Ki = 5; Kd = 12; alpha = 0.2; 

height = 0; velocity = 0; last_height = 0; 
integral = 0; last_D = 0;
energy_consumed = 0;

setpoint = zeros(size(t));
setpoint(t > 2) = 15; % Đích là 15m

% Lưu trữ dữ liệu
h_history = zeros(size(t));
u_history = zeros(size(t));
energy_history = zeros(size(t));
mode_history = zeros(size(t)); 

%% --- VÒNG LẶP MÔ PHỎNG ---
for i = 1:length(t)
    % 1. Vật lý môi trường
    air_density = 1.225 * exp(-height/1000);
    error = setpoint(i) - height;
    
    % 2. TÍNH TOÁN CÁC THÀNH PHẦN PID (LUÔN CẬP NHẬT)
    P = Kp * error;
    integral = integral + error * dt;
    I = Ki * integral;
    
    % Bộ D chống Kick (đạo hàm trên PV) và có Filter Alpha
    D_raw = -Kd * (height - last_height) / dt;
    D = alpha * D_raw + (1 - alpha) * last_D;
    
    % 3. LOGIC TẬN DỤNG QUÁN TÍNH "KHÔNG HÃM"
    % Tư duy xe đạp: Nếu gần đích (còn 3m) và đang lao lên nhanh -> THẢ TRÔI
    dist_to_go = setpoint(i) - height;
    is_coasting = (dist_to_go < 3 && dist_to_go > 0 && velocity > 1.2);
    
    if is_coasting
        thrust = 0; % Ngắt điện hoàn toàn, tận dụng động năng có sẵn
        mode_history(i) = 1; % Đang ở chế độ "Lướt"
    else
        % Nếu không lướt thì chạy PID đầy đủ để giữ ổn định
        thrust = P + I + D + 9.81; % PID + Bù trọng lực
        thrust = max(0, min(thrust, 35)); % Giới hạn công suất motor
        mode_history(i) = 0;
    end
    
    % 4. Tính năng lượng tiêu thụ
    power = thrust^2 / air_density;
    energy_consumed = energy_consumed + power * dt;
    
    % 5. Cập nhật vật lý ảo (Bản ảo)
    accel = (thrust * air_density / 1.225) - 9.81;
    velocity = velocity + accel * dt;
    height = height + velocity * dt;
    
    if height < 0, height = 0; velocity = 0; end
    
    % Lưu lịch sử cho vòng sau
    h_history(i) = height; 
    u_history(i) = thrust; 
    energy_history(i) = energy_consumed;
    last_height = height; 
    last_D = D;
end

%% --- VẼ BIỂU ĐỒ DARK MODE ---
figure('Color', [0.1 0.1 0.1]);

subplot(3,1,1);
plot(t, h_history, 'Color', [0 1 1], 'LineWidth', 2.5); hold on;
% Vùng màu sáng thể hiện lúc Drone đang trôi tự do
area(t, mode_history * 15, 'FaceColor', [1 1 1], 'FaceAlpha', 0.1, 'EdgeColor', 'none');
title('Độ cao Drone - Vùng sáng là lúc tận dụng quán tính', 'Color', 'w');
ylabel('Height (m)', 'Color', 'w'); grid on; set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');

subplot(3,1,2);
plot(t, u_history, 'Color', [0 1 0], 'LineWidth', 2);
title('Lực đẩy Motor (Về 0 khi lướt)', 'Color', 'w');
ylabel('Force (N)', 'Color', 'w'); grid on; set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');

subplot(3,1,3);
plot(t, energy_history, 'Color', [1 1 0], 'LineWidth', 3);
title('Năng lượng tiêu thụ (Đường nằm ngang là lúc TIẾT KIỆM PIN)', 'Color', 'w');
xlabel('Time (s)', 'Color', 'w'); ylabel('Energy (J)', 'Color', 'w'); grid on;
set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');
%% MASTER DRONE: SMART COASTING & ELECTRONIC BRAKE
clear all; close all; clc;

% --- THÔNG SỐ CẤU HÌNH ---
dt = 0.01; t_end = 25; t = 0:dt:t_end;
Kp = 18; Ki = 5; Kd = 15; alpha = 0.2; % Kd cao giúp thắng "gắt" hơn

height = 0; velocity = 0; last_height = 0; integral = 0; last_D = 0;
energy_consumed = 0;

setpoint = zeros(size(t));
setpoint(t > 2) = 15; % Mục tiêu 15m

% Lưu trữ dữ liệu
h_history = zeros(size(t)); u_history = zeros(size(t));
energy_history = zeros(size(t)); mode_history = zeros(size(t)); 

%% --- VÒNG LẶP MÔ PHỎNG (BẢN ẢO) ---
for i = 1:length(t)
    % 1. Vật lý môi trường
    air_density = 1.225 * exp(-height/1000);
    error = setpoint(i) - height;
    
    % 2. TÍNH TOÁN PID (Luôn sẵn sàng để "thắng")
    P = Kp * error;
    integral = integral + error * dt;
    I = Ki * integral;
    D_raw = -Kd * (height - last_height) / dt;
    D = alpha * D_raw + (1 - alpha) * last_D;
    
    % 3. LOGIC "THẮNG TAY" THÔNG MINH
    dist_to_go = setpoint(i) - height;
    
    % Điều kiện Lướt: Gần đích, đang lao lên, chưa bị quá đà
    is_coasting = (dist_to_go < 3 && dist_to_go > 0.2 && velocity > 1.0);
    
    % Điều kiện Thắng: Nếu bay lố (error âm) hoặc sắp lố quá nhanh
    is_braking = (dist_to_go <= 0.2 || (dist_to_go < 1 && velocity > 2.0));

    if is_coasting && ~is_braking
        thrust = 0; % NGẮT ĐIỆN - Tận dụng quán tính xe đạp
        mode_history(i) = 1; % Màu sáng trên biểu đồ
    else
        % Kích hoạt PID để giữ thăng bằng hoặc thắng lại
        thrust = P + I + D + 9.81; 
        thrust = max(0, min(thrust, 35));
        mode_history(i) = 0;
    end
    
    % 4. Tính năng lượng
    power = thrust^2 / air_density;
    energy_consumed = energy_consumed + power * dt;
    
    % 5. Cập nhật vật lý
    accel = (thrust * air_density / 1.225) - 9.81;
    velocity = velocity + accel * dt;
    height = height + velocity * dt;
    
    if height < 0, height = 0; velocity = 0; end
    
    h_history(i) = height; u_history(i) = thrust; 
    energy_history(i) = energy_consumed;
    last_height = height; last_D = D;
end

%% --- VẼ BIỂU ĐỒ MASTER (DARK MODE) ---
figure('Color', [0.1 0.1 0.1]);

subplot(3,1,1);
plot(t, h_history, 'Color', [0 1 1], 'LineWidth', 2.5); hold on;
area(t, mode_history * 20, 'FaceColor', [1 1 1], 'FaceAlpha', 0.1, 'EdgeColor', 'none');
title('Độ cao Drone - Trắng là Lướt, Đen là Thắng', 'Color', 'w');
ylabel('Height (m)', 'Color', 'w'); grid on; set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');

subplot(3,1,2);
plot(t, u_history, 'Color', [0 1 0], 'LineWidth', 2);
title('Lực đẩy Motor (Thấy rõ lúc ngắt điện và lúc thắng gấp)', 'Color', 'w');
ylabel('Force (N)', 'Color', 'w'); grid on; set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');

subplot(3,1,3);
plot(t, energy_history, 'Color', [1 1 0], 'LineWidth', 3);
title('Pin tích lũy (Tận dụng quán tính để đi ngang đường biểu đồ)', 'Color', 'w');
xlabel('Time (s)', 'Color', 'w'); ylabel('Energy (J)', 'Color', 'w'); grid on;
set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');
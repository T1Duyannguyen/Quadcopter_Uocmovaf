%% MASTER DRONE: AI-POWERED SELF-LEARNING CONTROLLER
clear all; close all; clc;

% --- CẤU HÌNH BAN ĐẦU ---
dt = 0.01; t_end = 20; t = 0:dt:t_end;
setpoint = 15; % Đích cố định để nó "học"

% Khởi tạo PID (Cho thông số lởm để xem nó học)
Kp = 10; Ki = 2; Kd = 5; 
learning_rate = 0.5; % Tốc độ học của AI (Alpha của Gradient Descent)

num_episodes = 5; % Cho nó bay đi bay lại 5 lần để học
all_h_history = [];

figure('Color', [0.1 0.1 0.1]); % Chuẩn bị sân khấu

for episode = 1:num_episodes
    % Reset trạng thái mỗi lần bay mới
    height = 0; velocity = 0; last_height = 0; integral = 0; last_D = 0;
    h_history = zeros(size(t));
    total_error = 0;
    
    for i = 1:length(t)
        error = setpoint - height;
        total_error = total_error + abs(error) * dt; % Tính "Cost function"
        
        % 1. PID với thông số đang được "Học"
        P = Kp * error;
        integral = integral + error * dt;
        I = Ki * integral;
        D = -Kd * (height - last_height) / dt;
        
        thrust = max(0, min(P + I + D + 9.81, 35));
        
        % 2. Vật lý ảo
        accel = thrust - 9.81;
        velocity = velocity + accel * dt;
        height = height + velocity * dt;
        
        h_history(i) = height;
        last_height = height;
    end
    
    % --- BỘ NÃO AI (GRADIENT DESCENT NHẸ) ---
    % Sau mỗi lần bay, AI sẽ tự chỉnh Kp và Kd dựa trên kết quả
    % Nếu còn sai số lớn, nó sẽ tăng Kp và Kd lên để "gắt" hơn
    Kp = Kp + learning_rate * (total_error / 100); 
    Kd = Kd + learning_rate * (total_error / 200);
    
    all_h_history = [all_h_history; h_history];
    
    % Vẽ kết quả học tập
    plot(t, h_history, 'LineWidth', 1.5, 'DisplayName', ['Lần bay ' num2str(episode)]);
    hold on;
end

%% --- TRANG TRÍ ---
plot(t, ones(size(t))*setpoint, 'r--', 'LineWidth', 2, 'DisplayName', 'Target');
title('AI Learning: Bay càng nhiều càng mượt', 'Color', 'w');
xlabel('Time (s)', 'Color', 'w'); ylabel('Height (m)', 'Color', 'w');
set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');
legend('TextColor', 'w'); grid on;
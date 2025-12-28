%% --- VẼ BIỂU ĐỒ "BÁO CÁO VĨ NHÂN" (GIAO DIỆN DARK MODE) ---
figure('Color', [0.1 0.1 0.1]); % Chỉnh cửa sổ figure sang màu tối cho đồng bộ

% 1. Đồ thị độ cao
subplot(3,1,1);
plot(t, setpoint, 'r--', 'LineWidth', 2); hold on;
plot(t, h_history, 'Color', [0 1 1], 'LineWidth', 2.5); % Màu Cyan (Xanh lơ) cực sáng
title('Độ cao Drone (Target vs Actual)', 'Color', 'w');
ylabel('Height (m)', 'Color', 'w'); 
grid on; set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');
legend('Target', 'Drone', 'TextColor', 'w');

% 2. Đồ thị Lực đẩy Motor
subplot(3,1,2);
plot(t, u_history, 'Color', [0 1 0], 'LineWidth', 2); % Màu Green sáng
title('Lực đẩy Motor (Thrust) - Anti-Kick Response', 'Color', 'w');
ylabel('Force (N)', 'Color', 'w'); 
grid on; set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');

% 3. Đồ thị Năng lượng (CHỖ MÀY CẦN ĐÂY)
subplot(3,1,3);
% Dùng màu Vàng (Yellow) để nổi bần bật trên nền đen
plot(t, energy_history, 'Color', [1 1 0], 'LineWidth', 3); 
title('Năng lượng tiêu thụ tích lũy (Pin)', 'Color', 'w');
xlabel('Time (s)', 'Color', 'w'); 
ylabel('Energy (Joule)', 'Color', 'w'); 
grid on; 
set(gca, 'Color', [0.15 0.15 0.15], 'XColor', 'w', 'YColor', 'w');
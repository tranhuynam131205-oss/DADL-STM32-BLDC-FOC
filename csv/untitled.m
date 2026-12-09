clear; clc; close all;
% Đọc CSV
data = readtable('motor_data_rad.csv', ...
    'VariableNamingRule', 'preserve');

t    = data{:,1};   % ms
uq   = data{:,2};   % V
ref  = data{:,3};   % rad/s
meas = data{:,4};   % rad/s

% Tốc độ xác lập và mức 63,2%
N = numel(meas);
tailN = max(1, round(0.2*N));
yss = mean(meas(end-tailN+1:end));
y63 = 0.632 * yss;

idx63 = find(meas >= y63, 1, 'first');
t63 = t(idx63);

% Hình
figure('Color','w','Position',[100 100 1100 760]);

subplot(2,1,1);
plot(t, ref, '--', 'Color',[0.45 0.45 0.45], 'LineWidth',1.4); hold on;
plot(t, meas, '-', 'Color',[0.00 0.45 0.74], 'LineWidth',1.7);

plot([t(1) t(end)], [yss yss], ':', 'Color',[0.55 0.55 0.55]);
plot([t(1) t(end)], [y63 y63], '-.', 'Color',[0.65 0.65 0.65]);
plot([t63 t63], [0 y63], '-.', 'Color',[0.65 0.65 0.65]);

grid on; box on;
xlim([0 t(end)]);
ylim([0 max([ref; meas])*1.15]);
xlabel('Thời gian (ms)');
ylabel('Tốc độ (rad/s)');
title('Đáp ứng bước Uq = 3 V — dữ liệu CSV, dt = 1 ms');
legend({'Tốc độ mong muốn','Tốc độ đo'}, 'Location','southeast');
set(gca,'FontName','Times New Roman','FontSize',11);

subplot(2,1,2);
stairs(t, uq, 'LineWidth',1.5, 'Color',[0.85 0.33 0.10]);
grid on; box on;
xlim([0 t(end)]);
ylim([0 max(uq)*1.25 + 0.1]);
xlabel('Thời gian (ms)');
ylabel('U_q (V)');
title('Điện áp đặt Uq');
set(gca,'FontName','Times New Roman','FontSize',11);

% Lưu ảnh
exportgraphics(gcf, 'step_response_rad.png', 'Resolution', 300);
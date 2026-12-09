clear; clc; close all;

K = 50.0;          % rad/s/V
T = 0.021165;      % s
L = 0.006285;      % s
U = 3;             % V

t = 0:0.0005:0.15;

% G(s) = K/(1+T*s) * e^(-L*s), step U
y = zeros(size(t));
idx = (t >= L);
y(idx) = U * K * (1 - exp(-(t(idx) - L)/T));

figure('Color','w','Position',[100 100 1000 600]);
plot(t, y, '-', 'Color', [0.00 0.45 0.74], 'LineWidth', 1.8);
hold on;
plot([t(1) t(end)], [U*K U*K], '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.2);

grid on;
box on;
xlim([0 t(end)]);
ylim([0 U*K*1.15]);

xlabel('Thời gian (s)');
ylabel('Tốc độ (rad/s)');
title('Đáp ứng bước của G(s) với Uq = 3 V');
legend({'Đáp ứng G(s)', 'Giá trị xác lập'}, 'Location', 'southeast');

text(0.075, 0.55*U*K, ...
    sprintf('K = %.1f rad/s/V\nT = %.3f s\nL = %.3f s', K, T, L), ...
    'FontName', 'Times New Roman', 'FontSize', 10, ...
    'BackgroundColor', 'w');

set(gca, 'FontName', 'Times New Roman', 'FontSize', 11);

print(gcf, 'plant_G_step_3V.png', '-dpng', '-r300');
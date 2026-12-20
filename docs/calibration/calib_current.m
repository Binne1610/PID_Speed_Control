% --- 1. PHÂN TÁCH DỮ LIỆU ĐẦU VÀO ---
% Chiều thuận (Dữ liệu bảng 1)
x_thuan = [1971, 2903, 2738, 2550, 2356, 2175];
y_thuan = [0, 11.2, 9.2, 7, 4.6, 2.4];

% Chiều ngược (Dữ liệu bảng 2 - đổi chân đo)
x_nguoc = [860, 1059, 1226, 1395, 1587, 1777, 1976];
y_nguoc = [-13.2, -10.9, -8.9, -6.9, -4.6, -2.3, 0];

% Gộp chung hai tập dữ liệu để tính toán đường hồi quy chung
x_data = [x_thuan, x_nguoc];
y_data = [y_thuan, y_nguoc];

% --- 2. HỒI QUY TUYẾN TÍNH & TÍNH R^2 ---
coefficients_linear = polyfit(x_data, y_data, 1);
a = coefficients_linear(1); % Slope
b = coefficients_linear(2); % Intercept

% Tính toán hệ số xác định R^2
y_pred = polyval(coefficients_linear, x_data);
SS_res = sum((y_data - y_pred).^2);
SS_tot = sum((y_data - mean(y_data)).^2);
R2 = 1 - (SS_res / SS_tot);

% Xuất thông số ra Command Window để copy vào slide
fprintf('Slope (a) = %.6f\n', a);
fprintf('Intercept (b) = %.3f\n', b);
fprintf('R^2 = %.6f\n', R2);

% Tạo dữ liệu đường thẳng hồi quy mượt mà (Dải từ 500 đến 3500 giống đồ thị mẫu)
x_fit = linspace(500, 3500, 100);
y_fit = polyval(coefficients_linear, x_fit);

% --- 3. VẼ ĐỒ THỊ CHUẨN BÁO CÁO ---
figure;

% Vẽ các điểm thực nghiệm chiều thuận (Màu xanh dương)
scatter(x_thuan, y_thuan, 60, 'b', 'filled', 'DisplayName', 'Chiều thuận (ADC, I)');
hold on;

% Vẽ các điểm thực nghiệm chiều ngược (Màu đỏ)
scatter(x_nguoc, y_nguoc, 60, 'r', 'filled', 'DisplayName', 'Chiều ngược (ADC, -I)');

% Vẽ đường hồi quy chung (Đường nét liền màu đen 'k-')
plot(x_fit, y_fit, 'k-', 'LineWidth', 2, 'DisplayName', 'Đường hồi quy chung');

% Định dạng các trục tọa độ và giới hạn dải hiển thị giống hình mẫu
xlabel('Giá trị ADC (0-4095)');
ylabel('Dòng điện (A)');
xlim([500, 3500]);
ylim([-15, 15]);

% Tiêu đề đồ thị tích hợp đầy đủ Phương trình và R^2
title_str = sprintf('Hiệu chuẩn cảm biến ACS712 (20A) - Đường Hồi quy Chung\\nI = %.6f * ADC + (%.3f) | R^2 = %.5f', a, b, R2);
title(title_str);

% Hiển thị chú thích ở góc trên bên trái (NorthWest) giống mẫu
legend('Location', 'northwest');
grid on;
hold off;
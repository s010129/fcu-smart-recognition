clear; clc; close all;

%% 1. 已知 3D 點距與觀測夾角
a_p = 5.0;   % |BC|
b_p = 6.0;   % |AC|
c_p = 4.0;   % |AB|
alpha = deg2rad(45);
beta  = deg2rad(50);
gamma = deg2rad(40);

%% 2. 計算正規化參數並求解 P3P
p = 2 * cos(alpha);
q = 2 * cos(beta);
r = 2 * cos(gamma);
a = (a_p / c_p)^2;
b = (b_p / c_p)^2;

I0 = p^2 + q^2 + r^2 - p*q*r - 1;
assert(abs(I0) > 1e-6, '條件不符合：I0 等於 0，系統退化！');

v2 = 1/b; v1 = -q/b; v0 = 1/b;
n2 = 1 + (a - 1)*v2;
n1 = (a - 1)*v1;
n0 = -1 + (a - 1)*v0;

P_V = [1 - v2, -v1, -v0];
P_D = [r, -p];
P_D2 = conv(P_D, P_D);
P_N = [n2, n1, n0];
P_N2 = conv(P_N, P_N);
P_xND = conv([r, 0], conv(P_N, P_D));

poly_x = conv(P_V, P_D2) + P_N2 - P_xND;
x_roots = roots(poly_x);

solutions = []; % 儲存所有有效解 [X, Y, Z]
for i = 1:length(x_roots)
    xi = x_roots(i);
    if abs(imag(xi)) < 1e-10 && real(xi) > 0
        xi = real(xi);
        vi = (xi^2 + 1 - xi*q) / b;
        if vi > 0
            denom = xi*r - p;
            if abs(denom) > 1e-10
                yi = (xi^2 - 1 + (a - 1)*vi) / denom;
            else
                y_cand = roots([1, -p, 1 - a*vi]);
                yi = y_cand(abs(imag(y_cand)) < 1e-10 & real(y_cand) > 0);
            end
            for j = 1:length(yi)
                y_val = real(yi(j));
                if y_val > 0
                    Z_sol = c_p / sqrt(vi);
                    X_sol = xi * Z_sol;
                    Y_sol = y_val * Z_sol;
                    
                    err1 = abs(Y_sol^2 + Z_sol^2 - 2*Y_sol*Z_sol*cos(alpha) - a_p^2);
                    err2 = abs(Z_sol^2 + X_sol^2 - 2*X_sol*Z_sol*cos(beta)  - b_p^2);
                    err3 = abs(X_sol^2 + Y_sol^2 - 2*X_sol*Y_sol*cos(gamma) - c_p^2);
                    if max([err1, err2, err3]) < 1e-6
                        solutions = [solutions; X_sol, Y_sol, Z_sol];
                    end
                end
            end
        end
    end
end

%% 3. 建立 3D 控制點 A, B, C 的局部座標 (置於 Z=0 平面)
A = [0, 0, 0];
B = [c_p, 0, 0]; % |AB| = c'
Cx = (b_p^2 + c_p^2 - a_p^2) / (2 * c_p);
Cy = sqrt(b_p^2 - Cx^2);
C = [Cx, Cy, 0];

%% 4. 繪製兩組有效解的 3D 空間幾何圖
num_sols = size(solutions, 1);
figure('Name', 'P3P 空間幾何求解結果', 'Color', 'w', 'Position', [100, 100, 1100, 480]);

for k = 1:num_sols
    X_s = solutions(k, 1);
    Y_s = solutions(k, 2);
    Z_s = solutions(k, 3);
    
    % 利用三球交會公式反推相機中心 P = [Px, Py, Pz] (取上方半空間 Pz > 0)
    Px = (X_s^2 - Y_s^2 + c_p^2) / (2 * c_p);
    Py = (X_s^2 - Z_s^2 + Cx^2 + Cy^2 - 2*Px*Cx) / (2 * Cy);
    Pz = sqrt(max(0, X_s^2 - Px^2 - Py^2));
    P = [Px, Py, Pz];
    
    subplot(1, num_sols, k);
    hold on; grid on; axis equal;
    
    % 繪製底面三角形 ABC
    fill3([A(1), B(1), C(1)], [A(2), B(2), C(2)], [A(3), B(3), C(3)], ...
          [0.9 0.92 0.95], 'FaceAlpha', 0.6, 'EdgeColor', 'k', 'LineWidth', 1.5);
    
    % 繪製視線射線 PA (紅), PB (藍), PC (綠)
    plot3([P(1), A(1)], [P(2), A(2)], [P(3), A(3)], 'r-', 'LineWidth', 2);
    plot3([P(1), B(1)], [P(2), B(2)], [P(3), B(3)], 'b-', 'LineWidth', 2);
    plot3([P(1), C(1)], [P(2), C(2)], [P(3), C(3)], 'g-', 'LineWidth', 2);
    
    % 標記頂點位置
    scatter3([A(1), B(1), C(1)], [A(2), B(2), C(2)], [A(3), B(3), C(3)], 60, 'k', 'filled');
    scatter3(P(1), P(2), P(3), 90, 'm', 'filled');
    
    % 標示文字標籤與邊長距離
    text(A(1)-0.3, A(2)-0.3, A(3), 'A', 'FontSize', 12, 'FontWeight', 'bold');
    text(B(1)+0.2, B(2)-0.3, B(3), 'B', 'FontSize', 12, 'FontWeight', 'bold');
    text(C(1), C(2)+0.3, C(3), 'C', 'FontSize', 12, 'FontWeight', 'bold');
    text(P(1), P(2), P(3)+0.4, sprintf('P_%d (相機中心)', k), 'FontSize', 11, 'FontWeight', 'bold', 'Color', 'm');
    
    % 在射線中點標示 X, Y, Z 距離數值
    mid_PA = (P + A)/2; text(mid_PA(1), mid_PA(2), mid_PA(3), sprintf(' X=%.2f', X_s), 'Color', 'r', 'FontWeight', 'bold');
    mid_PB = (P + B)/2; text(mid_PB(1), mid_PB(2), mid_PB(3), sprintf(' Y=%.2f', Y_s), 'Color', 'b', 'FontWeight', 'bold');
    mid_PC = (P + C)/2; text(mid_PC(1), mid_PC(2), mid_PC(3), sprintf(' Z=%.2f', Z_s), 'Color', [0 0.5 0], 'FontWeight', 'bold');
    
    title(sprintf('有效解 %d\n(X=%.2f, Y=%.2f, Z=%.2f)', k, X_s, Y_s, Z_s), 'FontSize', 12);
    xlabel('X 軸'); ylabel('Y 軸'); zlabel('Z 軸');
    view(35, 25);
    hold off;
end

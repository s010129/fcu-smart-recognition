clear; clc;

%% 1. 已知 3D 點距與觀測夾角
a_p = 5.0;   % |BC|
b_p = 6.0;   % |AC|
c_p = 4.0;   % |AB|
alpha = deg2rad(45);
beta  = deg2rad(50);
gamma = deg2rad(40);

%% 2. 計算正規化參數 (對應圖片右側定義)
p = 2 * cos(alpha);
q = 2 * cos(beta);
r = 2 * cos(gamma);
a = (a_p / c_p)^2;
b = (b_p / c_p)^2;

% 檢查非退化條件 I0 ~= 0
I0 = p^2 + q^2 + r^2 - p*q*r - 1;
assert(abs(I0) > 1e-6, '條件不符合：I0 等於 0，系統退化！');

%% 3. 利用正確消元推導出 x 的四次多項式係數
% 由 eq2 得 v = (x^2 + 1 - x*q)/b
% 由 eq1 - a*eq3 得 y*(x*r - p) = x^2 - 1 + (a - 1)*v
% 將 y 與 v 代入 eq3: x^2 + y^2 - x*y*r - v = 0 並通分整理：
% 定義輔助線性多項式:
% V(x) = v2*x^2 + v1*x + v0
v2 = 1/b; v1 = -q/b; v0 = 1/b;

% N(x) = n2*x^2 + n1*x + n0  (代表 y*(x*r - p) 的分子)
n2 = 1 + (a - 1)*v2;
n1 = (a - 1)*v1;
n0 = -1 + (a - 1)*v0;

% D(x) = r*x - p (分母)
% 目標方程式: (x^2 - V(x))*D(x)^2 + N(x)^2 - x*r*N(x)*D(x) = 0
P_V = [1 - v2, -v1, -v0];                  % x^2 - V(x)
P_D = [r, -p];                             % D(x)
P_D2 = conv(P_D, P_D);                     % D(x)^2
P_N = [n2, n1, n0];                        % N(x)
P_N2 = conv(P_N, P_N);                     % N(x)^2
P_xND = conv([r, 0], conv(P_N, P_D));      % x*r*N(x)*D(x)

% 多項式相加 (補齊 5 個係數長度: x^4 到常數項)
poly_x = conv(P_V, P_D2) + P_N2 - P_xND;

% 求解一元四次多項式的所有根
x_roots = roots(poly_x);

%% 4. 回代計算 y, v 並篩選有效實數解 (X > 0, Y > 0, Z > 0)
fprintf('找到的有效實數解 (X, Y, Z)：\n');
valid_count = 0;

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
                    
                    % 驗證原始餘弦定理誤差
                    err1 = abs(Y_sol^2 + Z_sol^2 - 2*Y_sol*Z_sol*cos(alpha) - a_p^2);
                    err2 = abs(Z_sol^2 + X_sol^2 - 2*X_sol*Z_sol*cos(beta)  - b_p^2);
                    err3 = abs(X_sol^2 + Y_sol^2 - 2*X_sol*Y_sol*cos(gamma) - c_p^2);
                    
                    if max([err1, err2, err3]) < 1e-6
                        valid_count = valid_count + 1;
                        fprintf('解 %d: X = %.4f, Y = %.4f, Z = %.4f (最大殘差: %.2e)\n', ...
                            valid_count, X_sol, Y_sol, Z_sol, max([err1, err2, err3]));
                    end
                end
            end
        end
    end
end

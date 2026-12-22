clear; clc; close all;

%% 1. 設定實際物理場景參數
% 假設一個 10cm x 10cm 的標記板平放在世界座標 Z=0 平面上
tag_size = 0.10; % 單位: 公尺
world_pts = [
    0,        0,        0;   % 點 A (左下)
    tag_size, 0,        0;   % 點 B (右下)
    tag_size, tag_size, 0;   % 點 C (右上)
    0,        tag_size, 0    % 點 D (左上，用於消除 P3P 多解歧義)
];

% 模擬真實相機內參矩陣 K (解析度 640x480)
fx = 600; fy = 600;
cx = 320; cy = 240;
K = [fx,  0, cx;
      0, fy, cy;
      0,  0,  1];

% 設定真實相機姿態 (Ground Truth，用來產生模擬的 2D 觀測像素)
R_true = eul2rotm(deg2rad([10, -25, 150]), 'ZYX'); % 相機朝下看標記板
t_true = [-0.05; 0.08; 0.45];                      % 世界原點在相機座標系下的位置 (約距離 45cm)

% 投影 3D 世界點到 2D 影像像素 (模擬影像偵測器抓到的角點)
img_pts = zeros(4, 2);
for i = 1:4
    P_cam = R_true * world_pts(i, :)' + t_true;
    uv_h = K * (P_cam / P_cam(3));
    img_pts(i, :) = uv_h(1:2)';
end

%% 2. PnP 求解流程開始 (僅使用 K、world_pts 與 img_pts)
% Step A: 將前三個 2D 像素點反投影為相機座標系下的「單位方向向量」
rays = zeros(3, 3);
for i = 1:3
    v = K \ [img_pts(i, :)'; 1];
    rays(:, i) = v / norm(v);
end

% 計算兩兩射線夾角 (alpha, beta, gamma) 與 3D 控制點實際邊長 (a', b', c')
alpha = acos(dot(rays(:, 2), rays(:, 3))); % B 與 C 夾角
beta  = acos(dot(rays(:, 1), rays(:, 3))); % A 與 C 夾角
gamma = acos(dot(rays(:, 1), rays(:, 2))); % A 與 B 夾角

a_p = norm(world_pts(2, :) - world_pts(3, :)); % |BC|
b_p = norm(world_pts(1, :) - world_pts(3, :)); % |AC|
c_p = norm(world_pts(1, :) - world_pts(2, :)); % |AB|

% Step B: 代入 P3P 多項式求解距離 X, Y, Z
p = 2 * cos(alpha); q = 2 * cos(beta); r = 2 * cos(gamma);
a = (a_p / c_p)^2;  b = (b_p / c_p)^2;

v2 = 1/b; v1 = -q/b; v0 = 1/b;
n2 = 1 + (a - 1)*v2; n1 = (a - 1)*v1; n0 = -1 + (a - 1)*v0;

poly_x = conv([1 - v2, -v1, -v0], conv([r, -p], [r, -p])) ...
       + conv([n2, n1, n0], [n2, n1, n0]) ...
       - conv([r, 0], conv([n2, n1, n0], [r, -p]));
x_roots = roots(poly_x);

%% 3. 利用 Procrustes/SVD 計算相機外參 (R, t)，並用第 4 點驗證唯一解
best_err = inf;
R_est = eye(3); t_est = zeros(3, 1);

for i = 1:length(x_roots)
    xi = x_roots(i);
    if abs(imag(xi)) < 1e-8 && real(xi) > 0
        xi = real(xi);
        vi = (xi^2 + 1 - xi*q) / b;
        if vi > 0
            yi = (xi^2 - 1 + (a - 1)*vi) / (xi*r - p);
            if yi > 0
                Z_s = c_p / sqrt(vi);
                X_s = xi * Z_s;
                Y_s = yi * Z_s;
                
                % 重建 A, B, C 在「相機座標系」下的 3D 座標
                pts_cam = [X_s * rays(:, 1)';
                           Y_s * rays(:, 2)';
                           Z_s * rays(:, 3)'];
                pts_world = world_pts(1:3, :);
                
                % 使用 SVD (Kabsch 演算法) 求解剛體變換: pts_cam = R * pts_world + t
                c_w = mean(pts_world, 1);
                c_c = mean(pts_cam, 1);
                H = (pts_world - c_w)' * (pts_cam - c_c);
                [U, ~, V] = svd(H);
                R_cand = V * diag([1, 1, det(V*U')]) * U';
                t_cand = c_c' - R_cand * c_w';
                
                % 用第 4 個點 D 計算「重投影誤差 (Reprojection Error)」
                D_cam_proj = R_cand * world_pts(4, :)' + t_cand;
                uv_proj = K * (D_cam_proj / D_cam_proj(3));
                reproj_err = norm(uv_proj(1:2)' - img_pts(4, :));
                
                if reproj_err < best_err
                    best_err = reproj_err;
                    R_est = R_cand;
                    t_est = t_cand;
                end
            end
        end
    end
end

% 計算相機中心在世界座標系中的實際位置 C_world = -R' * t
cam_pos_world = -R_est' * t_est;

fprintf('=== PnP 姿態估計結果 ===\n');
fprintf('第 4 點重投影誤差: %.4f 像素\n', best_err);
fprintf('估計相機世界座標 (X, Y, Z): [%.4f, %.4f, %.4f] 公尺\n', cam_pos_world);
fprintf('真實相機世界座標 (X, Y, Z): [%.4f, %.4f, %.4f] 公尺\n', -R_true' * t_true);

%% 4. 視覺化：左圖顯示相機拍到的 2D 畫面，右圖顯示 3D 空間重建結果
figure('Name', 'PnP 實際應用：單目相機 6-DoF 姿態估計', 'Color', 'w', 'Position', [100, 100, 1100, 480]);

% 左圖：2D 影像平面偵測結果
subplot(1, 2, 1);
hold on; grid on; box on;
set(gca, 'YDir', 'reverse'); % 影像座標 Y 軸向下
xlim([0, 640]); ylim([0, 480]);
fill(img_pts(:, 1), img_pts(:, 2), [0.85 0.93 1], 'EdgeColor', 'b', 'LineWidth', 2);
scatter(img_pts(:, 1), img_pts(:, 2), 60, 'r', 'filled');
labels = {'A', 'B', 'C', 'D (驗證點)'};
for i = 1:4
    text(img_pts(i, 1)+8, img_pts(i, 2), labels{i}, 'FontWeight', 'bold');
end
title('相機畫面 (2D 像素座標)');
xlabel('u (pixels)'); ylabel('v (pixels)');

% 右圖：3D 世界座標系中的標記板與估計出的相機位置/視線
subplot(1, 2, 2);
hold on; grid on; axis equal;
fill3(world_pts(:, 1), world_pts(:, 2), world_pts(:, 3), [0.85 0.93 1], 'EdgeColor', 'b', 'LineWidth', 2);
scatter3(cam_pos_world(1), cam_pos_world(2), cam_pos_world(3), 100, 'm', 'filled');
text(cam_pos_world(1), cam_pos_world(2), cam_pos_world(3)+0.03, '估計相機位置', 'Color', 'm', 'FontWeight', 'bold');

% 畫出相機到四個角點的視線與相機光軸
for i = 1:4
    plot3([cam_pos_world(1), world_pts(i, 1)], ...
          [cam_pos_world(2), world_pts(i, 2)], ...
          [cam_pos_world(3), world_pts(i, 3)], '--', 'Color', [0.5 0.5 0.5]);
end
cam_z_axis = R_est' * [0; 0; 0.15]; % 相機朝向 (光軸)
quiver3(cam_pos_world(1), cam_pos_world(2), cam_pos_world(3), ...
        cam_z_axis(1), cam_z_axis(2), cam_z_axis(3), 'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);

title(sprintf('3D 空間重建 (距離標記板 %.1f cm)', norm(cam_pos_world)*100));
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
view(40, 25);

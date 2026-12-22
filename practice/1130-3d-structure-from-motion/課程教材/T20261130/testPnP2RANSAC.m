clear; clc; close all;
rng(42); % 固定隨機種子以便重現結果

%% 1. 建立環境 3D 地圖點雲 (Map Points) 與相機內參
num_map_pts = 150;
% 在車輛前方與兩側產生 150 個 3D 特徵地標 (單位: 公尺)
map_pts = [
    (rand(num_map_pts, 1) - 0.5) * 20, ...  % X: 左右範圍 -10m ~ +10m
    (rand(num_map_pts, 1) - 0.2) * 8,  ...  % Y: 高度範圍 -1.6m ~ +6.4m
    rand(num_map_pts, 1) * 45 + 5           % Z: 前方深度 5m ~ 50m
];

% 相機內參矩陣 K (640x480)
fx = 600; fy = 600;
cx = 320; cy = 240;
K = [fx,  0, cx;
      0, fy, cy;
      0,  0,  1];

%% 2. 產生車輛真實行駛軌跡 (Ground Truth Trajectory, 共 30 幀)
num_frames = 30;
gt_positions = zeros(num_frames, 3);
gt_R = cell(num_frames, 1);

for f = 1:num_frames
    t_step = (f - 1) * 0.8; % 每幀前進約 0.8 公尺
    % 模擬 S 型轉彎軌跡
    x_pos = 2.5 * sin(t_step * 0.15);
    y_pos = 1.5; % 相機離地高度 1.5m
    z_pos = t_step;
    gt_positions(f, :) = [x_pos, y_pos, z_pos];
    
    % 計算車頭朝向 (切線方向 Yaw 角)
    yaw = atan2(2.5 * 0.15 * cos(t_step * 0.15), 1);
    % 世界座標到相機座標的旋轉矩陣 (假設相機 Z 軸朝前、Y 軸朝下)
    R_wc = [cos(yaw),  0, -sin(yaw);
            0,        -1,  0;
            sin(yaw),  0,  cos(yaw)];
    gt_R{f} = R_wc;
end

%% 3. 逐幀執行特徵匹配與 PnP + RANSAC 軌跡估計
est_positions = zeros(num_frames, 3);
inlier_ratios = zeros(num_frames, 1);

% RANSAC 參數設定
ransac_iters = 150;      % 迭代次數
reproj_thresh = 3.0;     % 內點重投影誤差門檻 (pixels)

for f = 1:num_frames
    R_true = gt_R{f};
    C_true = gt_positions(f, :)';
    t_true = -R_true * C_true;
    
    % --- A. 模擬當前幀的 2D-3D 特徵匹配 (含雜訊與 30% 誤匹配 Outliers) ---
    visible_3d = [];
    obs_2d = [];
    for i = 1:num_map_pts
        P_cam = R_true * map_pts(i, :)' + t_true;
        if P_cam(3) > 1.0 % 僅保留在相機前方的點
            uv = K * (P_cam / P_cam(3));
            if uv(1) >= 0 && uv(1) <= 640 && uv(2) >= 0 && uv(2) <= 480
                visible_3d = [visible_3d; map_pts(i, :)];
                % 加入 1.0 pixel 測量雜訊
                uv_noisy = uv(1:2)' + randn(1, 2) * 1.0;
                obs_2d = [obs_2d; uv_noisy];
            end
        end
    end
    
    num_corr = size(visible_3d, 1);
    % 故意將 30% 的匹配替換成完全錯誤的隨機像素 (模擬誤匹配 Outliers)
    num_outliers = round(0.30 * num_corr);
    outlier_idx = randperm(num_corr, num_outliers);
    obs_2d(outlier_idx, :) = [rand(num_outliers, 1)*640, rand(num_outliers, 1)*480];
    
    % --- B. RANSAC 迴圈：每次隨機抽 3 點解 P3P，並用第 4 點與全體點計票 ---
    best_inliers = [];
    best_R = eye(3);
    best_t = zeros(3, 1);
    
    for iter = 1:ransac_iters
        % 隨機抽取 4 個不重複匹配點 (前 3 點算 P3P，第 4 點選唯一解)
        sample_idx = randperm(num_corr, 4);
        pts3_sub = visible_3d(sample_idx, :);
        pts2_sub = obs_2d(sample_idx, :);
        
        % 呼叫下方自訂的 P3P 求解函式取得候選姿態
        [R_cands, t_cands] = solve_p3p_candidates(pts3_sub, pts2_sub, K);
        
        for c = 1:length(R_cands)
            R_c = R_cands{c};
            t_c = t_cands{c};
            
            % 計算所有特徵點的重投影誤差
            P_cam_all = (R_c * visible_3d' + t_c)';
            valid_z = P_cam_all(:, 3) > 0.1;
            
            uv_proj = (K * (P_cam_all' ./ P_cam_all(:, 3)'))';
            errs = vecnorm(uv_proj(:, 1:2) - obs_2d, 2, 2);
            
            inliers = find(valid_z & (errs < reproj_thresh));
            if length(inliers) > length(best_inliers)
                best_inliers = inliers;
                best_R = R_c;
                best_t = t_c;
            end
        end
    end
    
    % 紀錄最佳相機世界位置 (-R' * t) 與內點比例
    est_positions(f, :) = (-best_R' * best_t)';
    inlier_ratios(f) = length(best_inliers) / num_corr * 100;
end

% 計算整體軌跡平均定位誤差 (ATE)
ate = mean(vecnorm(est_positions - gt_positions, 2, 2));
fprintf('=== 車輛視覺軌跡追蹤完成 ===\n');
fprintf('平均絕對軌跡誤差 (ATE): %.4f 公尺\n', ate);
fprintf('平均 RANSAC 內點保留率: %.1f%% (成功剔除 30%% 誤匹配)\n', mean(inlier_ratios));

%% 4. 繪製 3D 地圖點雲與車輛行駛軌跡對比圖
figure('Name', 'PnP + RANSAC 車輛即時軌跡追蹤', 'Color', 'w', 'Position', [100, 100, 1100, 500]);

% 左圖：3D 空間軌跡與地圖點雲
subplot(1, 2, 1);
hold on; grid on; axis equal;
scatter3(map_pts(:, 1), map_pts(:, 3), map_pts(:, 2), 18, [0.6 0.6 0.6], 'filled', 'DisplayName', '3D 地圖點雲');
plot3(gt_positions(:, 1), gt_positions(:, 3), gt_positions(:, 2), 'b-', 'LineWidth', 2.5, 'DisplayName', '真實車輛軌跡 (GT)');
plot3(est_positions(:, 1), est_positions(:, 3), est_positions(:, 2), 'r--o', 'LineWidth', 1.8, 'MarkerSize', 5, 'DisplayName', 'PnP + RANSAC 估計軌跡');
xlabel('X 左右偏移 (m)'); ylabel('Z 前進距離 (m)'); zlabel('Y 高度 (m)');
title(sprintf('3D 空間軌跡重建 (平均誤差: %.3f m)', ate));
legend('Location', 'northeast');
view(35, 30);

% 右圖：俯視圖 (Top-Down View，最常用於自駕車軌跡評估)
subplot(1, 2, 2);
hold on; grid on; axis equal;
plot(gt_positions(:, 1), gt_positions(:, 3), 'b-', 'LineWidth', 2.5, 'DisplayName', '真實軌跡');
plot(est_positions(:, 1), est_positions(:, 3), 'r--o', 'LineWidth', 1.8, 'MarkerSize', 5, 'DisplayName', 'PnP + RANSAC 估計');
xlabel('X 左右偏移 (m)'); ylabel('Z 前進距離 (m)');
title('車輛行駛軌跡俯視圖 (鳥瞰視角)');
legend('Location', 'northwest');

%% ========================================================================
%% 局部函式：基於圖片方程式的 P3P + 第 4 點驗證求解器
%% ========================================================================
function [R_list, t_list] = solve_p3p_candidates(pts3, pts2, K)
    R_list = {}; t_list = {};
    rays = zeros(3, 3);
    for i = 1:3
        v = K \ [pts2(i, :)'; 1];
        rays(:, i) = v / norm(v);
    end
    
    alpha = acos(max(-1, min(1, dot(rays(:, 2), rays(:, 3)))));
    beta  = acos(max(-1, min(1, dot(rays(:, 1), rays(:, 3)))));
    gamma = acos(max(-1, min(1, dot(rays(:, 1), rays(:, 2)))));
    
    a_p = norm(pts3(2, :) - pts3(3, :));
    b_p = norm(pts3(1, :) - pts3(3, :));
    c_p = norm(pts3(1, :) - pts3(2, :));
    if c_p < 1e-6, return; end
    
    p = 2*cos(alpha); q = 2*cos(beta); r = 2*cos(gamma);
    a = (a_p / c_p)^2; b = (b_p / c_p)^2;
    
    v2 = 1/b; v1 = -q/b; v0 = 1/b;
    n2 = 1 + (a - 1)*v2; n1 = (a - 1)*v1; n0 = -1 + (a - 1)*v0;
    
    poly_x = conv([1 - v2, -v1, -v0], conv([r, -p], [r, -p])) ...
           + conv([n2, n1, n0], [n2, n1, n0]) ...
           - conv([r, 0], conv([n2, n1, n0], [r, -p]));
    if any(isnan(poly_x)) || any(isinf(poly_x)), return; end
    x_roots = roots(poly_x);
    
    best_err4 = inf;
    best_R = []; best_t = [];
    
    for i = 1:length(x_roots)
        xi = x_roots(i);
        if abs(imag(xi)) < 1e-6 && real(xi) > 0
            xi = real(xi);
            vi = (xi^2 + 1 - xi*q) / b;
            denom = xi*r - p;
            if vi > 0 && abs(denom) > 1e-8
                yi = (xi^2 - 1 + (a - 1)*vi) / denom;
                if yi > 0
                    Z_s = c_p / sqrt(vi);
                    X_s = xi * Z_s;
                    Y_s = yi * Z_s;
                    
                    pts_cam = [X_s * rays(:, 1)'; Y_s * rays(:, 2)'; Z_s * rays(:, 3)'];
                    pts_w = pts3(1:3, :);
                    
                    c_w = mean(pts_w, 1); c_c = mean(pts_cam, 1);
                    [U, ~, V] = svd((pts_w - c_w)' * (pts_cam - c_c));
                    R_c = V * diag([1, 1, det(V*U')]) * U';
                    t_c = c_c' - R_c * c_w';
                    
                    % 第 4 點驗證篩選
                    P4_c = R_c * pts3(4, :)' + t_c;
                    if P4_c(3) > 0
                        uv4 = K * (P4_c / P4_c(3));
                        err4 = norm(uv4(1:2)' - pts2(4, :));
                        if err4 < best_err4
                            best_err4 = err4;
                            best_R = R_c;
                            best_t = t_c;
                        end
                    end
                end
            end
        end
    end
    
    if ~isempty(best_R)
        R_list{1} = best_R;
        t_list{1} = best_t;
    end
end

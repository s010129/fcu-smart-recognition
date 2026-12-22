clear; clc; close all;

%% 1. 直接載入 MATLAB 本地安裝目錄內建的真實序列影像 (完全無需網路下載)
dataFolder = fullfile(toolboxdir('vision'), 'visiondata', 'building');
imds = imageDatastore(dataFolder);
numImages = numel(imds.Files);
fprintf('成功從本地載入 %d 張真實序列影像！\n', numImages);

% 讀取第一張影像並設定相機內部參數矩陣 K
I1 = im2gray(readimage(imds, 1));
imageSize = size(I1);
focalLength    = [imageSize(2), imageSize(2)];
principalPoint = [imageSize(2)/2, imageSize(1)/2];
intrinsics     = cameraIntrinsics(focalLength, principalPoint, imageSize);
K              = intrinsics.K;

%% 2. 初始化：利用第 1 幀與第 2 幀真實影像建立初始 3D 地圖點雲
I2 = im2gray(readimage(imds, 2));

pts1 = detectORBFeatures(I1, 'ScaleFactor', 1.2, 'NumLevels', 8);
pts2 = detectORBFeatures(I2, 'ScaleFactor', 1.2, 'NumLevels', 8);
[feat1, validPts1] = extractFeatures(I1, pts1);
[feat2, validPts2] = extractFeatures(I2, pts2);

indexPairs = matchFeatures(feat1, feat2, 'Unique', true, 'MaxRatio', 0.8);
matchedPts1 = validPts1(indexPairs(:, 1));
matchedPts2 = validPts2(indexPairs(:, 2));

% 估計第 1 幀到第 2 幀的本質矩陣 (Essential Matrix) 與相對姿態
[E, inlierIdx] = estimateEssentialMatrix(matchedPts1, matchedPts2, intrinsics);
inlierPts1 = matchedPts1(inlierIdx);
inlierPts2 = matchedPts2(inlierIdx);
[relOrient, relLoc] = relativeCameraPose(E, intrinsics, inlierPts1, inlierPts2);

% 三角測量 (Triangulation) 重建真實場景的 3D 地圖點雲
camMatrix1 = cameraMatrix(intrinsics, eye(3), zeros(1, 3));
[R2, t2]   = cameraPoseToExtrinsics(relOrient, relLoc);
camMatrix2 = cameraMatrix(intrinsics, R2, t2);
[mapPoints3D, validTriIdx] = triangulate(inlierPts1, inlierPts2, camMatrix1, camMatrix2);

% 過濾深度異常點，保留高品質 3D 地圖點與對應的特徵描述子
validMask = validTriIdx & (mapPoints3D(:, 3) > 0.2) & (mapPoints3D(:, 3) < 50);
mapPoints3D = mapPoints3D(validMask, :);

% 修正處：先對 indexPairs 取 inlierIdx，再透過 .Features 存取 binaryFeatures 矩陣
matchedIdx2 = indexPairs(inlierIdx, 2);
validIdx2   = matchedIdx2(validMask);
mapFeatures = binaryFeatures(feat2.Features(validIdx2, :));

fprintf('初始 3D 地圖建立完成，共包含 %d 個真實 3D 特徵點。\n', size(mapPoints3D, 1));

%% 3. 逐幀處理後續真實影像：比對特徵點並透過 P3P + RANSAC 計算即時軌跡
trajectory = zeros(numImages, 3);
trajectory(1, :) = zeros(1, 3);
trajectory(2, :) = relLoc;

fig = figure('Name', '真實序列影像 PnP + RANSAC 視覺里程計', 'Color', 'w', 'Position', [100 100 1200 500]);

for frameIdx = 3:numImages
    currI = im2gray(readimage(imds, frameIdx));
    
    % 偵測當前真實畫面的 ORB 特徵點
    currPts = detectORBFeatures(currI, 'ScaleFactor', 1.2, 'NumLevels', 8);
    [currFeat, currValidPts] = extractFeatures(currI, currPts);
    
    % 將當前畫面特徵與「既有 3D 地圖點雲特徵」進行比對
    idxPairs3D2D = matchFeatures(mapFeatures, currFeat, 'Unique', true, 'MaxRatio', 0.85);
    matched3D = mapPoints3D(idxPairs3D2D(:, 1), :);
    matched2D = currValidPts(idxPairs3D2D(:, 2)).Location;
    
    numCorr = size(matched3D, 1);
    if numCorr < 6
        warning('第 %d 幀匹配點不足，沿用上一幀位置。', frameIdx);
        trajectory(frameIdx, :) = trajectory(frameIdx-1, :);
        continue;
    end
    
    % --- 呼叫自訂 P3P + RANSAC 計算當前幀相機姿態 (R, t) ---
    [R_est, t_est, inliers] = run_p3p_ransac(matched3D, matched2D, K, 300, 4.0);
    
    % 計算相機中心在世界座標系中的 3D 位置 (-R' * t)
    camPos = (-R_est' * t_est)';
    trajectory(frameIdx, :) = camPos;
    
    % --- 即時繪製畫面特徵追蹤與 3D 軌跡 ---
    subplot(1, 2, 1);
    imshow(currI); hold on;
    outliers = setdiff(1:numCorr, inliers);
    plot(matched2D(outliers, 1), matched2D(outliers, 2), 'rx', 'MarkerSize', 6, 'LineWidth', 1.2);
    plot(matched2D(inliers, 1), matched2D(inliers, 2), 'go', 'MarkerSize', 6, 'LineWidth', 1.5);
    title(sprintf('第 %d / %d 幀真實畫面 (內點: %d/%d)', frameIdx, numImages, length(inliers), numCorr));
    legend({'誤匹配 (Outliers)', '有效內點 (Inliers)'}, 'Location', 'southoutside');
    hold off;
    
    subplot(1, 2, 2);
    scatter3(mapPoints3D(:, 1), mapPoints3D(:, 3), -mapPoints3D(:, 2), 18, [0.5 0.5 0.5], 'filled');
    hold on; grid on; axis equal;
    plot3(trajectory(1:frameIdx, 1), trajectory(1:frameIdx, 3), -trajectory(1:frameIdx, 2), ...
          'b-o', 'LineWidth', 2, 'MarkerFaceColor', 'r', 'MarkerSize', 6);
    xlabel('X (左右)'); ylabel('Z (前進深度)'); zlabel('Y (高度)');
    title('即時估計相機 3D 軌跡與地圖點雲');
    view(25, 30);
    hold off;
    drawnow;
end

%% ========================================================================
%% 局部函式 1：P3P + RANSAC 主迴圈
%% ========================================================================
function [best_R, best_t, best_inliers] = run_p3p_ransac(pts3, pts2, K, maxIters, thresh)
    numPts = size(pts3, 1);
    best_inliers = [];
    best_R = eye(3);
    best_t = zeros(3, 1);
    
    for iter = 1:maxIters
        idx = randperm(numPts, 4);
        [R_c, t_c] = solve_p3p_single(pts3(idx, :), pts2(idx, :), K);
        if isempty(R_c), continue; end
        
        P_cam = (R_c * pts3' + t_c)';
        valid_z = P_cam(:, 3) > 0.1;
        uv_proj = (K * (P_cam' ./ P_cam(:, 3)'))';
        errs = vecnorm(uv_proj(:, 1:2) - pts2, 2, 2);
        
        inliers = find(valid_z & (errs < thresh));
        if length(inliers) > length(best_inliers)
            best_inliers = inliers;
            best_R = R_c;
            best_t = t_c;
        end
    end
end

%% ========================================================================
%% 局部函式 2：P3P 四次多項式求解器 (對應圖片方程式)
%% ========================================================================
function [best_R, best_t] = solve_p3p_single(pts3, pts2, K)
    best_R = []; best_t = [];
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
end

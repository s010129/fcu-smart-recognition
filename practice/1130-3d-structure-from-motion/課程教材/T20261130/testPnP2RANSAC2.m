clear; clc; close all;

%% 1. 載入本地 Automated Driving Toolbox 完整城市行車影片
searchDirs = {toolboxdir('vision')};
if exist('drivingScenario', 'class'), searchDirs{end+1} = toolboxdir('driving'); end
if exist('robotics', 'dir'), searchDirs{end+1} = toolboxdir('robotics'); end

videoList = [];
for d = 1:length(searchDirs)
    videoList = [videoList; dir(fullfile(searchDirs{d}, '**', '*.mp4')); dir(fullfile(searchDirs{d}, '**', '*.avi'))];
end

excludeNames = {'visiontraffic.avi', 'viptraffic.avi', 'vipunmarkedroad.avi', 'viplane.avi', 'vipmen.avi'};
bestVideo = '';
maxDuration = 0;
for i = 1:length(videoList)
    if ismember(videoList(i).name, excludeNames), continue; end
    fullVPath = fullfile(videoList(i).folder, videoList(i).name);
    try
        vrTmp = VideoReader(fullVPath);
        if vrTmp.Width >= 320 && vrTmp.Duration > maxDuration
            maxDuration = vrTmp.Duration;
            bestVideo = fullVPath;
        end
    catch
    end
end
assert(~isempty(bestVideo), '找不到本地長影片');

vReader = VideoReader(bestVideo);
totalFramesEst = floor(vReader.Duration * vReader.FrameRate);
fprintf('載入完整行車影片：%s (總長 %.1f 秒，約 %d 幀)\n', bestVideo, vReader.Duration, totalFramesEst);

frame1 = im2gray(readFrame(vReader));
[winH, winW] = size(frame1);
intrinsics = cameraIntrinsics([winW*0.85, winW*0.85], [winW/2, winH/2], [winH, winW]);
K = double(intrinsics.K);

% 跳過 4 幀建立明顯的前進視差
for k = 1:4, readFrame(vReader); end
frame2 = im2gray(readFrame(vReader));

%% 2. 初始化 3D 地圖點雲與 KLT 光流追蹤器
[mapPoints3D, trackedPts2D, relOrient, relLoc] = create_3d_map(frame1, frame2, intrinsics);

tracker = vision.PointTracker('MaxBidirectionalError', 2);
initialize(tracker, trackedPts2D, frame2);

keyFrameI = frame2;
keyFrameOrient = double(relOrient);
keyFrameLoc = double(relLoc);
framesSinceKF = 0;

%% 3. 逐幀播放完整行車影片 + 週期性關鍵幀更新
trajectory = zeros(totalFramesEst + 10, 3);
trajectory(2, :) = keyFrameLoc;
stepIdx = 2;
frameNum = 5;

figure('Name', '完整城市行車影片 PnP + RANSAC 視覺里程計', 'Color', 'w', 'Position', [50 60 1350 560]);

while hasFrame(vReader)
    currI = im2gray(readFrame(vReader));
    frameNum = frameNum + 1;
    stepIdx = stepIdx + 1;
    framesSinceKF = framesSinceKF + 1;
    
    [currPts2D, validTrack] = tracker(currI);
    matched3D = double(mapPoints3D(validTrack, :));
    matched2D = double(currPts2D(validTrack, :));
    numCorr = size(matched3D, 1);
    
    if numCorr >= 8
        [R_est, t_est, inliers] = run_p3p_ransac(matched3D, matched2D, K, 250, 2.5);
    else
        inliers = [];
    end
    
    if length(inliers) >= 8
        camOrient = double(R_est');
        camLoc = double((-R_est' * t_est)');
        trajectory(stepIdx, :) = camLoc;
    else
        vel = trajectory(stepIdx-1, :) - trajectory(max(1, stepIdx-2), :);
        camLoc = double(trajectory(stepIdx-1, :) + vel);
        camOrient = double(keyFrameOrient);
        trajectory(stepIdx, :) = camLoc;
    end
    
    % --- 每隔 15 幀或內點減少時，強制推進關鍵幀補充新路標點雲 ---
    if (framesSinceKF >= 15 || length(inliers) < 60) && norm(camLoc - keyFrameLoc) > 0.1
        [new3D, new2D] = expand_map_klt(keyFrameI, currI, keyFrameOrient, keyFrameLoc, camOrient, camLoc, intrinsics);
        if size(new3D, 1) > 30
            mapPoints3D = new3D;
            release(tracker);
            initialize(tracker, new2D, currI);
            keyFrameI = currI;
            keyFrameOrient = camOrient;
            keyFrameLoc = camLoc;
            framesSinceKF = 0;
        end
    end
    
    % 每 4 幀更新一次畫面，流暢播放完整 85 秒影片
    if mod(stepIdx, 4) == 0 || ~hasFrame(vReader)
        subplot(1, 3, 1);
        imshow(currI); hold on;
        if numCorr > 0
            outliers = setdiff(1:numCorr, inliers);
            plot(matched2D(outliers, 1), matched2D(outliers, 2), 'rx', 'MarkerSize', 4);
            plot(matched2D(inliers, 1), matched2D(inliers, 2), 'go', 'MarkerSize', 4, 'LineWidth', 1.2);
        end
        title(sprintf('第 %d / %d 幀 (內點: %d/%d)', frameNum, totalFramesEst, length(inliers), numCorr));
        hold off;
        
        subplot(1, 3, 2);
        traj_valid = trajectory(2:stepIdx, :);
        plot3(traj_valid(:, 1), traj_valid(:, 3), -traj_valid(:, 2), 'b-', 'LineWidth', 2);
        hold on; grid on; axis equal;
        scatter3(traj_valid(1, 1), traj_valid(1, 3), -traj_valid(1, 2), 60, 'g', 'filled');
        scatter3(traj_valid(end, 1), traj_valid(end, 3), -traj_valid(end, 2), 60, 'r', 'filled');
        xlabel('X (左右偏移)'); ylabel('Z (前進距離)'); zlabel('Y (起伏)');
        title(sprintf('車輛 3D 軌跡放大圖 (總位移: %.1f 單位)', norm(traj_valid(end,:) - traj_valid(1,:))));
        legend({'行駛軌跡', '起點', '當前位置'}, 'Location', 'southoutside');
        view(25, 30); hold off;
        
        subplot(1, 3, 3);
        plot(traj_valid(:, 1), traj_valid(:, 3), 'b-o', 'LineWidth', 1.8, 'MarkerSize', 3);
        hold on; grid on; axis equal;
        plot(traj_valid(1, 1), traj_valid(1, 3), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 7);
        plot(traj_valid(end, 1), traj_valid(end, 3), 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
        xlabel('X (左右偏移)'); ylabel('Z (前進距離)');
        title('車輛行駛軌跡鳥瞰俯視圖 (Top-Down)');
        hold off;
        drawnow;
    end
end

%% ========================================================================
%% 局部函式定義
%% ========================================================================
function [pts3D, pts2D, relOrient, relLoc] = create_3d_map(I1, I2, intrinsics)
    pts1 = detectMinEigenFeatures(I1, 'MinQuality', 0.005);
    trk = vision.PointTracker('MaxBidirectionalError', 2);
    initialize(trk, pts1.Location, I1);
    [pts2Loc, valid] = trk(I2);
    m1 = pts1.Location(valid, :); m2 = pts2Loc(valid, :);
    [E, inIdx] = estimateEssentialMatrix(m1, m2, intrinsics);
    in1 = m1(inIdx, :); in2 = m2(inIdx, :);
    [relOrient, relLoc] = relativeCameraPose(E, intrinsics, in1, in2);
    relOrient = double(relOrient); relLoc = double(relLoc);
    [R2, t2] = cameraPoseToExtrinsics(relOrient, relLoc);
    [triPts, vTri] = triangulate(double(in1), double(in2), cameraMatrix(intrinsics, eye(3), zeros(1,3)), cameraMatrix(intrinsics, R2, t2));
    mask = vTri & (triPts(:, 3) > 0.2) & (triPts(:, 3) < 100);
    pts3D = double(triPts(mask, :)); pts2D = single(in2(mask, :));
end

function [pts3D, pts2D] = expand_map_klt(I1, I2, O1, L1, O2, L2, intrinsics)
    pts3D = []; pts2D = [];
    % 強制統一轉為 double 避免 single/double 混合報錯
    O1 = double(O1); L1 = double(L1);
    O2 = double(O2); L2 = double(L2);
    pts1 = detectMinEigenFeatures(I1, 'MinQuality', 0.005);
    trk = vision.PointTracker('MaxBidirectionalError', 2);
    initialize(trk, pts1.Location, I1);
    [pts2Loc, valid] = trk(I2);
    m1 = double(pts1.Location(valid, :)); m2 = double(pts2Loc(valid, :));
    if size(m1, 1) < 20, return; end
    [R1, t1] = cameraPoseToExtrinsics(O1, L1);
    [R2, t2] = cameraPoseToExtrinsics(O2, L2);
    [triPts, vTri] = triangulate(m1, m2, cameraMatrix(intrinsics, R1, t1), cameraMatrix(intrinsics, R2, t2));
    pCam2 = (R2 * triPts' + t2')';
    mask = vTri & (pCam2(:, 3) > 0.2) & (pCam2(:, 3) < 100);
    pts3D = double(triPts(mask, :)); pts2D = single(m2(mask, :));
end

function [best_R, best_t, best_inliers] = run_p3p_ransac(pts3, pts2, K, maxIters, thresh)
    numPts = size(pts3, 1); best_inliers = []; best_R = eye(3); best_t = zeros(3, 1);
    for iter = 1:maxIters
        idx = randperm(numPts, 4);
        [R_c, t_c] = solve_p3p_single(pts3(idx, :), pts2(idx, :), K);
        if isempty(R_c), continue; end
        P_cam = (R_c * pts3' + t_c)';
        uv_proj = (K * (P_cam' ./ P_cam(:, 3)'))';
        inliers = find((P_cam(:, 3) > 0.1) & (vecnorm(uv_proj(:, 1:2) - pts2, 2, 2) < thresh));
        if length(inliers) > length(best_inliers)
            best_inliers = inliers; best_R = R_c; best_t = t_c;
        end
    end
end

function [best_R, best_t] = solve_p3p_single(pts3, pts2, K)
    best_R = []; best_t = [];
    rays = zeros(3, 3);
    for i = 1:3, v = K \ [pts2(i, :)'; 1]; rays(:, i) = v / norm(v); end
    alpha = acos(max(-1, min(1, dot(rays(:, 2), rays(:, 3)))));
    beta  = acos(max(-1, min(1, dot(rays(:, 1), rays(:, 3)))));
    gamma = acos(max(-1, min(1, dot(rays(:, 1), rays(:, 2)))));
    a_p = norm(pts3(2, :) - pts3(3, :)); b_p = norm(pts3(1, :) - pts3(3, :)); c_p = norm(pts3(1, :) - pts3(2, :));
    if c_p < 1e-6, return; end
    p = 2*cos(alpha); q = 2*cos(beta); r = 2*cos(gamma);
    a = (a_p / c_p)^2; b = (b_p / c_p)^2;
    v2 = 1/b; v1 = -q/b; v0 = 1/b;
    n2 = 1 + (a - 1)*v2; n1 = (a - 1)*v1; n0 = -1 + (a - 1)*v0;
    poly_x = conv([1 - v2, -v1, -v0], conv([r, -p], [r, -p])) + conv([n2, n1, n0], [n2, n1, n0]) - conv([r, 0], conv([n2, n1, n0], [r, -p]));
    if any(isnan(poly_x)) || any(isinf(poly_x)), return; end
    x_roots = roots(poly_x);
    best_err4 = inf;
    for i = 1:length(x_roots)
        xi = x_roots(i);
        if abs(imag(xi)) < 1e-6 && real(xi) > 0
            xi = real(xi); vi = (xi^2 + 1 - xi*q) / b; denom = xi*r - p;
            if vi > 0 && abs(denom) > 1e-8
                yi = (xi^2 - 1 + (a - 1)*vi) / denom;
                if yi > 0
                    Z_s = c_p / sqrt(vi); X_s = xi * Z_s; Y_s = yi * Z_s;
                    pts_cam = [X_s * rays(:, 1)'; Y_s * rays(:, 2)'; Z_s * rays(:, 3)'];
                    pts_w = pts3(1:3, :);
                    c_w = mean(pts_w, 1); c_c = mean(pts_cam, 1);
                    [U, ~, V] = svd((pts_w - c_w)' * (pts_cam - c_c));
                    R_c = V * diag([1, 1, det(V*U')]) * U'; t_c = c_c' - R_c * c_w';
                    P4_c = R_c * pts3(4, :)' + t_c;
                    if P4_c(3) > 0
                        uv4 = K * (P4_c / P4_c(3)); err4 = norm(uv4(1:2)' - pts2(4, :));
                        if err4 < best_err4, best_err4 = err4; best_R = R_c; best_t = t_c; end
                    end
                end
            end
        end
    end
end

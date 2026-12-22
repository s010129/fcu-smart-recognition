%% 1. 讀取 MATLAB 內建測試影片 visiontraffic.avi
videoPath = 'visiontraffic.avi';
v = VideoReader(videoPath);

imgWidth  = v.Width;   % 640
imgHeight = v.Height;  % 360

%% 2. 載入 MATLAB 內建免下載車輛偵測器 (ACF)
detector = vehicleDetectorACF('front-rear-view');

%% 3. 自動偵測三條車道標線 (左白線、中白虛線、右黃線) 並擬合彎道弧線
cleanFrame = readFrame(v);
v.CurrentTime = 0;

hsvImg = rgb2hsv(cleanFrame);
H = hsvImg(:,:,1);
S = hsvImg(:,:,2);
V = hsvImg(:,:,3);

whiteMask  = (S < 0.25) & (V > 0.72);
yellowMask = (H > 0.06) & (H < 0.16) & (S > 0.35) & (V > 0.60);

yEval = (80:5:355)';

% (A) 左側白實線
leftPts = [];
for y = 80:4:355
    xMin = max(1, round(420 - 1.15 * y));
    xMax = min(imgWidth, xMin + 85);
    rowWhite = find(whiteMask(y, xMin:xMax)) + xMin - 1;
    if ~isempty(rowWhite)
        leftPts = [leftPts; max(rowWhite), y];
    end
end
pLeft = polyfit(leftPts(:,2), leftPts(:,1), 2);
xLeft = polyval(pLeft, yEval);

% (B) 中間白虛線 (基準中心線)
midPts = [];
for y = 80:4:355
    xMin = max(1, round(495 - 0.62 * y));
    xMax = min(imgWidth, xMin + 65);
    rowWhite = find(whiteMask(y, xMin:xMax)) + xMin - 1;
    if ~isempty(rowWhite)
        midPts = [midPts; mean(rowWhite), y];
    end
end
pMid = polyfit(midPts(:,2), midPts(:,1), 2);
xMid = polyval(pMid, yEval);

% (C) 右側黃實線
rightPts = [];
for y = 80:4:355
    rowYellow = find(yellowMask(y, 480:620)) + 480 - 1;
    if ~isempty(rowYellow)
        rightPts = [rightPts; mean(rowYellow), y];
    end
end
pRight = polyfit(rightPts(:,2), rightPts(:,1), 2);
xRight = polyval(pRight, yEval);

polyLeft  = [xLeft, yEval;  flipud(xMid), flipud(yEval)];
polyRight = [xMid,  yEval;  flipud(xRight), flipud(yEval)];

%% 4. 建立雙車道透視變換矩陣
yTop = yEval(1);    % 80
yBot = yEval(end);  % 355

srcPoints_Left  = [xLeft(1), yTop;  xMid(1), yTop;   xMid(end), yBot;   xLeft(end), yBot];
srcPoints_Right = [xMid(1),  yTop;  xRight(1), yTop; xRight(end), yBot; xMid(end), yBot];

centerLine_BEV_X = 300;
laneWidth_BEV_px = 150;

dstPoints_Left  = [centerLine_BEV_X - laneWidth_BEV_px, 0;  centerLine_BEV_X, 0;  centerLine_BEV_X, 360;  centerLine_BEV_X - laneWidth_BEV_px, 360];
dstPoints_Right = [centerLine_BEV_X, 0;  centerLine_BEV_X + laneWidth_BEV_px, 0;  centerLine_BEV_X + laneWidth_BEV_px, 360;  centerLine_BEV_X, 360];

tform_Left  = fitgeotform2d(srcPoints_Left,  dstPoints_Left,  'projective');
tform_Right = fitgeotform2d(srcPoints_Right, dstPoints_Right, 'projective');

%% 5. 設定距離換算比例尺
laneWidth_meters = 3.5;
xm_per_pix = laneWidth_meters / laneWidth_BEV_px;
ym_per_pix = 0.08;
ego_Y = imgHeight;

%% 5.5 【新增】偵測中間白虛線端點，建立藍色橫線並計算「左側標籤距離」
hasDash = false(imgHeight, 1);
for y = 80:355
    cx = round(polyval(pMid, y));
    x1 = max(1, cx - 6);
    x2 = min(imgWidth, cx + 6);
    if any(whiteMask(y, x1:x2))
        hasDash(y) = true;
    end
end

dashDiff   = diff([0; hasDash; 0]);
dashStarts = find(dashDiff == 1);
dashEnds   = find(dashDiff == -1) - 1;

validDash  = (dashEnds - dashStarts) >= 5;
dashStarts = dashStarts(validDash);
dashEnds   = dashEnds(validDash);

% 過濾太靠近的重複線段 (間距小於 8 像素只保留一條，避免上方文字標籤重疊)
rawY = unique([80; 355; dashStarts; dashEnds]);
allHorizY = rawY(1);
for k = 2:length(rawY)
    if (rawY(k) - allHorizY(end)) >= 8
        allHorizY = [allHorizY; rawY(k)];
    end
end

numHoriz = length(allHorizY);
blueHorizLines = zeros(numHoriz, 4);
midCrossPts    = zeros(numHoriz, 2);
lineTagPos     = zeros(numHoriz, 2);
lineTagStr     = cell(numHoriz, 1);

for k = 1:numHoriz
    yk = allHorizY(k);
    xl = polyval(pLeft, yk);   % 左側白線 X 座標
    xr = polyval(pRight, yk);  % 右側黃線 X 座標
    xm = polyval(pMid, yk);    % 中間黃線 X 座標
    
    blueHorizLines(k, :) = [xl, yk, xr, yk];
    midCrossPts(k, :)    = [xm, yk];
    
    % 透過透視變換計算該橫線對應的真實縱向距離 (公尺)
    bevLinePt = transformPointsForward(tform_Left, [xm, yk]);
    lineDist_m = (ego_Y - bevLinePt(2)) * ym_per_pix;
    
    % 依照你手繪的黑框位置：放在左側白線外緣 (xl - 52) 的上方 (yk - 22)
    tagX = max(5, xl - 52);
    tagY = max(5, yk - 22);
    lineTagPos(k, :) = [tagX, tagY];
    lineTagStr{k}    = sprintf('%.1f m', lineDist_m);
end

%% 6. 逐幀讀取影片、車輛偵測與測距
hFig = figure('Name', '白虛線端點橫向刻度線與距離標示 + 車輛測距', 'NumberTitle', 'off');

while hasFrame(v) && ishandle(hFig)
    frame = readFrame(v);
    
    [bboxes, scores] = detect(detector, frame);
    carBboxes = bboxes(scores > 5, :);
    
    annotatedFrame = frame;
    
    % 繪製雙車道半透明區域與邊框
    roiLeft  = reshape(polyLeft',  1, []);
    roiRight = reshape(polyRight', 1, []);
    annotatedFrame = insertShape(annotatedFrame, 'FilledPolygon', roiLeft,  'Color', 'cyan',    'Opacity', 0.15);
    annotatedFrame = insertShape(annotatedFrame, 'FilledPolygon', roiRight, 'Color', 'magenta', 'Opacity', 0.15);
    annotatedFrame = insertShape(annotatedFrame, 'Polygon',       roiLeft,  'Color', 'cyan',    'LineWidth', 2);
    annotatedFrame = insertShape(annotatedFrame, 'Polygon',       roiRight, 'Color', 'magenta', 'LineWidth', 2);
    
    % 繪製「中間基準車道線」(亮黃色實線)
    midLineCoords = reshape([xMid, yEval]', 1, []);
    annotatedFrame = insertShape(annotatedFrame, 'Line', midLineCoords, 'Color', 'yellow', 'LineWidth', 3);
    
    % 繪製所有藍色橫向線段與中線交點
    annotatedFrame = insertShape(annotatedFrame, 'Line', blueHorizLines, 'Color', 'blue', 'LineWidth', 2);
    annotatedFrame = insertMarker(annotatedFrame, midCrossPts, 'o', 'Color', 'yellow', 'Size', 4);
    
    % 【新增】依照黑色手繪框位置，在每條藍色橫線左側標示距離標籤
    annotatedFrame = insertText(annotatedFrame, lineTagPos, lineTagStr, ...
        'FontSize', 10, 'BoxColor', 'black', 'BoxOpacity', 0.75, 'TextColor', 'white');
    
    if ~isempty(carBboxes)
        groundX = carBboxes(:, 1) + carBboxes(:, 3) / 2;
        groundY = carBboxes(:, 2) + carBboxes(:, 4);
        groundPoints = [groundX, groundY];
        
        inLeft  = inpolygon(groundX, groundY, polyLeft(:,1),  polyLeft(:,2));
        inRight = inpolygon(groundX, groundY, polyRight(:,1), polyRight(:,2));
        
        numCars = size(carBboxes, 1);
        labelStr = cell(numCars, 1);
        
        for i = 1:numCars
            pt = groundPoints(i, :);
            
            if inRight(i)
                bevPt = transformPointsForward(tform_Right, pt);
            else
                bevPt = transformPointsForward(tform_Left, pt);
            end
            
            longitudinal_dist = (ego_Y - bevPt(2)) * ym_per_pix;
            lateral_offset = (bevPt(1) - centerLine_BEV_X) * xm_per_pix;
            
            if lateral_offset < 0
                sideStr = sprintf('L: %.2f m', abs(lateral_offset));
            else
                sideStr = sprintf('R: %.2f m', abs(lateral_offset));
            end
            
            labelStr{i} = sprintf('%s | Dist: %.1f m', sideStr, longitudinal_dist);
            
            midX_at_carY = polyval(pMid, pt(2));
            annotatedFrame = insertShape(annotatedFrame, 'Line', [pt(1), pt(2), midX_at_carY, pt(2)], ...
                'Color', 'green', 'LineWidth', 2);
        end
        
        annotatedFrame = insertObjectAnnotation(annotatedFrame, 'rectangle', carBboxes, labelStr, ...
            'Color', 'white', 'TextColor', 'black', 'FontSize', 10, 'LineWidth', 2);
        annotatedFrame = insertMarker(annotatedFrame, groundPoints, 'o', 'Color', 'red', 'Size', 6);
    end
    
    imshow(annotatedFrame);
    drawnow;
end

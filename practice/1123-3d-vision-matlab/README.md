# 11/23 3D 視覺：Shape from Shading 與相機投影（MATLAB）

課堂作業「HW moon surface Tom」繳交的 MATLAB 執行結果截圖。

| 檔案 | 內容 |
| --- | --- |
| [`01_月球隕石坑_shape_from_shading.png`](01_月球隕石坑_shape_from_shading.png) | 月球表面隕石坑 3D 地形重建：由單張月球影像反推法線圖（Normal Map），用 Frankot-Chellappa 積分得到高程（DEM），畫出等高線圖、橫切面剖面與可旋轉的 3D 地形 |
| [`02_科學怪人肖像_shape_from_shading.png`](02_科學怪人肖像_shape_from_shading.png) | 用同樣的 Shape from Shading 方法把 2D 科學怪人肖像重建成 3D 浮雕：原圖、等高線疊圖，以及把原圖紋理貼在 3D 網格上的立體圖 |
| [`03_花瓶剛體運動與投影.png`](03_花瓶剛體運動與投影.png) | 3D 相機座標系中花瓶做 25 幀剛體運動（旋轉＋平移），右側是投影到 2D 影像平面後的花瓶變形與特徵點軌跡 |
| [`04_相機座標系與花瓶運動.png`](04_相機座標系與花瓶運動.png) | 相機內參 K、外參 R、t 與剛體運動量（總旋轉 35°），3D 全景與局部特寫 |

相機內參矩陣 K 來自 [11/16 相機校正](../1116-camera-calibration)。

## 課程教材

課堂發的教材，版權屬課程授課教師：

- [第二週 Compute Fundamental Matrix（投影片）](課程教材/第二週_Compute_Fundamental_Matrix.pdf)：基礎矩陣、RANSAC、Shape from Shading、BRDF 與 Phong 反射模型
- [`T20261123/`](課程教材/T20261123)：課堂 MATLAB 範例程式（BRDF／Shape from Shading、月球表面、PnP 位姿估計、RANSAC 內點篩選）

課堂壓縮檔裡另有第三方的 [BRDFcapture](https://github.com/shidahe/BRDFcapture) 專案與材質照片，未放在這裡，需要時到原專案下載。

這份作業繳交的是執行結果截圖，自己寫的 MATLAB 程式碼未收錄。

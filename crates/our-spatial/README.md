# our-spatial (M1)

OUR 專案的底層確定性空間數學與索引模組（單向依賴 DAG 最底層，對上層零感知）。

## 職責邊界

1. **確定性坐標基元（節點 1.1a）**：
   - `SpaceZoneId`（多空間域隔離標識，`0` 為全球開放域）；
   - 純軟 `libm` 閉式 `LLA <-> ECEF (f64) <-> LocalENU (f32)` 轉換（杜絕跨架構 `arm64 / x86_64` 浮點差異）；
   - `BoundingSphereECEF` 與 `f64` 規範化位雜湊（`-0.0 -> +0.0`）。
2. **動態空間索引與運動學積分（節點 1.1b）**：
   - 3D ECEF 動態空間索引與球域/半徑查詢；
   - 二階運動學包線積分。
3. **權威環境與地形通視底座（節點 1.1c）**：
   - `EnvProvider` 統一環境採樣與通視查詢契約（`query_env` / `query_los`）；
   - 顯式瓦片缺失告警（`ElevationSource::FallbackContour { missing_tile }`）與分域高程/海深約束。
4. **重疊覆蓋範圍布爾聯集幾何引擎（節點 1.3c.1）**：
   - `CoveragePrimitive2d`（全向圓、方向扇形、近界盲區圓環）離散化與局部切平面 `i_overlay` 偶奇/非零布爾聯集（`union_coverages_to_ecef`），輸出無自相交外包絡環與內孔洞環。

## 核心實現要點

- **`src/hash.rs`**：`canonicalize_f64` / `canonicalize_f32`（統一 `-0.0 -> +0.0` 與靜默 `NaN` 位模式）與 `DeterministicHasher`（按小端 IEEE-754 位序列計算 SHA-256）。
- **`src/coords.rs`（節點 `1.1a` + 審計加固）**：
  - 全工作區鎖死 `glam` 為 `default-features = false, features = ["libm", "scalar-math", "serde"]`，徹底禁用平台相關 `std` 數學庫與 `arm64 NEON / x86_64 SSE2` SIMD 指令差異；
  - `EcefPos`、`LlaCoord`、`TransformEcef`、`BoundingSphereEcef` 全部採用私有欄位 + `#[serde(try_from = ...)]` 單一 Canonical 構造入口，確保包括反序列化在內的任何路徑均無法繞過 Fail-Fast 校驗與 `-0.0` 歸一化；
  - `TransformEcef`：對齊類圖與線協議，內建基於 `libm::sqrtf` 的雙覆蓋正半球規範化（消除 `q` 與 `-q` 同旋轉異雜湊問題）及 56B `StateFrame` 所需的 `pack_quat_i16 / unpack_quat_i16`（誤差 `< 0.003°`）；
  - `lla_to_ecef` / `ecef_to_lla`：純軟 `libm` 閉式展開（2 階 Bowring + 無分支正交高程投影），在 `-11 km` 海溝至 `36,000 km` 高軌全程亞微米級往返精度；
  - `LocalEnuFrame`：先在 `f64` 減去 `origin_ecef` 再投影轉 `f32` 供渲染浮點原點使用。
- **`src/index.rs`（節點 `1.1b`：確定性 3D 動態空間索引，實測 10 萬點 `< 1.70 ms`）**：
  - `SpatialIndex3d`：採用按 `SpaceZoneId` 分區、33-bit 分段地球殼層聚焦 Morton 碼（`[-6,600 km, +6,600 km]` 戰鬥殼層高密度桶分配，防止少數 `36,000 km` 高軌衛星稀釋近地戰場空間分辨率）+ 單遍預計算直方圖 3 趟 11-bit 穩定 LSD 基數排序（Terdiman Precomputed-Histogram Radix Sort，壓縮為單個 `u64` 鍵 `(morton_33 << 31) | idx_31`）+ 扁平精確 `f64` AABB BVH；
  - 重複 `EntityId`（含跨 `SpaceZoneId` 重複）100% Fail-Fast 報錯；構建結果與輸入切片順序完全無關；`query_sphere_into` 使用固定 64 層棧上數組（零堆分配、線程安全只讀 `&self`）並始終按 `EntityId` 嚴格升序確定性輸出。
- **`src/kinematics.rs`（節點 `1.1b`：組件化二階運動學與無奇點包線積分）**：
  - 統一機體右手座標系 `FLU (+X Forward, +Y Left, +Z Up)`，實作私有封裝校驗的 `MobilityDomain`、`KinematicEnvelope`、`KinematicsComponent` 與 `MotionIntent`；
  - `ellipsoid_normal_ecef` 採用純代數 2 階 Bowring 比值直接輸出法向量（零三角函數往返開銷）；`step_kinematics` 保證事務原子性（任何異常返回時絕不半途污染組件狀態）；
  - 直接在 3D 笛卡爾 ECEF 空間完成二階角加速度/線加速度積分、正交分解速度包線鉗制與橢球曲率平行輸運，消除南北極奇點與日界線跳變。
- **`src/env.rs`（步驟 `1.1c.1`：權威環境抽象 `EnvProvider` 與標準測試山脈地形）**：
  - 定義全系統唯一的非阻塞環境查詢契約 `EnvProvider`（`query_env` 返回陸地/海床高程、水面高度、坡度、能見度衰減、GNSS 可用性及數據溯源 `ElevationSource`）；
  - 嚴格落實 `AC-030` 瓦片缺失顯式告警：未掛載高精瓦片時返回 `ElevationSource::FallbackContour { missing_tile: DemTileKey }` 並穿透至 `LosResult::first_missing_tile`，絕不靜默吞沒缺失狀態；
  - 內置 3D ECEF 直線弦參考射線步進器 `raymarch_los_reference`（天然精確捕獲地球曲率地平線遮擋，並正確區分大氣/水面視距與潛艇水下聲吶通路——水下雙端僅受海底山脊或出水阻擋；同時作為後續 `1.1c.3` 四叉樹加速算法的真值對拍基準）與確定性山脈/海溝測試後端 `AnalyticalRidgeEnv`。
- **`src/dem.rs`（步驟 `1.1c.2`：緊湊分塊地形 `.ourdem` v1 編解碼、SHA-256 校驗與 LRU 緩存池）**：
  - 72 字節固定小端頭 + `i16` 自適應線性量化高程（`30 m` 格網 `1° × 1°` 瓦片僅約 `24.7 MB`，區域起伏精度達厘米級）+ 可選 1-bit 水體掩碼（精確區分吐魯番 `-154 m` 乾旱盆地與近海海溝/高原湖泊）；
  - **Fail-Fast 完整性保護**：內嵌覆蓋頭部元數據與載荷的 SHA-256，並支持外部期望雜湊雙重校驗；任何 1-bit 篡改、截斷或非法標誌立即返回 `SpatialError::DemChecksumMismatch / InvalidDemTile`；
  - `DemTileStore`：嚴格按字節配額（`max_quota_bytes`）執行確定性 LRU 淘汰與本地目錄按需加載，熱路徑 `query_env(&self)` 保持純內存雙線性高程 + 解析坡度同步採樣（預計算格網跨度常數，並強制校驗 `water_mask` 尾部未用填充位為 `0`）。
- **`src/los.rs`（步驟 `1.1c.3`：分層最大最小高度金字塔 Min-Max Quadtree 通視加速）**：
  - 瓦片載入時構建緊湊 `i16` `(min_q, max_q)` 多級金字塔（`MinMaxPyramid`），任意地理矩形範圍內的最大/最小地形海拔可在 **`O(1)`（最多讀取 4 個金字塔節點）** 內查出；
  - `query_los_quadtree`：計入 3D 直線弦在地球曲率下的拋物線下垂保守上界 `curvature_sag_bound_m` 與大圓緯度弓形外擴界，採用固定 64 層棧上左優先 DFS 二分（零堆分配）+ 單瓦片棧緩存（消除同瓦片細分時的重複 `BTreeMap` 查找）+ 硬件 `ilog2` 無循環層級選擇，大步跳過安全平原與開闊海面，命中遮擋時立即剪除右側全部待測區間並精確收斂至首座阻擋山脊入口。
- **`step_kinematics_with_env`（步驟 `1.1c.4`：Stage 4 運動學與地形貼地/防穿山原子耦合）**：
  - 一次性原子完成 6-DOF 二階運動積分、`query_env` 雙線性採樣與各機動域海拔鉗制（地面車貼坡爬升、潛航器限於海床與海面之間、俯衝飛機觸地消除向下法向速度分量；非全局地下子空間 `SpaceZoneId != GLOBAL` 自動豁免地表夾逼），並原樣向上返回瓦片缺失顯式告警。
- **`src/coverage.rs`（步驟 `1.3c.1`：`CoverageMerge` 多邊形布爾聯集）**：
  - 將同組別重疊圓、扇區與防空最小射程圓環投影至質心局部 `LocalEnuFrame` 切平面，經 `i_overlay` 求精確布爾聯集、過濾退化微面積碎片並還原為 3D `EcefPos` 外輪廓環（`outer_rings`）與盲區孔洞環（`hole_rings`），在 `tests/coverage_union.rs` 通過 100 重疊圓無自相交與環形孔洞驗收。

## 驗證與 Criterion 實測基準（Apple Silicon 單核）

```bash
cargo test -p our-spatial
cargo test --release -p our-spatial
cargo bench -p our-spatial
cargo clippy --workspace --all-targets -- -D warnings
```

- **正確性與確定性**：全倉 34 項單元/集成/`proptest` 隨機猴子壓測（Debug & Release）全綠；全球往返誤差 `< 0.1 mm`，250 組隨機跨瓦片山海射線與 `2m–25m` 逐點參考真值 100% 一致，SHA-256 黃金位雜湊零漂移。
- **節點 `1.1b` 實測性能（[benches/spatial_100k.rs](benches/spatial_100k.rs)，10 萬混合多尺度動態單位）**：
  - **10 萬點每步位移更新 + BVH 全量重建 + `50 km` 球域查詢**：**`1.693 ms`**（滿足 `< 2.0 ms` 出口硬指標）；
  - **純球域查詢耗時（在 10 萬單位索引上）**：`5 km` 戰術查詢 **`1.39 µs`**（~71 萬次/秒）、`50 km` 戰役查詢 **`104.9 µs`**、`500 km` 戰略預警查詢 **`676.0 µs`**；
  - **1 萬活躍單位完整 6-DOF 二階運動學步進（`step_kinematics`）**：**`3.95 ms / tick`**（約 `0.395 µs / 單位`）。
- **節點 `1.1c` 實測性能（[benches/dem_los_30m.rs](benches/dem_los_30m.rs)，真實 `30 m` 精度 `3601 × 3601` 格點 `1° × 1°` 山海瓦片包）**：
  - **地形通視遮擋查詢吞吐（`query_los_quadtree`）**：10,000 次混合遠近/跨界射線總耗時 **`51.11 ms`**（單次僅 **`5.11 µs`**），單核吞吐達 **`~195,675 次 / 秒`**（為 `10,000 次/秒` 基準的 **19.5 倍**；在 `20 Hz` 單步 `50 ms` 預算中跑 `500` 次通視僅耗時 **`2.55 ms`**）；
  - **1 萬活躍地面/空中單位 6-DOF 運動積分 + `30 m` 地形雙線性採樣坡度與貼地約束（`step_kinematics_with_env`）**：**`8.13 ms / tick`**（約 `0.81 µs / 單位`）。

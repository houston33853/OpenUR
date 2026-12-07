# OUR 整體分期演進路線與可驗證交付標準（Roadmap）

本路線圖嚴格基於已審定的 [REQUIREMENTS.md](../design/REQUIREMENTS.md)、[ARCHITECTURE.md](ARCHITECTURE.md)、[DOMAIN_AND_DATA_MODEL.md](DOMAIN_AND_DATA_MODEL.md) 與 [DYNAMIC_ARCHITECTURE.md](DYNAMIC_ARCHITECTURE.md) 制定。

> **劃分鐵律**：
> 1. **不允許沒有驗收標準的任務**：每一「期（Edition）」、每一個「階段（Stage）」及細分「子階段（Sub-stage）」均以**可執行、可自動化測試或實測的明確出口目標（Exit Criteria）**為劃分依據；
> 2. **單一邏輯鏈路推進**：開發期拒絕臨時降級拼湊，每個子階段完成後必須通過對應測試基準方可進入下一階段。

---

## 總覽結構（三大期 × 階段分層）

```mermaid
flowchart LR
    E1["第一期：確定性權威內核與單機/聯網雙端沙盤底座"] --> E2["第二期：行星級 3D 地球、Filament 視口與聲學/沙箱深化"]
    E2 --> E3["第三期：OpenXR 沉浸協同、時空動態環境與創作生態"]
```

---

## 第一期：確定性權威內核、聯網房間與可玩 2D 態勢沙盤

**本期總目標與終驗標準**：
交付可獨立編譯運行的無頭推演引擎（`our-server`）、跨進程 `proto/` 契約與開發期 2D 調試視口（`our-debug-2d`）；在單機與跨機聯網環境下完整跑通**多域空間運動、四類控制主體動態接管與斷鏈降級、多通道作用/彈道/AOE 結算、分層訂閱與權限過濾、全 Host 暫停/快進、實時滾動回看 Fork 以及外部異步 Python AI 接入**，並拿到全鏈路實測性能與確定性報告。

### 階段 1.1：空間數學基元、運動包線與權威環境/通視驗證
- **子階段 1.1a：Rust Workspace 初始化與 `our-spatial` 確定性坐標基元**
  - *交付物*：根目錄 `Cargo.toml` 與 `crates/` 骨架、純軟 `libm` 閉式 `LLA <-> ECEF (f64) <-> LocalENU (f32)`、`SpaceZoneId`、`BoundingSphereECEF`、以及 `f64` 規範化位雜湊工具（禁用 FMA 收縮）。
  - *驗收標準（Exit Criteria）*：覆蓋兩極（$\pm 90^\circ$）、跨 $\pm 180^\circ$ 經線、海底負高程（`-11 km`）至 `36,000 km` 地球同步軌道 `proptest` 隨機集往返誤差 `< 1 mm`；macOS `arm64` 與 Linux `x86_64` 黃金向量 `f64` 位雜湊（`to_bits()`）100% 相同。
- **子階段 1.1b：`our-spatial` 3D 動態空間索引與運動學包線積分**
  - *交付物*：3D ECEF 動態空間索引（支持球域/視錐半徑查詢）、二階運動學包線積分（`KinematicsComponent` + `KinematicEnvelope` 跨多機動域約束）。
  - *驗收標準（Exit Criteria）*：Criterion 基準測試實測 10 萬動態隨機運動點每步更新與球域半徑查詢耗時 `< 2 ms`；極區與跨日界線高速機動積分無數值奇點與速度超包線漂移。
- **子階段 1.1c：權威環境抽象 `EnvProvider` 與 DEM/LOS 射線基準**
  - *交付物*：`query_env(ecef, time)` 抽象介面（含確定性解析地形測試後端）、按需下載/緩存的緊湊分塊高程/海深柵格讀取器（`.ourdem` 分塊格式）及分層 Min-Max 四叉樹 LOS 射線遮擋原型。
  - *驗收標準（Exit Criteria）*：在區域 `30 m` 精度地形樣本包下實測貼地約束與 `10,000` 次/秒地形通視遮擋查詢耗時滿足單步預算；缺失高程瓦片時觸發預設輪廓兜底並輸出顯式告警事件。

### 階段 1.2：組件化三層開放建模體系與確定性權威內核
- **子階段 1.2a：`our-schema` 組件化開放目錄與內容尋址校驗器**
  - *交付物*：基於組件組合思維的 Schema 解析器（`EntityTemplate::ComponentBundle` 組合可枚舉 Layer 0 原子組件、`EffectChannelId` 字典、`OrgNode`、`ProtectedStatus`、`ProvenanceKind`）及 CLI 校驗器。
  - *驗收標準（Exit Criteria）*：缺欄位、非法組件組合、循環組織引用或 SHA-256 不符時 CLI 100% Fail-Fast 報錯；同進程載入同一模板 `v1`/`v2` 互不覆蓋（驗證 `AC-033`）。
- **子階段 1.2b：`our-sim-kernel` 確定性內核骨架、快照與 `state_hash`**
  - *交付物*：基於 `hecs` 的單寫者 8 階段流水線骨架、強制按 `EntityId` 升序的確定性系統調度、基礎運動與姿態積分、`FactEvent` 錄製、`WorldSnapshot` 序列化與規範化 `state_hash`。
  - *驗收標準（Exit Criteria）*：`1x` 與 `60x` 快進下相同輸入跑出每一步 `state_hash` 100% 一致；第 `K` 步導出快照恢復並續跑至 `K+M` 步，狀態雜湊與連續運行 100% 一致。
- **子階段 1.2c：`ControlSlot` 動態接管、多跳通信中繼與 PNT 漂移**
  - *交付物*：`ControlSlot` 四類控制主體與斷鏈降級狀態機（鎖定租約 + `ScriptedBot` 兜底）、物理通信承載（`CommsNode`）與多跳中繼連通圖、GNSS 拒止慣導漂移模型。
  - *驗收標準（Exit Criteria）*：山體遮擋下經高空中繼維持 `HumanRemote` 租約；中繼受 `EM_JAMMING` 壓制失聯後毫秒級無跳變交還 `OnboardAI` 且歷史遙控包不覆寫現狀；斷鏈後無地形匹配載具按模型累積 `gnss_drift_error_m`。
- **子階段 1.2d：感知 `TrackTable`、多通道作用、任務動詞與母子載機**
  - *交付物*：多模態感測（含 `SensorDomain::Acoustic`）與 per-faction 防洩漏 `TrackTable`、多通道作用/彈道/AOE 結算（8 類基礎通道 + `SubsystemMask`）、`PostureComponent`（`Stealth/Deploying`）與壓制值、`MissionTaskCmd`（`TaskVerb`）、偵打交接與 `CarrierBay` 母子釋放回收。
  - *驗收標準（Exit Criteria）*：`Stealth` 確切壓低被探測距離、`Deploying` 展開期阻塞作用器觸發、母艦釋放與回收子機身份連續無誤；單一事實源對拍測試驗證高層聚合統計與底層實體遍歷 100% 恆等；輸出單核 `1,000 / 5,000 / 10,000` 活躍實體實測性能曲線。

### 階段 1.3：`proto/` 線協議、QUIC 房間網路與可玩 2D 沙盤閉環
- **子階段 1.3a：`proto/` 跨語言黃金字節測試與 `our-session-net` QUIC 基礎房**
  - *交付物*：完成 [our_protocol.proto](../../proto/our_protocol.proto) 與 56B `StateFrame` 編解碼器（含獨立 C++20/Python/Rust 黃金對拍測試）、`our-server`（QUIC 雙通道、單機自動拉起與專屬房）、`server.toml` Fail-Fast 配置與遙測。
  - *驗收標準（Exit Criteria）*：Rust / C++20 / Python 三語言 `StateFrame` 與 Protobuf 信封黃金字節樣本零差異通過；單機自動拉起與雙端直連握手成功。
- **子階段 1.3b：權限裁剪、防洩漏投影、槽位鎖與網損重連壓測**
  - *交付物*：8 類正交權限、`SyncTier` 四層過濾（`TrackTable` ID 隔離 + 「四種看不見」誤差橢圓）、`ControlSlot` 並發搶佔互斥鎖與 `Snapshot Resync` 背壓保護。
  - *驗收標準（Exit Criteria）*：滲透測試斷言未授權陣營下行流量**零洩漏**目標真實 `EntityId` 與 `Actual` 座標（驗證 `AC-027`）；1 Host + 16 Guest 注入 `5%` 丟包、`80 ms` 抖動與強殺重連壓測下，槽位搶佔零衝突、全節點 `FactEvent` 100% 一致（驗證 `AC-010`, `AC-020`, `AC-026`）。
- **子階段 1.3c：`CoverageMerge` 與 `our-debug-2d` 可玩 2D 態勢沙盤** *(已完成驗收)*
  - *交付物*：重疊覆蓋範圍 `PolygonBooleanUnion` 合併計算 + 純 Rust `egui` 2D 態勢調試客戶端（四戰爭層級操作語義、組合軍標、範圍合併、「警報→下鑽→接管→返回」閉環、只讀凍結、暫停/快進滑桿、導演干預、跨語言 `zh-TW`/`en-US` 雙語包與零侵入產品化想定部署 `scenarios/joint_sandbox_demo.toml`）。
  - *驗收標準（Exit Criteria）*：100 個重疊半徑圓合併多邊形無自相交破面；開發者可直接在 2D 沙盤上完成一場「無人集群偵察 + 電磁斷鏈接管 + 多通道作戰 + 導演干預」完整試玩閉環（全倉 Debug/Release 共 228 項測試 100% 通過）。

### 階段 1.4：實時滾動回看 Fork 與異步外部策略 SDK *(當前待進入階段)*
- **子階段 1.4a：`RollingReplayBuffer` 實時滾動回看與時間旅行 `Fork`**
  - *前置收口項*：將全部 `DirectorInterventionCmd` 統一收斂進 `Stage 1` 確定性 `KernelCommand` 輸入隊列並補齊帶 `reason` 的導演審計 `FactEvent`，確保輸入流重演 100% 完整。
  - *交付物*：`our-replay-sdk` 實時滾動歷史緩衝、多客戶端獨立 `ReplayTime` 拖拽與檢查點 `Fork` 隔離新房間。
  - *驗收標準（Exit Criteria）*：在線房間持續推進時，高層分析端開啟 `16x` 獨立 `ReplayTime` 反復拖拽回看並 Fork 出隔離新會話，原房間 `state_hash` 與步頻零波動（驗證 `AC-023`, `AC-024`）。
- **子階段 1.4b：異步外部策略 Agent SDK（Python / Rust）**
  - *交付物*：支持 `OnboardAI` 與 `SimulatedOperatorAI` 雙接入模式的異步 Agent SDK（`< 50` 行範例代碼，物理隔離嚴禁 MAVLink）。
  - *驗收標準（Exit Criteria）*：故意讓外部 Python 策略阻塞 `2 秒` 或異常崩潰，房間時鐘與其他單位零卡頓，受控單位自動交由端側 AI 兜底。

---

## 第二期：行星級 3D 地球、`Google Filament` 視口與聲學/沙箱深化

**本期總目標與終驗標準**：
交付獨立的跨平台 C++20 3D 表現客戶端 `our-viewport`（接入第一期 `our-server`），實現真實比例地球至單體外置攝像頭的高品質 PBR 光影連續體驗、`A0–A5` 單體資產惰性流送、雙軌聲音模擬（表現層空間音頻 LOD + 內核聲學/水聲感知）以及確定性 `wasmtime` 規則沙箱。

### 階段 2.1：`Cesium Native + Google Filament` 橋接原型與行星地球底座
- **子階段 2.1a：最小渲染橋接基準驗證**
  - *交付物*：`viewport/` C++20 + CMake 骨架、`Cesium Native -> Google Filament` 薄層瓦片網格/紋理適配橋、原生 Apple Metal / Linux Vulkan 初始化與 `Dear ImGui` 疊加。
  - *驗收標準*：在 Apple Silicon 實機以 `60+ FPS` 流暢流送全球 `3D Tiles 1.1` 地形與影像，並實測萬級實例化幾何體 + CSM 級聯陰影與質量預設（Low/Medium/High/Ultra）切換耗時。
- **子階段 2.1b：雙精度 `Floating Origin ENU` 與 `M5` 單體資產惰性流送**
  - *交付物*：CPU `f64` 相機減算浮點原點管線、`M5` HTTP Range 異步拉取器、`KTX2/glTF 2.0` 工作線程解壓、固定配額磁碟 LRU 快取、`AbortToken` 取消與 `A0–A5` 狀態機。
  - *驗收標準*：限速網路 + 隨機缺失 50% 模型跨洲高頻跳轉 30 分鐘測試中，主線程零卡頓、快取不超配額、缺失資產穩定降級 `A0/A1` 並提示（驗證 `AC-001`, `AC-002`, `AC-025`, `AC-030`）；地面 `1 m` 目標邊緣鏡頭無頂點抖動。

### 階段 2.2：3D 戰場表現層「表演」、組合軍標與外置攝像頭接管
- **交付物**：五種顯示模式（`Realistic / Miniature / Symbolic / Hybrid / Abstract`）連續語義縮放、組合式 `SymbolSpec` 3D/HUD 渲染、`TacticalGraphic`（含合併火力/感知多邊形與抽象彈道/著彈區）、可配置空間圖層、機身外置多視角攝像頭切換與純表演幀間插值平滑。
- **驗收標準**：PC 多人同房內一人於 `L_Strategic` 全局指揮組織編隊、另一人切入前線無人機 `External Camera Mount` 進行 FP/TP 高光影遙控接管並釋放交還（驗證 `AC-003`, `AC-008`, `AC-014`, `AC-016`, `AC-028`）；任意修改或斷開客戶端表現計算，服務端 `state_hash` 零變化。

### 階段 2.3：雙軌聲音模擬（空間音頻表現 LOD × 內核聲學/水聲感知）
- **交付物**：
  1. 表現層 3D 空間音頻系統（距離衰減、多普勒頻移、外置攝像頭現場音與 `Audio LOD`：僅 `L0–L2` 與 `<= 2x` 倍速播放寫實音效，高層與高倍速自動抽象靜音）；
  2. 內核層聲學感知模態（`SensorDomain::Acoustic` + `AcousticSignature`，支撐水下聲吶與反無人機聲紋陣列）。
- **驗收標準**：`16x` 快進與軌道視角下零爆音與音頻通道過載；水下潛航器/高噪音無人機開啟靜音低速巡航時，被動聲學傳感器探測半徑按物理衰減模型顯著收縮並產出對應 `Observed` 誤差橢圓。

### 階段 2.4：`wasmtime` 確定性規則沙箱與 3D 自由視角復盤
- **交付物**：內核 `Layer 1b` `wasmtime` 沙箱宿主（Fuel 計步限制與記憶體隔離）、3D 視口對接 `RollingReplayBuffer` 實現戰役中實時滾動 3D 自由視角回看與歷史錄像離線 3D 復盤（驗證 `AC-022`）。
- **驗收標準**：惡意死循環 `.wasm` 策略於單步 Fuel 耗盡即被安全終止且不影響房間運行；同一 `.wasm` 策略在雙端回放與分叉中輸出 100% 確定性一致。

---

## 第三期：沉浸 XR、時空動態環境與開放創作生態

**本期總目標與終驗標準**：
在穩固的雙進程 C/S 與 3D 視口底座上，向 OPMSP 完整平台願景收口，交付沉浸式 VR 協同、動態分區自然環境及社區可視化創作/大屏能力。

### 階段 3.1：OpenXR 沉浸式立體沙盤與跨端協同
- **交付物**：為 `viewport/` 接入 `OpenXR`（立體沙盤微縮/真實比例切換、外置攝像頭環視現場體驗、空間指針標註、PC 與 VR 用戶同房協同）。
- **驗收標準**：PC 用戶與 VR 用戶在同一個 `our-server` 房間內共享實時態勢並互見標註；VR 幀率與跨尺度鏡頭舒適過渡達標（驗證 `AC-009`, `AC-011`, `AC-031`）。

### 階段 3.2：分區時空環境後端與空間深度擴展
- **交付物**：替換 `query_env()` 後端以接入分區動態天氣網格（多區域同時獨立氣象狀態、影響光電能見度）、4D 海洋環境參數（洋流/溫躍層影響水聲與水下運動），以及按需增量的「地下隧道裁剪遮罩 + `SpaceZoneId` 地下子場景」。
- **驗收標準**：同一全球會話內東亞暴雨區與中東晴空區同時生效並正確差異化衰減光電探測距離；地下子空間內實體不再被地表高程錯誤夾逼（驗證 `AC-006`, `AC-007`, `AC-018`）。

### 階段 3.3：社區創作工作台、多屏展示與生態工具鏈
- **交付物**：基於 `M2` 開放 Schema 的可視化模板/組織/想定創作面板（含 AI 生成 `.glb` 資產自動規範化與攝像頭掛點標定 CLI/UI）、多視窗/大屏同步展示模式（`Multi-view`）（驗證 `AC-015`, `AC-019`, `AC-032`）。
- **驗收標準**：非編程人員可在不修改任何 Rust/C++ 源碼下完成「導入 `.glb` → 配置三層屬性與多通道作用 → 定義編制與軍標 → 生成完整想定並開房運行」全鏈路。

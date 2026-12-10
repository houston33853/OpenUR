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

### 階段 1.4：實時滾動回看 Fork 與異步外部策略 SDK *(當前推進階段)*
- **子階段 1.4a：`RollingReplayBuffer` 實時滾動回看與時間旅行 `Fork`（分四小步紮實推進）** *(已完成驗收)*
  - **1.4a.0：導演干預 `Stage 1` 確定性收斂與審計潔淨底座** *(已完成驗收)*
    - *交付物*：將全部運行期 `DirectorInterventionCmd`（`spawn_entity`、`despawn_entity`、`set_entity_jamming`、`set_subsystem_damage`、`set_gnss_denial_zone`、`clear_gnss_denial_zone`）統一收斂進 `our-sim-kernel` `Stage 1` `KernelCommand` 隊列，暴露 `TickReport.committed_inputs`，補齊攜帶 `reason` 的 `director_audit` `FactEvent` 與防洩漏過濾（僅 `DIRECTING` 席位可見），並保留 `tick == 0` 開房暫停預部署兼容入口。
    - *驗收標準（Exit Criteria）*：QUIC 在線會話下 6 類導演干預全數經 `Stage 1` 生效且對非導演陣營零洩漏真實 `EntityId`（`AC-027`, `AC-029`）；從任意前置 `WorldSnapshot(K)` 重放混合玩家與導演干預的 `committed_inputs(K+1..=K+M)`，每一步 `state_hash` 與 `FactEvent` 流 100% 逐位一致。
  - **1.4a.0b：C2 命令下行與態勢反饋上行的物理延遲及斷鏈中斷閉環** *(已完成驗收)*
    - *交付物*：`Stage 2` 單向廣播下行可達性（`downlink_rx_available` / `downlink_one_way_ms` 含干擾 ARQ 重傳膨脹）、內核在途下行命令佇列 `in_flight_c2_commands`（含中途斷鏈 `command_delivery_failed`）、上行遙測在途佇列與最後已知態勢快照 `last_c2_reports`（全數納入 `WorldSnapshot` 與 `state_hash`），以及 `projection.rs` / `our-debug-2d` 對失聯或靜默友軍的座標/戰損凍結、誤差圓擴張與事件屏蔽。
    - *驗收標準（Exit Criteria）*：① 衛通與水聲高延遲鏈路下達 `MissionTask` 嚴格按單程物理拍數延遲送達，信號飛行途中注入強干擾斷鏈則投遞失敗並回報 `command_delivery_failed`；② 地形遮擋或強干擾失聯友軍無法接收穿牆命令，且後方非白方席位停止收到其實時座標、`StateFrame` 與戰損事件，僅顯示凍結之最後已知位置與擴張誤差圓，恢復通聯後立即同步真實狀態；③ 含在途命令與在途遙測之 `WorldSnapshot` 導出還原與重演 100% 逐位一致。
  - **1.4a.1：`our-replay-sdk` 滾動檢查點環形緩衝與無頭時間旅行 `Fork` 內核** *(已完成驗收)*
    - *交付物*：`RollingReplayBuffer`（定間隔 `WorldSnapshot` 環形緩存 + 連續 `committed_inputs` 與 `FactEvent` 滑動窗口）、按任意目標歷史 `tick` 快速重建只讀回放游標與獨立分叉 `SimWorld` 實例。
    - *驗收標準（Exit Criteria）*：萬步連續推演與滾動淘汰壓力下，任意窗口內歷史 `tick` 定位重建後與原時間線 `state_hash` 100% 恆等；從檢查點 `Fork` 出新 `SimWorld` 注入差異指令後，原實例 `state_hash` 零污染。
  - **1.4a.2：QUIC 獨立 `ReplayTime` 調閱、在線 `Fork` 隔離房間與 2D 沙盤聯調** *(已完成驗收)*
    - *交付物*：`our-session-net` 對接 `ReplaySeekReq` / `ReplayStatusAck` 多客戶端獨立 `ReplayTime` 倍速回看流與 `ForkSessionReq` / `ForkSessionAck` 在線 `Fork` 隔離會話孵化，`our-debug-2d` 時間軸回看/章節跳轉/Fork 交互閉環。
    - *驗收標準（Exit Criteria）*：在線房間持續推進時，高層分析端開啟 `16x` 獨立 `ReplayTime` 反復拖拽回看並 `Fork` 出隔離新會話，原房間 `state_hash` 與步頻零波動，且回看流嚴格遵守 `AC-027` 陣營迷霧防洩漏（驗證 `AC-023`, `AC-024`, `AC-027`）。
- **子階段 1.4b：異步外部策略 Agent SDK（Python / Rust，分三小步穩紮穩打推進）** *(已完成驗收)*
  - **1.4b.0：內核與網路層 `OnboardAI` vs `SimulatedOperatorAI` 雙物理/感知邊界隔離與看門狗降級底座** *(已完成驗收)*
    - *交付物*：`our-sim-kernel` 擴展 `ControlSlotRuntime.onboard_ai_lease` 獨立機載綁定（零 C2 遠程鏈路延遲、不受 `LinkState::Lost` / `EMCON_ALPHA` 阻斷、遠程席位接管時熱備退讓、外部機載進程超時或斷連時確定性降級 `OnboardAI -> ScriptedBot`）與單平台本機感測器獨立探測查詢；`our-session-net` 分離 `ClientSessionRole::{HumanRemote, SimulatedOperatorAi, OnboardAi}`，對 `OnboardAi` 嚴格裁剪為「僅本機自身狀態（含慣導漂移感知位置）+ 本機感測器直瞄航跡（隨機房間鹽值不透明 `track_id`，零洩漏敵方真實 `EntityId`）」並攔截跨陣營裸 `EntityId` 盲瞄/護航旁路。
    - *驗收標準（Exit Criteria）*：QUIC 在線會話下，① `SimulatedOperatorAI` 共享陣營 `TrackTable` 並承受遠程斷鏈回退 `OnboardAI`；② `OnboardAI` 看不見本機視距外友軍與遠端航跡，在強干擾 `LinkState::Lost` 下仍以零遠程延遲操控本機並接收本機感測器航跡（原始報文零洩漏敵方真實 `EntityId`）；③ `OnboardAI` 阻塞超時或斷開時，房間時鐘零卡頓，槽位自動降級 `ScriptedBot` 並拒絕過期 `lease_token`。
  - **1.4b.1：Rust 異步外部策略 SDK（`crates/our-agent-sdk` / `M7b`）** *(已完成驗收)*
    - *交付物*：非阻塞 QUIC 雙通道 Rust Agent SDK（同構支援 `AgentRole::OnboardAi` 與 `AgentRole::SimulatedOperatorAi`、策略迴圈耦合活性心跳、最新態勢合併快照讀取、`< 50` 行策略範例，物理隔離嚴禁任何 MAVLink / PX4 / ArduPilot 硬體協議代碼）。
    - *驗收標準（Exit Criteria）*：Rust 範例策略分別以 `OnboardAi` 與 `SimulatedOperatorAi` 閉環驅動載具；注入策略故意阻塞 `> 2 秒` 與會話強斷故障，服務端步頻零抖動且自動觸發端側兜底。
  - **1.4b.2：Python 異步 QUIC Agent SDK（`sdk/python/`）與第一期全鏈路終驗** *(已完成驗收)*
    - *交付物*：基於 `aioquic` + `protobuf` + `56B StateFrame` 的純異步 Python Agent SDK（`< 50` 行 Python 策略範例）及跨語言子進程故障注入集成測試（`crates/our-agent-sdk/tests/python_sdk_e2e_1_4b2.rs`），彙總第一期全鏈路性能與確定性實測報告。
    - *驗收標準（Exit Criteria）*：外部 Python 策略進程真實接入 `our-server` 閉環控機；故意讓 Python 進程 `time.sleep(2.3)` 阻塞超過 `2 秒` 及 `SIGKILL` 異常崩潰，房間全局時鐘與其他單位零卡頓，受控單位毫秒級自動交由端側 `OnboardAI / ScriptedBot` 兜底。

---

## 第二期：行星級 3D 地球、`Google Filament` 視口與聲學/沙箱深化

**本期總目標與終驗標準**：
交付獨立的跨平台 C++20 3D 表現客戶端 `our-viewport`（接入第一期 `our-server`），實現真實比例地球至單體外置攝像頭的高品質 PBR 光影連續體驗、`A0–A5` 單體資產惰性流送、雙軌聲音模擬（表現層空間音頻 LOD + 內核聲學/水聲感知）以及確定性 `wasmtime` 規則沙箱。

### 階段 2.1：`Cesium Native + Google Filament` 橋接原型與行星地球底座
- **子階段 2.1a：最小渲染橋接基準驗證（分四小步穩紮穩打推進，於 `2.1a.2` 交付首個「3D 真實地球 + PBR 高光影」可視成果，並於 `2.1a.3` 收斂為單一 `RmlUi` 介面體系）** *(已完成驗收)*
  - **2.1a.0：`viewport/` C++20 + CMake 工程骨架、`Google Filament`（Metal/Vulkan）PBR 底座與啟動診斷疊加閉環** *(已完成驗收)*
    - *交付物*：`viewport/CMakeLists.txt`、`viewport/CMakePresets.json`（強制導出 `compile_commands.json` 對接 `clangd`）、SHA-256 釘扎官方 `Google Filament` 預編譯 SDK 與 `matc --platform all` 編譯期 `.mat -> .filamat` 全平台通用材質管線、原生視窗（macOS `SDL2 + CAMetalLayer` / Linux & Windows Vulkan）與無頭離屏渲染雙模式、臨時啟動診斷 HUD，以及 `ctest` 離屏 PBR 像素渲染自檢測試（`viewport/app/tests/headless_pbr_smoke_test.cpp`）。
    - *驗收標準（Exit Criteria）*：CMake 配置與編譯零警告並產出 `compile_commands.json`；`matc` 編譯期自動生成跨後端（Vulkan/Metal/OpenGL）`.filamat`；`our-viewport` 可開啟原生視窗渲染 PBR 高光場景，且 `ctest` 無頭離屏渲染自檢 100% 驗證有效 PBR 著色像素、太陽方位旋轉光照響應與資源乾淨釋放。
  - **2.1a.1：萬級實例化 PBR 幾何體、CSM 級聯陰影與四檔畫質預設（`Low / Medium / High / Ultra`）熱切換基準** *(已完成驗收)*
    - *交付物*：`Filament` GPU 空間分塊硬體實例化（`10,000` 實例按 `Engine::getMaxAutomaticInstances()` 組織為 `169` 個緊緻包圍盒 `InstanceBuffer` 批次，支援動態 `setLocalTransforms` 更新）、太陽方向光 Zhang 實用分割級聯陰影（CSM `1–4` 級聯）、四檔畫質預設（`Low / Medium / High / Ultra`：CSM 級聯數/解析度、抗鋸齒 FXAA/MSAA/TAA、SAO/GTAO、Bloom）運行期無閃退熱切換與自動化基準測試（`viewport/app/tests/instanced_csm_quality_test.cpp`）。
    - *驗收標準（Exit Criteria）*：Apple Silicon（M2 Pro Metal，`1280×800`）實機在 `10,000` 動態 PBR 實例 + CSM 開啟下實測穩態達 **`Low 393.0 FPS` / `Medium 281.5 FPS` / `High 188.3 FPS` / `Ultra 139.8 FPS`**（全面大幅超越 `60+ FPS` 門檻）；四檔畫質運行期連續熱切換零閃退（CPU 切換 `0.001–0.004 ms`，PSO 預熱後首幀 GPU 切換 `5.6–11.3 ms`）。
  - **2.1a.2：`Cesium Native -> Google Filament` 薄層 `3D Tiles 1.1` 異步橋接與行星地球漫遊（首個「3D 真實地球 + PBR 高光影」可視成果）** *(已完成驗收)*
    - *交付物*：符號隔離共享庫 `our_cesium_tiles`（封裝原廠 `Cesium Native v0.67.0` `AsyncSystem` / `CurlAssetAccessor` / `IPrepareRendererResources`，動態符號表白名單僅導出 10 個 `our::viewport::*` 符號，徹底杜絕與 `Filament` 之 `abseil/zstd/draco/webp/openssl` 符號衝突）、工作線程 `SurfaceOrientation` 切線四元數預打包與主線程零幾何迴圈掛載、雙精度 `f64` 圖元質心重定基 + 相機相對座標減算（`world_ecef - eye_ecef`）與動態海拔近遠裁面、WGS84 ENU 軌道↔近地連續相機漫遊控制器、獨立離線 `OGC 3D Tiles 1.1` 多級四叉樹地球資產生成工具 `our-gen-wgs84-tileset`（零測試數據侵入產品運行時代碼，同時支援 `--tileset-url` 與 `--ion-asset` 在線流送）及自動化測試 `viewport/app/tests/cesium_globe_tiles_test.cpp`。
    - *驗收標準（Exit Criteria）*：Apple Silicon（M2 Pro Metal，`1280×800` High 畫質）實機流送多級 `OGC 3D Tiles 1.1` WGS84 地球（軌道 `16,500 km` -> 戰區 `620 km` 四叉樹 SSE 自動細化至 `depth 4`）實測穩態達 **`594.7–626.5 FPS`**（大幅超越 `60+ FPS` 門檻）；晝夜晨昏線光照對比（晝面亮度 `162.8` vs 夜面地球照 `6.4`）、瓦片異步加載與銷毀零洩漏 100% 通過 `ctest`。
  - **2.1a.3：單一 `RmlUi`（`.rml/.rcss` + C++20 `DataModel`）聲明式介面體系收斂與徹底移除 `Dear ImGui`** *(已完成驗收)*
    - *交付物*：CMake `FetchContent` 原廠零補丁接入 `FreeType 2.13.3` + `RmlUi 6.2`（MIT，統一複用上游 `RmlUi_Platform_SDL.cpp` 並在事件適配層補償 SDL2 Retina HiDPI 座標與 `dp` 密度比）、跨平台材質 `ui_rmlui.mat -> ui_rmlui.filamat`、`RmlUiFilamentBridge`（預乘 RGBA8 字型/紋理上傳、3 幀延遲 GPU 緩衝銷毀防競爭、GPU `clipRect` 裁剪、系統漢字/ASCII 自動字型探測、`.tga` 解碼）、聲明式引擎診斷面板 [diagnostics.rml](../../viewport/app/ui/diagnostics.rml) / [diagnostics.rcss](../../viewport/app/ui/diagnostics.rcss) + C++ `DiagnosticsModelController` 雙向響應綁定，以及從 `viewport/` **100% 徹底刪除 `Dear ImGui`**（零源碼與零依賴殘留）。
    - *驗收標準（Exit Criteria）*：`viewport/` 源碼與構建腳本零 `imgui` 代碼與依賴殘留；`ctest`（`headless_pbr_smoke_test`、`instanced_csm_quality_test`、`cesium_globe_tiles_test`）在 `debug` 與 `release` 雙預設 100% 通過，驗證 `.rml/.rcss` 漢字/ASCII 排版渲染、`DataModel` 響應式刷新（`2,002` 像素響應）、`overflow: hidden` 零溢流（`clipped_bleed = 0`）與非 UI 區域 3D 幀緩衝位級零污染（`untouched_3d_corner = 0`）。
- **子階段 2.1b：`our-viewport` 雙通道 QUIC 接入、`f64` Floating Origin 動態實體與 `M5` 單體資產惰性流送（分四小步穩紮穩打推進）** *(當前推進階段)*
  - **2.1b.0：符號隔離 `our_quic_net` 雙通道客戶端、`ServerWelcome.template_catalog` 與單機自動拉起閉環** *(已完成驗收)*
    - *交付物*：`our_quic_net`（`SHARED` 隔離 `ngtcp2 + ngtcp2_crypto_ossl + OpenSSL 3 + Protobuf`，跨 `.dylib` 邊界統一 `noexcept` + [abi_status.hpp](../../viewport/app/src/abi_status.hpp) 遵循 `FIL-03` 隔離）、`EmbeddedServerProcess` 自動拉起 `our-server --local-mode` 並強制 SHA-256 指紋釘扎（或遠端 CA PEM 驗簽）、`ServerWelcome` 統一攜帶 `initial_camera` 與 `template_catalog`（`TemplatePresentationMeta`），以及 `quic_dual_channel_bridge_test` 與三語言黃金字節測試。
    - *驗收標準（Exit Criteria）*：`nm -gU` 驗證零第三方符號外洩；`quic_dual_channel_bridge_test` 真實拉起 `our-server` 完成 TLS 釘扎握手（篡改 1 bit 指紋 100% Fail-Fast 拒絕）、收齊可靠流 `ObservedSnapshotBatch / FactEventBatch / TacticalGraphicBatch` 與不可靠 `56B StateFrame` Datagram、雙向 `SetTimeScaleCmd / AcquireLeaseReq` 往返成功且退出零子進程殘留；`ctest` 全 4 項測試在 `debug / release` 雙預設 100% 通過。
  - **2.1b.1：表現層四頻時鐘解耦狀態庫（`ViewportSessionState`）與 `CPU f64 Floating Origin` 動態實體渲染層**
    - *交付物*：`ViewportSessionState`（嚴格分離 `RealTime / SimulationTime / PresentationTime / ReplayTime`、`EntityKey { is_track, id }` 防己敵 ID 碰撞、`120+ Hz` 有界航位平滑插值 + `slerp`、本地只讀凍幀而不阻斷後台 `C_NET` 收包、UI 遙測 `10–15 Hz` 節流）、`DynamicEntityLayer`（掛載至 `PlanetaryGlobeScene`，消費 `ServerWelcome.template_catalog` 實例化 `A1` 幾何代理盒與 `Affiliation` 高對比色盤、支援 `SpaceZoneId` 分區與 `f64` 相機相對矩陣減算）。
    - *驗收標準（Exit Criteria）*：自動化 `ctest`（`floating_origin_viewport_test`）實測在地表 `|ECEF| ≈ 6,378,137 m` 處貼近 `1 m` 尺度目標邊緣 `1.5 m` 環繞旋轉時，局部相對座標誤差 `< 0.01 mm` 且離屏像素邊緣連續零頂點抖動；`120+ Hz` 插值幀間位移單調無階躍；凍幀或斷開表現端對服務端 `state_hash` 與步頻影響嚴格為 `0`。
  - **2.1b.2：`M5` 單體資產惰性流送管線（HTTP Range + `LRU` 配額 + `AbortToken` + `A0–A5`）與離線 `.glb` 生成器**
    - *交付物*：獨立離線資產生成工具 `our-gen-unit-assets`（零測試模型侵入產品 `src/`，依 [COMBAT_UNITS_AND_3D_ASSETS.md §4](../design/COMBAT_UNITS_AND_3D_ASSETS.md) 產出帶真實 `SHA-256` 之標準 PBR `.glb / KTX2` 包）、在隔離邊界內實現之 `HTTP Range` 異步拉取器 + 單飛去重、`AbortToken` 取消風暴防護、`DiskAssetLruCache`（物理獨立於 `.ourdem`、嚴格配額淘汰與全量 `SHA-256` Fail-Fast 校驗）、工作線程 `glTF 2.0 / KTX2` 解壓與切線預打包，以及顯式 `A0–A5`（含 `DegradedAlert`）狀態機。
    - *驗收標準（Exit Criteria）*：自動化 `ctest`（`m5_asset_stream_lru_chaos_test`）對接測試內建限速 HTTP `Range` 伺服器（隨機注入 `50%` `404/500` 與單比特篡改）：① 高頻跨洲跳轉下離視錐請求 100% 被 `AbortToken` 中止；② 磁碟快取始終 `<= quota_bytes`；③ 缺失/損壞模型 100% 攔截並穩定降級為 `A0/A1` + 觸發 `AC-030` 告警；④ 全程主渲染執行緒無阻塞卡頓與 GPU 洩漏（驗證 `AC-001`, `AC-002`, `AC-025`, `AC-030`）。
  - **2.1b.3：`our-viewport` 單一 `RmlUi` 聯網態勢/流送 HUD 整合、CLI 收口與端到端實機聯調終驗**
    - *交付物*：對齊 [OPERATIONS_AND_CONFIG.md §2](../OPERATIONS_AND_CONFIG.md) 收口 `--local-mode`、`--server-bin`、`--scenario`、`--connect`、`--cert-sha256`、`--ca-pem`、`--asset-base-url`、`--asset-cache-dir`；升級 `RmlUi` 聲明式面板顯示連線健康、權威 `tick / actual_speed`、陣營實體/航跡計數、`A0–A5` 與 `M5` 快取水位、`AC-030` 缺失模型告警及一鍵暫停/倍速/表現凍幀控制。
    - *驗收標準（Exit Criteria）*：單條命令 `our-viewport --local-mode --scenario scenarios/joint_sandbox_demo.toml` 實機跑通 3D WGS84 地球 + `our-server` 動態無人機編隊 + `M5` 模型升級 + `RmlUi` HUD 倍速/凍幀聯動；離屏 E2E `ctest` 驗證斷線告警、雙端一致與退出零子進程/GPU 洩漏。

### 階段 2.2：多域戰鬥單位體系、`WRA` 條令、3D 戰場「表演」與外置攝像頭接管
本階段依 [COMBAT_UNITS_AND_3D_ASSETS.md](../design/COMBAT_UNITS_AND_3D_ASSETS.md) 將底層 ECS 原語落實為完整可玩的多域作戰裝備體系與 3D 表現閉環：
- **子階段 2.2a：官方多域開放裝備目錄（`catalogs/open_reference_v1/`）、`WRA` 條令與多域聯合想定**
  - *交付物*：基於 `M2` 三層組件補全覆蓋 **空/地/海面/水下/太空/IHL 民用** 的 16+ 類參考戰鬥與保障單位模板（含無人母艦 `CarrierBay`、聲吶浮標/UUV、FPV 巡飛彈蜂群、電磁誘餌機、機動 C2 指揮站、搶修補給無人車）；在 `our-schema` 與 `our-sim-kernel` 實作 `BehaviorSpec.wra_rules`（武器釋放授權矩陣：`ROE` × 目標域 × 最低置信度 × 最大射程比例 × 齊射上限）；交付多域聯合推演想定 `scenarios/joint_multi_domain_ops.toml`。
  - *驗收標準（Exit Criteria）*：`our-schema-check` 與 `our-sim-kernel` 測試驗證：① 廉價誘餌機無法誘發高價值防空系統越過 `WRA` 閾值浪費攔截彈；② 無人母艦可正常釋放與回收 `Air/Surface/Subsurface` 子單元；③ 全 16+ 類單位在 `WorldSnapshot` 與多域聯演下 `state_hash` 100% 確定性一致。
- **子階段 2.2b：多域 3D `.glb / KTX2` 參考資產包、純表演活動節點與五模式語義縮放**
  - *交付物*：擴展 `our-gen-unit-assets` 產出覆蓋 `catalogs/open_reference_v1/` 的 PBR `.glb / KTX2` 模型（嚴守 `glTF <-> FLU` 變換與 `rotor_* / turret_yaw / gun_pitch / gimbal_*` 節點規範）；在 `our-viewport` 實作五種顯示模式（`Realistic / Miniature / Symbolic / Hybrid / Abstract`）連續語義縮放、統一 `function_code`（`our_app6_v1`）組合軍標與 `TacticalGraphic`（合併火力/感知多邊形、抽象彈道與著彈區誤差橢圓）及可配置空間圖層。
  - *驗收標準（Exit Criteria）*：自動化 `ctest` 驗證 `A1 -> A5` 模型包圍盒偏差 `<= ±10%`、純表演活動節點驅動對服務端 `state_hash` 影響為 `0`、雙端（`our-debug-2d` 與 `our-viewport`）對同一 `function_code` 渲染零歧義。
- **子階段 2.2c：完整戰術指管上行、外置攝像頭（`CameraMount`）切換與多人異視角遙控接管終驗**
  - *交付物*：`our_quic_net` 補齊 `MissionTaskCmd`、`DesignateTargetCmd`、`EmbarkControlCmd`、`SetEmconLevelCmd`、`SetPostureCmd`、`TriggerEffectorCmd` 完整戰術指令面；`our-viewport` 實現機身外置多視角 `CameraMount`（`offset_body_flu_m`）切換、`ControlSlot` 遙控接管/釋放交還與跨平台純表演幀間平滑。
  - *驗收標準（Exit Criteria）*：PC 多人同房內一人於 `L_Strategic` 全局指揮組織編隊（含母艦出艙與偵打交接）、另一人切入前線無人機 `External Camera Mount` 進行 FP/TP 高光影遙控接管並釋放交還（驗證 `AC-003`, `AC-008`, `AC-014`, `AC-016`, `AC-028`）；任意修改或斷開客戶端表現計算，服務端 `state_hash` 零變化。

### 階段 2.3：雙軌聲音模擬（空間音頻表現 LOD × 內核聲學/水聲感知）
- **交付物**：
  1. 表現層 3D 空間音頻系統（距離衰減、多普勒頻移、外置攝像頭現場音與 `Audio LOD`：僅 `L0–L2` 與 `<= 2x` 倍速播放寫實音效，高層與高倍速自動抽象靜音）；
  2. 內核層聲學感知模態（`SensorDomain::Acoustic` + `AcousticSignature`，支撐水下聲吶與反無人機聲紋陣列）。
- **驗收標準**：`16x` 快進與軌道視角下零爆音與音頻通道過載；水下潛航器/高噪音無人機開啟靜音低速巡航時，被動聲學傳感器探測半徑按物理衰減模型顯著收縮並產出對應 `Observed` 誤差橢圓。

### 階段 2.4：想定級劇本事件引擎、`wasmtime` 確定性規則沙箱與 3D 自由視角復盤
- **交付物**：聲明式想定劇本事件觸發器（`ScenarioTriggerSpec`：時間/空間越界/戰損/斷鏈條件驅動自動導調與階段評估事件，納入 `WorldSnapshot`）、內核 `Layer 1b` `wasmtime` 沙箱宿主（Fuel 計步限制與記憶體隔離）、3D 視口對接 `RollingReplayBuffer` 實現戰役中實時滾動 3D 自由視角回看與歷史錄像離線 3D 復盤（驗證 `AC-022`）。
- **驗收標準**：想定劇本事件與同一 `.wasm` 策略在 `1x/60x` 快進、雙端回放與分叉中輸出 100% 確定性一致；惡意死循環 `.wasm` 策略於單步 Fuel 耗盡即被安全終止且不影響房間運行。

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

### 階段 3.3：社區創作工作台、多屏展示與潔淨室互通工具鏈
- **交付物**：
  1. 基於 `M2` 開放 Schema 的可視化模板/組織/想定創作面板（含 AI 生成 `.glb` 資產自動規範化與攝像頭掛點標定 CLI/UI）；
  2. 多視窗/大屏同步展示模式（`Multi-view`）（驗證 `AC-015`, `AC-019`, `AC-032`）；
  3. **外部開放格式潔淨室轉換與遙測互通 CLI（`our-scenario-import` / `our-acmi`）**：支援 Tacview `.acmi` 戰術遙測軌跡雙向導入/導出，以及將用戶自有版權之本地開放結構想定連同本地開放裝備映射表單向編譯為 OUR `.toml`（涵蓋初始部署、`TaskVerb` 與 `ScenarioTriggerSpec`，同步輸出零靜默丟失的 `ConversionAuditReport.json` 並強制標註 `ProvenanceKind`；嚴格遵守知識產權紅線，遇到未映射外部專有數據庫 ID 立即 Fail-Fast 攔截，絕不觸碰或捆綁任何第三方商業專有數據庫與官方想定）。
- **驗收標準**：非編程人員可在不修改任何 Rust/C++ 源碼下完成「導入 `.glb` → 配置三層屬性與多通道作用 → 定義編制與軍標 → 生成完整想定並開房運行」全鏈路；`our-scenario-import` 對缺失映射/專有庫引用 100% Fail-Fast 攔截並產出完整 `ConversionAuditReport.json`；`.acmi` 遙測往返與潔淨室轉換產物 100% 通過 `our-schema-check` 靜態校驗。

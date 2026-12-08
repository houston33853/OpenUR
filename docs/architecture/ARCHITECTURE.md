# OUR（Open Unmanned waR）系統架構、框架結構與數據設計基線

本文件基於 [REQUIREMENTS.md](../design/REQUIREMENTS.md) 收斂而成，定義系統邊界、模組依賴 DAG、整體技術選型及核心框架結構。一切開發與開源協作以本文件為唯一架構準則。

> **設計原則**：先夯實整體技術路線、框架結構與數據結構，再依明確可驗收的里程碑推進。
> - **多戰爭層級操作與交互體驗（UX）**：見 [UX_AND_MULTI_ECHELON_OPS.md](../design/UX_AND_MULTI_ECHELON_OPS.md)
> - **多期與階段演進路線（含每階段可驗證出口標準）**：見 [ROADMAP.md](ROADMAP.md)
> - **靜態領域類圖與完整數據結構（唯一權威定義）**：見 [DOMAIN_AND_DATA_MODEL.md](DOMAIN_AND_DATA_MODEL.md)
> - **動態執行流水線、併發拓撲與交互時序**：見 [DYNAMIC_ARCHITECTURE.md](DYNAMIC_ARCHITECTURE.md)
> - **想定編排、演練導調與評估運作規範**：見 [SCENARIO_AND_DIRECTOR_OPS.md](../SCENARIO_AND_DIRECTOR_OPS.md)
> - **戰術教學演示與簡報視覺規範**：見 [BRIEFING_AND_VISUAL_PEDAGOGY.md](../BRIEFING_AND_VISUAL_PEDAGOGY.md)
> - **部署、配置範本與運維觀測規範**：見 [OPERATIONS_AND_CONFIG.md](../OPERATIONS_AND_CONFIG.md)
> - **第三方依賴治理與上游 PR 建議**：見 [UPSTREAM_DEPENDENCIES.md](../UPSTREAM_DEPENDENCIES.md)
> - **決策理由、踩坑教訓與驗證基準**：見 [DESIGN_RATIONALE_AND_VERIFICATION.md](DESIGN_RATIONALE_AND_VERIFICATION.md)
> - **核心專業術語英繁對照字典**：見 [TERMINOLOGY_ZH_TW.md](../design/TERMINOLOGY_ZH_TW.md)

---

## 一、系統總體架構與核心工程邊界

1. **純原生 C/S 雙進程解耦架構**：
   - 單機推演亦由客戶端拉起本地無頭 `our-server` 進程經本地迴環連入，與局域網/公網走**唯一邏輯鏈路**；不使用 Nakama 或外部資料庫。
   - **無頭權威底座（Rust）** 與 **3D 表現視口（C++20）** 分處獨立進程，嚴格通過語言中立線協議（`proto/`）通信，不在同進程內混調重度 Rust 與重度 C++ 對象。
2. **客戶端零世界權威與純「表演」邊界**：
   - Host 無頭內核掌握 100% 物理運動包線、感知、C2 鏈路、裁決與規則運算；客戶端只提交帶 `tick` 語義的 `Command / ControlInput`。
   - 客戶端表現層根據所在觀察層級與當前倍速執行純裝飾性「表演」（插值平滑、姿態與特效動畫、`3D Tiles` 與 `A0–A5` 流送、外置攝像頭畫面、圖層過濾、只讀暫停）。
3. **事件訂閱與同步分層（Coarse-to-Fine Observation & Sync）**：
   - **單一事實源鐵律**：世界模擬真相只存在一套（個體實例為唯一權威事實源），嚴禁宏觀與微觀運行兩套各自獨立的戰鬥結算公式導致狀態漂移。
   - **從粗到細四層訂閱視圖（`SyncTier`）**：服務端按訂閱者的層級與權限對同一權威世界做聚合投影與節流下發：
     1. `L_Strategic`（戰略層）：組織聚合計量、戰區態勢轉移事件、關鍵資源/控制點變更（低頻摘要，支持大規模觀眾與長時推演）；
     2. `L_Operational`（戰役層）：編隊簇狀態、感知/通聯拓撲、跨區機動事件；
     3. `L_Tactical`（戰術層）：視窗/AOI 內個體運動軌跡、交戰/偵察/干擾事實事件；
     4. `L_Unit`（單體現場層）：目標及周邊極小半徑高頻姿態幀、外置攝像頭視角所需局部細節與即時遙控反饋。
4. **時鐘控制、暫停與實時滾動回看機制**：
   - 分離 `RealTime`、`SimulationTime`、`PresentationTime`、`ReplayTime`。
   - `SimulationTime` 在同一因果房間內全球唯一、支持 `0x` 暫停與全域調整 `Nx` 倍速，一律通過提高固定步長 `tick(Δt_fixed)` 執行頻率實現；可維持的最大實時倍速隨當前活躍微觀計算密度自適應收斂（CPU 觸頂時降速但不丟步、不改 `Δt`）。
   - **高層實時滾動歷史緩衝（Live Rolling Replay Buffer）**：`our-server` 持續落盤並快取「關鍵檢查點快照 + 全序 `FactEvent` 流」，授權的營連/師團旅/軍團/軌道級觀察者可隨時在本地開啟獨立 `ReplayTime` 通道對近期多個局部戰場反復高倍速回放、對比與 Fork 推演，完畢後一鍵「Catch-up」切回實時態勢，全程對前線實時因果零干擾。
5. **按需資產流送與雙軌環境**：
   - 放棄「單倉離線包含全球高精資源」的假設；全球基礎低解析度高程與區域高精權威地形瓦片均支持**按需下載、按需載入、本地 LRU 快取**，缺失時強制以 `A0（軍標符號）/ A1（代理幾何盒）` 與低精度輪廓兜底並明確提示。
   - 無頭內核使用獨立緊湊的權威地形網格進行貼地與 LOS 射線計算（通過 `query_env(ecef, time)` 抽象）；視口層使用 `Cesium Native + OGC 3D Tiles 1.1` 渲染，兩者空間對齊但完全解耦。
   - 實體與導航統一使用 **3D ECEF `float64` 座標 + `SpaceZoneId`**，嚴禁 2.5D 高度場假設。
6. **合規與協議隔離**：
   - 嚴禁內置、兼容或橋接 MAVLink / PX4 / ArduPilot 等現實飛控硬體協議；區分 `RealData / FictionalParam / ModelPredicted` 溯源標籤。

---

## 二、模組依賴圖（單向 DAG）

下層模組對上層零感知，任何模組均須具備獨立的自動化測試或 CLI 驗收能力。

```mermaid
flowchart BT
    M1["M1: our-spatial (ECEF/ENU 數學 + 3D 空間索引 + 運動學基元)"]
    M2["M2: our-schema (三層開放領域 Schema + 內容尋址包校驗)"]
    M3["M3: our-sim-kernel (無頭權威內核 + 三層行為/規則引擎 + 槽位調度 + 快照)"]
    M4["M4: our-session-net (C/S 雙通道 + 分層訂閱/AOI + 槽位鎖 + 權限過濾)"]
    M5["M5: our-asset-stream (單體資產按需下載 + LRU 快取 + A0-A5 佔位調度)"]
    M6["M6: our-client-viewport (C++20 3D 地球視口 + 外置攝像頭 + 純表演渲染)"]
    M7A["M7a: our-replay-sdk (有界檢查點環 RollingReplayBuffer + ReplayCursor + 時間旅行 Fork)"]
    M7B["M7b: our-agent-sdk (異步外部策略 Agent SDK / Wasm 沙箱)"]

    M1 --> M2
    M1 --> M3
    M2 --> M3
    M1 --> M7A
    M2 --> M7A
    M3 --> M7A
    M1 --> M4
    M3 --> M4
    M7A --> M4
    M1 --> M5
    M2 --> M5
    M4 --> M6
    M5 --> M6
    M3 --> M7B
    M4 --> M7B
```

---

## 三、核心框架骨架概要（單一事實源索引）

為遵守 DRY 原則並避免與詳細設計文檔發生數據定義漂移，各層結構的完整 UML 類圖、欄位型別與動態時序統一維護於 [DOMAIN_AND_DATA_MODEL.md](DOMAIN_AND_DATA_MODEL.md) 與 [DYNAMIC_ARCHITECTURE.md](DYNAMIC_ARCHITECTURE.md)，本節僅概述四條貫穿全系統的骨架約束：

1. **組件化三層開放能力模型（`Layer 0 / Layer 1 / Layer 2`）**：`hecs` 內核將基礎屬性與原子能力拆分為可窮舉的正交組件（`IdentityComponent`、`TransformECEF`、`KinematicsComponent`、`StructuralIntegrity`、`PostureComponent`、`ResourcePoolSet`、`SensorMount`、`CommsNode`、`EffectorSlot`、`ControlSlot`、`CarrierBayComponent`、`PropertyBag`），上層作戰單位通過 `EntityTemplate::ComponentBundle` 純聲明式組合生成，配合 `wasmtime` / Behavior Graph 承接複雜自主算法（詳見 [DOMAIN_AND_DATA_MODEL.md §3.1–3.2](DOMAIN_AND_DATA_MODEL.md#三靜態領域模型與核心類圖)）。
2. **`ControlSlot` 槽位控制與斷鏈降級**：鎖粒度定義在實體的命名 `ControlSlot` 上，區分 `ScriptedBot`、`OnboardAI`、`SimulatedOperatorAI` 與 `HumanRemote` 四類主體，遠程鏈路中斷時自動吊銷租約並確定性回退至端側 AI（詳見 [DOMAIN_AND_DATA_MODEL.md §3.3](DOMAIN_AND_DATA_MODEL.md#33-組織指揮控制槽位與四類控制主體模型) 與 [DYNAMIC_ARCHITECTURE.md §3.1](DYNAMIC_ARCHITECTURE.md#31-controlslot-四類控制主體切換與斷鏈降級狀態機)）。
3. **分層訂閱投影與參數化軍標**：服務端按 `SubscriptionView`（權限 × `SyncTier` × 焦點視窗）及「四種看不見」模型過濾產生 `ObservedEntity`、合併覆蓋範圍（`CoverageMergePolicy`）與動態組合軍標 `SymbolSpec`（詳見 [DOMAIN_AND_DATA_MODEL.md §3.4](DOMAIN_AND_DATA_MODEL.md#34-訂閱分層資訊不確定性軍標與戰術圖形模型)）。
4. **雙進程無鎖確定性流水線與 `A0–A5` 表現降級**：內核以單寫者 8 階段 `tick` 流水線推進因果真相並寫入 `RollingReplayBuffer`，客戶端純裝飾性消費並嚴格遵守 `A0–A5` 資源佔位狀態機（詳見 [DYNAMIC_ARCHITECTURE.md §1–2](DYNAMIC_ARCHITECTURE.md#一進程與併發執行模型process--threading-topology)）。

---

## 四、整體技術路線、庫選型與跨語言契約

### 4.1 倉庫骨架結構

```text
OpenUR/
├── README.md                 # 專案入口與全倉庫文檔索引
├── docs/                     # 工程規格與設計文檔（不放置 docs/**/README.md）
│   ├── BRIEFING_AND_VISUAL_PEDAGOGY.md
│   ├── OPERATIONS_AND_CONFIG.md
│   ├── SCENARIO_AND_DIRECTOR_OPS.md
│   ├── UPSTREAM_DEPENDENCIES.md
│   ├── design/
│   │   ├── REQUIREMENTS.md
│   │   ├── FUNCTIONAL_MINDMAP.md
│   │   ├── TERMINOLOGY_ZH_TW.md
│   │   ├── UX_AND_MULTI_ECHELON_OPS.md
│   │   └── INFO_WAR_AND_COMMS.md
│   └── architecture/
│       ├── ARCHITECTURE.md
│       ├── DOMAIN_AND_DATA_MODEL.md
│       ├── DYNAMIC_ARCHITECTURE.md
│       ├── ROADMAP.md
│       └── DESIGN_RATIONALE_AND_VERIFICATION.md
├── proto/                    # 跨語言唯一線協議契約（README.md + our_protocol.proto）
├── Cargo.toml                # Rust Workspace（無頭權威內核與網路層）
├── crates/
│   ├── our-spatial/          # M1: 確定性空間數學、3D 索引、運動積分基元
│   ├── our-schema/           # M2: 三層開放 Schema、SHA-256 校驗與資產規範工具
│   ├── our-sim-kernel/       # M3: hecs 混合內核、固定步長時鐘、三層能力與規則系統
│   ├── our-session-net/      # M4: quinn QUIC、our-server 房間、分層訂閱與權限過濾
│   ├── our-replay-sdk/       # M7a: 滾動檢查點環、只讀 ReplayCursor、章節索引與時間旅行 Fork
│   ├── our-agent-sdk/        # M7b: 異步外部策略 Agent SDK（1.4b）與 wasmtime 沙箱
│   └── our-debug-2d/         # 開發期純 Rust egui 2D 態勢調試視口
├── sdk/
│   └── python/               # 跨語言純異步 Python QUIC Agent SDK（aioquic + protobuf + 56B StateFrame）
└── viewport/                 # C++20 + CMake 跨平台 3D 表現視口
    ├── CMakeLists.txt        # FetchContent (Filament/FreeType/RmlUi) + matc 全平台材質編譯
    ├── CMakePresets.json     # debug / release 與 compile_commands.json 導出預設
    ├── cmake/                # bootstrap_cesium_native.sh + 符號隔離 cesium_bridge 子目錄
    ├── tools/                # our-gen-wgs84-tileset（獨立離線 WGS84 3D Tiles 1.1 生成器）
    └── app/                  # M6: materials/ + ui/ (.rml/.rcss) + src/ (Filament/Cesium/RmlUi) + tests/
```

### 4.2 技術選型結論（已拍板與待預研驗證項）

| 系統層 | 選定方案 | 關鍵依據與工程注意點 |
|---|---|---|
| **無頭內核與網路 (`M1–M4, M7`)** | **Rust (Stable)** + `hecs` + `glam` + `libm` + `quinn` + `serde`/`postcard` + `wasmtime` | 零 GC、與 C++ 同級算力、編譯期消除數據競爭、`libm` 保障跨架構（Apple Silicon / x86_64）浮點位級一致；`hecs` 保持顯式控制無黑盒調度。 |
| **跨進程線協議 (`proto/`)** | **混合單一入口契約**：Protobuf 承載控制/事件/元數據 + 定長端序受檢二進位批量載荷承載高頻 `StateFrame` | 兼顧 Protobuf 的多態安全、跨語言易用性與 C `struct` 級的零分配批量吞吐（詳見 [DESIGN_RATIONALE_AND_VERIFICATION.md](DESIGN_RATIONALE_AND_VERIFICATION.md#二關鍵技術權衡與可行性分析)）。 |
| **3D 地球與表現視口 (`M5–M6`)** | **C++20 + `Cesium Native` (`3D Tiles 1.1`) + `Google Filament` (Apache 2.0) + `RmlUi` (MIT)** | **已拍板採用 `Google Filament`**（上層 C++20 平台無關，Linux/Windows/Android 原生 Vulkan、macOS/iOS 原生 Metal，`matc --platform all` 單一 `.mat` 編譯全平台通用 `.filamat`）+ **`RmlUi` 作為唯一統一 UI 系統**（`.rml/.rcss` + C++ `DataModel` 統一承載正式戰術 UI、OpenXR 空間面板與 `F12` 引擎診斷，於 `2.1a.3` 徹底移除啟動期臨時 `Dear ImGui`，杜絕雙 UI 庫並存）；明確淘汰 UE5（EULA 與 GPL-3.0 衝突）、Godot 4（單精度與引擎冗餘）與內嵌瀏覽器（IPC 幀延遲與膨脹）。 |
| **3D 資產與生成標準** | **`glTF 2.0 (`.glb`)` + `KTX2` (BasisU) + `Meshopt`** | 100% 原生對接 `3D Tiles 1.1` 及主流 AI 3D 生成工具鏈；配合內容管線統一尺度、軸向、代理盒與攝像頭掛點規範。 |
| **地形與通視後端 (`M3`)** | **按需拉取分塊權威 DEM/海底網格 + 分層 Min-Max 四叉樹射線加速** | 放棄全球 30m 打包入倉；基礎低精全球輪廓 + 戰區高精度按需緩存，平衡零負擔啟動與低空 LOS 精度。 |

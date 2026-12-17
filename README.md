# Open Unmanned waR (OUR / OpenUR)

Official Site: [ourmetas.org](https://ourmetas.org)

---

## 專案宗旨與反戰宣言

**我們堅決反對一切人類戰爭。**

然而實事求是地看，現階段人類文明尚未能徹底擺脫戰爭這種反人類的衝突形態。面對短期內無法單靠圍堵徹底消除的衝突，正如大禹治水——**「既無法堵截，便唯有疏導」**。

若衝突因種種原因無可避免，我們寧願這種衝突被疏導並降維至無人裝備與機器人之間，甚至完全發生、博弈並消解於數字世界之中。戰爭歸根結底比拼的是國內後勤體系、工程組織能力與戰略計謀，何必讓鮮活的血肉之軀與人命淪為耗材？

**OUR（Open Unmanned waR / OpenUR）** 是一個完全開源的**戰爭模擬沙盤與無人協同推演框架**。我們將其開源於 GitHub，旨在建立一套中立、嚴謹、可擴展的開放式模擬基礎設施，吸引全球開源貢獻者基於本框架共同完善領域模型、指揮控制、態勢感知、無人與有人協同以及戰略博弈推演能力，讓衝突的試錯與博弈留在數字空間。

---

## 快速開始（Quick Start）

```bash
# 1. 靜態校驗開放裝備目錄與作戰想定（Fail-Fast 檢查與 SHA-256 指紋輸出）
cargo run -p our-schema --bin our-schema-check -- --print-hashes \
  crates/our-schema/examples/starter_catalog.toml \
  scenarios/joint_sandbox_demo.toml

# 2. 構建無頭權威服務端並啟動 3D 行星級戰術視口（或 2D 雙語態勢沙盤）
cargo build --release -p our-session-net --bin our-server
cmake -S viewport --preset release && cmake --build viewport/build/release -j
./viewport/build/release/our-viewport --local-mode --scenario scenarios/joint_sandbox_demo.toml
# （或啟動第一期純 Rust 2D 態勢沙盤：cargo run -p our-debug-2d -- --local-mode --scenario scenarios/joint_sandbox_demo.toml）

# 3. 執行全工作區 Rust 與 C++20 無頭離屏自動化驗收測試套件
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
ctest --test-dir viewport/build/release --output-on-failure
```

---

## 文檔與模組索引（Documentation & Module Index）

本倉庫頂層設計與工程規範按領域職責分門別類維護於 `docs/` 下各子目錄，各獨立代碼/數據模組規範維護於其各自根目錄下的 `README.md`：

### 1. 領域策劃、情報戰與多層級交互（`docs/design/`）
- [專案目標與領域需求規格（REQUIREMENTS）](docs/design/REQUIREMENTS.md) — 核心領域需求、ROE/WRA 級聯條令、軍標與覆蓋合併、四類控制主體、時間體系與 `AC-001`–`AC-035` 分級。
- [戰爭模擬沙盤策劃全景腦圖（FUNCTIONAL_MINDMAP）](docs/design/FUNCTIONAL_MINDMAP.md) — 剝離技術實現細節的八大業務策劃支柱腦圖。
- [通信承載、數據鏈與信息戰規範（INFO_WAR_AND_COMMS）](docs/design/INFO_WAR_AND_COMMS.md) — 物理通信承載與邏輯 TDL 三層分離、EMCON、誘餌、PNT 拒止漂移與驗證基準。
- [多戰爭層級操作與 UX 規範（UX_AND_MULTI_ECHELON_OPS）](docs/design/UX_AND_MULTI_ECHELON_OPS.md) — 四級戰爭層級 UX 矩陣、「警報→下鑽→接管→返回」書籤閉環、只讀凍幀、實時 LOS 測距與雙語熱切換。
- [核心專業術語英繁對照字典（TERMINOLOGY_ZH_TW）](docs/design/TERMINOLOGY_ZH_TW.md) — 全系統 70+ 項工程標識、標準繁體中文譯名與物理/架構邊界唯一權威字典。
- [多域戰鬥單位譜系、軍標字典與 3D 資產規範（COMBAT_UNITS_AND_3D_ASSETS）](docs/design/COMBAT_UNITS_AND_3D_ASSETS.md) — 空/地/海/潛/天/IHL 完整戰鬥與保障單位譜系、`WRA` 授權矩陣契約、統一 `function_code` 字典、`glTF <-> FLU` 座標規範與 `A0–A5` 純表演活動節點標準。

### 2. 系統架構、領域模型與驗證基準（`docs/architecture/`）
- [系統架構與整體技術基線（ARCHITECTURE）](docs/architecture/ARCHITECTURE.md) — C/S 雙進程邊界、單向依賴 DAG、分層訂閱同步與技術選型。
- [靜態領域建模、類圖與數據結構（DOMAIN_AND_DATA_MODEL）](docs/architecture/DOMAIN_AND_DATA_MODEL.md) — 7 大限界上下文、三層開放組件化 ECS 類圖、多通道作用/彈道/AOE/`CoverageMerge` 與想定模型。
- [動態架構、確定性流水線與狀態機（DYNAMIC_ARCHITECTURE）](docs/architecture/DYNAMIC_ARCHITECTURE.md) — 進程執行緒無鎖拓撲、單步 8 階段流水線、`ControlSlot` 降級狀態機與導演干預收斂規範。
- [設計權衡、踩坑教訓與驗證基準（DESIGN_RATIONALE_AND_VERIFICATION）](docs/architecture/DESIGN_RATIONALE_AND_VERIFICATION.md) — 協議/渲染/i18n/資產流送權衡、35 條實戰經驗與血淚教訓、全模組自動化測試設計矩陣。
- [多期演進路線與驗收標準（ROADMAP）](docs/architecture/ROADMAP.md) — 一至三期各階段目標與可自動化檢驗的出口標準（Exit Criteria）。

### 3. 專題規範與運維運作（`docs/`）
- [戰術教學演示、簡報視覺與復盤講評規範（BRIEFING_AND_VISUAL_PEDAGOGY）](docs/BRIEFING_AND_VISUAL_PEDAGOGY.md) — 圖地分離暗色底圖、「軍標↔編制」雙層聯動樹、射界扇形錐、3D 交戰包線球冠（WEZ）、章節書籤與溯源聲明徽標。
- [作戰想定編排、演練導調與無頭評測規範（SCENARIO_AND_DIRECTOR_OPS）](docs/SCENARIO_AND_DIRECTOR_OPS.md) — `Catalog` vs `Scenario` 零硬編碼分離規範、8 維權限演練席位矩陣、導演干預確定性審計與多維評估卡。
- [部署、配置、運維與 CLI 使用手冊（OPERATIONS_AND_CONFIG）](docs/OPERATIONS_AND_CONFIG.md) — 單機/專屬房拓撲、`our-schema-check` / `our-server` / `our-debug-2d` / `our-viewport` 命令手冊、[server.example.toml](config/server.example.toml) 配置、雙軌緩存與遙測端點。
- [第三方依賴治理、問題發現與上游改進（UPSTREAM_DEPENDENCIES）](docs/UPSTREAM_DEPENDENCIES.md) — 100% 原生（Vanilla）依賴引入清冊、`our_cesium_tiles` / `our_quic_net` 雙共享庫符號白名單與 `FIL-03` 零異常邊界，以及 `RmlUi 6.2` / `Cesium Native` / `Filament` 實證缺陷與上游 PR 改進建議。

### 4. 核心代碼與數據模組（Module Root READMEs）
- [M1 `our-spatial`](crates/our-spatial/README.md) — 確定性 `f64` ECEF/LLA/ENU 座標基元、10 萬點 3D BVH、二階運動學、`.ourdem` 瓦片、四叉樹 LOS 與 `PolygonBooleanUnion` 範圍合併。
- [M2 `our-schema`](crates/our-schema/README.md) — 三層組件化開放目錄、SHA-256 內容尋址、無環編制樹、零侵入 `CompiledScenario` 與 `our-schema-check` CLI。
- [M3 `our-sim-kernel`](crates/our-sim-kernel/README.md) — 單寫者 8 階段確定性內核、多跳中繼、`ControlSlot` 租約降級、PNT 漂移、防洩漏 `TrackTable`、8 通道作用與 `WorldSnapshot`。
- [M4a `our-session-net`](crates/our-session-net/README.md) — QUIC 雙通道房間網路、56B `StateFrame`、8 維權限 ACL、`AC-027` 防洩漏投影、背壓重同步與無頭 `our-server`。
- [M4b `our-debug-2d`](crates/our-debug-2d/README.md) — 純 Rust `egui` 雙語 2D 態勢沙盤（組合軍標、`CoverageMerge` 渲染、只讀凍幀、警報下鑽閉環、遙控接管與導演干預）。
- [M6 `our-viewport` (`viewport/`)](viewport/README.md) — C++20 + `Google Filament v1.81.1`（Metal / Vulkan）+ `Cesium Native v0.67.0`（`1:1` WGS84 `OGC 3D Tiles 1.1`）+ 單一 `RmlUi 6.2` `12 Hz` 聲明式聯網態勢 HUD + `our_quic_net` 雙通道 QUIC、四頻解耦 `ViewportSessionState`、`f64 Floating Origin` 動態實體 `A0–A5` 狀態機與 `M5` 異步 `HTTP 206 Range` / 單飛去重 / `DiskAssetLruCache`（`2.1a.0–2.1b.3` 全線完成，含 9 項自動化 CTest）。
- [M7a `our-replay-sdk`](crates/our-replay-sdk/README.md) — 有界 `RollingReplayBuffer` 檢查點環、獨立 `ReplayTime` 只讀回放游標、戰術章節索引與無頭時間旅行 `Fork` 內核。
- [M7b `our-agent-sdk`](crates/our-agent-sdk/README.md) — 同構支援 `OnboardAI` 與 `SimulatedOperatorAI` 的異步外部策略 Agent SDK（`< 50` 行範例、策略耦合活性看門狗與硬體協議物理隔離）。
- [Python Agent SDK `sdk/python`](sdk/python/README.md) — 與 Rust SDK 同構的純異步 Python QUIC Agent SDK（`aioquic`、證書 SHA-256 釘扎、`< 50` 行範例、跨語言故障注入驗證）。
- [跨進程線協議契約（`proto/`）](proto/README.md) — `our_protocol.proto` 與 56B `StateFrame` 跨語言字節佈局規範。
- [跨語言雙語包（`locales/`）](locales/README.md) — `zh-TW.toml` 與 `en-US.toml` 鍵與佔位符對等契約。
- [產品化作戰想定庫（`scenarios/`）](scenarios/README.md) — 零硬編碼開局部署與演示想定編寫指南。

---

## 框架核心特性

- **行星級多尺度連續空間**：以真實比例地球空間為基礎，支援從軌道宏觀戰略沙盤、區域組織態勢到局部無人裝備現場的連續觀察與語義縮放（三維模型 ↔ 微縮沙盤 ↔ 專業符號 ↔ 組織聚合）。
- **聚焦指揮控制、信息對抗與多層級戰場推演**：原生支援多戰爭層級指揮（`TaskVerb`）、無人與有人載具協同、通信中繼與信息戰對抗（EW / PNT / EMCON）、多性質作用與組織編制建模，武備與後勤保障作為可擴展從屬維度而非單純射擊或後勤遊戲。
- **跨平台 C/S 與房間制戰役協同**：採用客戶端 / 伺服器（Host / Guest）架構，支援單機本地開房、局域網聯機及公網多人戰役會話，實現人機混合參與、控制權動態交接與權威事實事件同步。
- **按需惰性資源流送**：實體邏輯身份與視覺資產徹底分離，支援全球地形與三維資產的異步拉取、本地快取與多級佔位降級（無高精度模型時仍可以符號或代理幾何完整推演）。
- **開放領域建模與可復現復盤**：數據定義、領域規則與表現資源解耦；完整記錄戰役關鍵事實事件與狀態快照，支援自由視角歷史回放與任意時間點分支推演。

---

## 邊界與免責聲明

本專案為純數字空間的開放式虛擬仿真、戰爭沙盤推演與教育演示框架：
1. 不包含任何受管制或涉密的真實武器毀傷參數與實戰火控算法；
2. 嚴禁直接接入或用於控制現實世界中的致命性武器與實戰自主攻擊系統；
3. 模擬器內的推演結果取決於開源社區或使用者自定義的想定與規則模型，不構成對現實軍事行動的預測或決策依據。

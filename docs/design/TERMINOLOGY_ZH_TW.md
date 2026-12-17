# OpenUR 核心專業術語英繁對照與概念邊界規範（`TERMINOLOGY_ZH_TW`）

本文件作為全專案**唯一的專業術語與概念邊界權威字典（Single Source of Truth）**，統一規範架構文檔、`proto/` 協議、Rust 內核、2D/3D 客戶端語言包（`locales/zh-TW.toml` / `en-US.toml`）及想定配置使用的**英文工程標識**與**標準繁體中文譯名**，杜絕開發、翻譯與推演過程中的概念漂移。

---

## 零、架構鐵律與頂層設計概念（Foundational Architectural Concepts）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **SSOT** (`Single Source of Truth`) | **唯一權威事實源** | 模擬世界的一切物理與邏輯狀態以服務端底層個體實例為唯一真相；組織聚合統計一律實時推導，杜絕宏微觀兩套狀態分裂（MRM 分裂）。 |
| **Zero World Authority on Client** | **客戶端零世界權威** | 客戶端（`our-debug-2d` / `our-viewport`）僅提交帶 `tick` 語義的意圖指令並做純裝飾性表現計算，無權直接改寫任何世界狀態。 |
| **Pure Presentation Performance** | **表現層純「表演」** | 客戶端基於權威快照與 `StateFrame` 執行的幀間插值、姿態平滑、光影特效與 `CoverageMerge` 繪製，斷開或修改客戶端表現絕不改變服務端 `state_hash`。 |
| **Layered Open Modeling** (`L0 / L1 / L2`) | **三層開放領域建模** | 有限正交引擎原語（`L0` ECS 組件）× 可插拔領域規則/沙箱（`L1a` 聲明式規則 / `L1b` `wasmtime`）× 上層無限聲明式模板與想定組合（`L2`）。 |
| **Dynamic Unit Possession** | **動態槽位接管** | 類體育模擬控球切換機制，授權席位可隨時一鍵接管任意單位的可用 `ControlSlot`，釋放或斷鏈後無縫交還端側 AI 持續執行原任務。 |
| **Sensor-to-Shooter Handoff** | **偵打分離交接** | 前線感知節點發現目標後經戰術數據鏈（`TDL`）共享隔離 `TrackId`，引導後方或友鄰平台實施超視距作用。 |
| **Progressive Asset Placeholder** (`A0–A5`) | **漸進式資產佔位降級** | 邏輯身份與視覺資源徹底解耦：無外部模型時以軍標符號（`A0`）或代理包圍盒（`A1`）100% 完整推演，按需異步流送低模至高模（`A2–A5`）。 |
| **SimOps / EXCON** *(非 `GameOps`)* | **演練導調與想定運作** | 針對軍事推演房間、席位權限、想定部署、導演故障注入（White Cell / EXCON）與賽後講評（AAR）的運作體系；嚴格區別於商業網遊運營（`GameOps`）。 |
| **LocalePack Parity** (`I18nCatalog`) | **跨端雙語包對等契約** | Rust 與 C++20 共讀之 `.toml` 語言包，啟動與測試階段強制校驗 `zh-TW` 與 `en-US` 鍵集合及 `{placeholder}` 佔位符 100% 對等，零靜默缺詞回退。 |

---

## 一、空間座標、大地測量與環境（Spatial, Geodesy & Environment）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **WGS84** (`World Geodetic System 1984`) | **WGS84 世界大地座標系** | 地球參考橢球體標準（長半軸 `6,378,137.0 m`），全球推演的統一幾何基準。 |
| **ECEF** (`Earth-Centered, Earth-Fixed`, `EcefPos`) | **地心地固直角座標系** | 原點位於地球質心、隨地球自轉的全局三維笛卡爾座標（強制 `f64` 雙精度米），徹底消除南北極奇點與跨日界線跳變。 |
| **LLA** (`Latitude, Longitude, Altitude`, `LlaCoord`) | **經緯高大地座標** | 緯度（`°`）、經度（`°`）與相對於 WGS84 橢球面的海拔高度（`m`），主要用於人類讀數、想定編寫與 DEM 瓦片索引。 |
| **MSL** (`Mean Sea Level`) | **平均海平面高度** | 航空與地面單位常用的高度基準（無局部重力異常網格時與橢球高對齊）。 |
| **ENU** (`East-North-Up`, `LocalEnuFrame`) | **局部東北天切平面座標系** | 以指定參考點為原點的局部正交右手座標系（`+X` 東、`+Y` 北、`+Z` 天頂）。 |
| **Floating Origin** (`Floating Origin ENU`) | **浮動原點局部座標轉換** | 渲染端先在 CPU 以 `f64` 計算 `實體 ECEF - 相機原點 ECEF` 並投影至局部 ENU，再轉為 `f32` 送入 GPU/畫布，根除行星尺度下的頂點抖動（Jitter）。 |
| **FLU** (`Forward-Left-Up`) | **機體前左上座標系** | 載具本體局部座標系（`+X` 機頭朝前、`+Y` 左翼、`+Z` 機背向上），用於外置攝像頭掛點與射界扇區定義。 |
| **SpaceZoneId** | **空間分區標識** | 隔離地表大氣海洋全局空間（`GLOBAL = 0`）與未來地下坑道/室內獨立子空間的拓撲分區 ID。 |
| **DEM** (`Digital Elevation Model`, `DemTileStore`) | **數值高程模型** | 存儲地形海拔與水深（Bathymetry）的階層式網格瓦片，用於貼地約束與視線遮擋判定。 |
| **LOS** (`Line of Sight`) | **視線通視 / 通視線** | 考量地球曲率與 DEM 山體起伏的兩點間幾何無遮擋判定（由四叉樹最大最小高程金字塔加速）。 |
| **Morton Code** (`Z-Order Curve`) | **莫頓碼（Z 階空間填充曲線）** | 將三維量化座標交錯編碼為一維整數，實現無指針確定性空間鄰域加速查詢（`SpatialIndex3d`）。 |

---

## 二、開放目錄、組件架構與想定（Catalog, ECS & Scenario）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **ECS** (`Entity-Component-System`, `hecs`) | **實體—組件—系統架構** | 實體僅為唯一 ID，能力由正交數據組件（Component）按需掛載，行為由無狀態系統（System）批量迭代，拒絕「全能大結構體（God Struct）」。 |
| **Catalog** (`CatalogRegistry`) | **開放裝備與編制目錄** | 不可變的單位模板（`EntityTemplate`）與組織節點定義集合，可跨多個戰役想定複用。 |
| **Scenario** (`CompiledScenario`) | **作戰想定** | 一場具體推演的完整輸入包：引用之裝備目錄、初始視口錨點（`InitialCameraSpec`）、開局兵力部署（`InitialEntitySpec`）與編制歸屬。 |
| **EntityTemplate** | **實體模板** | 定義某型號裝備/設施的靜態屬性組合（`logical_id` + `version`），一經編譯即鎖定 `ContentHash`。 |
| **ContentHash** (`SHA-256`) | **內容尋址雜湊指紋** | 對規範化後的模板或目錄計算之 256 位元摘要，保障雙端版本一致並支援 `v1`/`v2` 同房並存。 |
| **ComponentBundle** | **組件配置包** | 實體模板掛載的原子能力集合（機動、完好度、姿態、感測、通信、作用器、資源池、控制槽、母艦艙）。 |
| **SubsystemMask** | **分系統完好度掩碼** | 正交位掩碼：`MOBILITY`（機動）、`SENSOR`（感知）、`COMMS`（通信）、`EFFECTOR`（作用器）、`POWER`（供能），取代單一血條一刀切。 |
| **ResourcePool** | **通用資源池** | 抽象表達燃油、電池電量（kWh）、彈藥基數或補給物資的存量、上限與再生速率。 |
| **ProvenanceKind** (`RealData / FictionalParam / ModelPredicted`) | **數據溯源類別** | 強制標註參數來源為「公開實測數據」、「虛構教學參數」或「模型推測/推算結果」，嚴守合規邊界。 |
| **ScenarioTriggerSpec** (`[[scenario_triggers]]`) | **想定級劇本事件觸發器** | 聲明式時間/空間越界/戰損/斷鏈條件驅動的確定性劇本事件（複用 `Stage 1` 原語執行並納入 `WorldSnapshot`）。 |
| **Clean-Room Scenario Import** (`our-scenario-import` / `our-acmi`) | **潔淨室開放想定轉換與遙測互通** | 僅針對用戶本地自有版權開放格式想定與 Tacview `.acmi` 軌跡的單向語義轉換工具（輸出 `ConversionAuditReport`，物理隔離一切商業專有數據庫）。 |

---

## 三、運動學、作戰姿態與母子載機（Kinematics, Posture & Carrier）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **MobilityDomain** (`Air / Ground / Surface / Subsurface / Space`) | **機動空間域** | 決定載具受何種運動包線與介質邊界約束（如固定翼失速下限、地面坡度夾逼、水面吃水線）。 |
| **KinematicEnvelope** | **運動學物理包線** | 載具的速度上下限、最大加減速度、最大爬升/俯仰率與最大偏航角速度約束。 |
| **PostureState** | **作戰姿態** | 單位當前的戰術運作狀態：<br>• `Transit`：**行軍機動**（高航速、高暴露）<br>• `Combat`：**戰備交戰**（標準接敵狀態）<br>• `Stealth`：**靜默潛伏**（壓低速度與全頻譜特徵信號）<br>• `Deploying`：**展開/撤收過渡**（倒數計時完成前不可發射作用器）。 |
| **Suppression** (`suppression_ratio`) | **戰術壓制值** | 遭受火力或干擾壓制時的效能衰減比例（不直接扣減結構血量，但降低響應與作業能力）。 |
| **CarrierBay / EmbarkedIn** | **母艦搭載艙 / 搭載從屬態** | 母艦（無人母艇、航母、載車）容納子機並執行出艙釋放（Launch）與回收歸建（Recover），全過程保持子機 `EntityId` 連續。 |

---

## 四、指管控制槽、通信中繼、電子戰與導航戰（C2, Comms, EW & PNT）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **C2** (`Command and Control`) | **指揮與控制（指管）** | 指揮官或上層節點對下屬部隊下達任務意圖、分配目標與管控條令的體系。 |
| **C2 Anchor** (`is_c2_anchor`) | **指管根錨點** | 具備後方指揮所直連能力（如地面控制站 GCS、指揮艦）的 `0` 跳通信源頭節點。 |
| **ControlSlot** | **控制權槽位** | 單一載具上可獨立授權與接管的控制通道（如 `flight_primary` 主飛控槽、光電雲台槽）。 |
| **Control Lease** (`LeaseToken`) | **控制權租約（互斥鎖）** | 遠程席位對 `ControlSlot` 的帶超時排他鎖；需週期心跳（`LeaseHeartbeat`）續期，斷鏈或超時立即自動回收。 |
| **ActiveControlMode** | **當前控制主體模式** | 嚴格區分物理位置與控制來源：<br>• `ScriptedBot`：**內置規則腳本**（端側保底狀態機）<br>• `OnboardAI`：**機載自主 AI**（端側算法，斷鏈不中斷）<br>• `SimulatedOperatorAI`：**模擬操作員 AI**（後方席位，同樣受鏈路延遲與斷鏈約束）<br>• `HumanRemote`：**真人遠程接管**（後方人工遙控）。 |
| **CommsBearer** (`RadioRf / Satcom / OpticalFso / AcousticUw`) | **物理通信承載鏈路** | 第 1 層物理傳輸媒介（射頻視距電台、衛通、自由空間光通信、水聲通信），受距離、地形遮擋與干擾影響。 |
| **Multi-Hop Relay** (`is_relay_capable`) | **多跳通信中繼** | 沿具備中繼能力的無人機/節點自動尋優轉發，跨越山體或地球曲率維持超視距 C2 連通。 |
| **LinkState** (`Connected / Degraded / Lost`) | **通信鏈路狀態** | `Connected`（暢通）、`Degraded`（降級高延遲/低帶寬）、`Lost`（失聯中斷）。 |
| **TDL** (`Tactical Data Link`) | **戰術數據鏈** | 運行於物理通信承載之上的邏輯情報共享網（同網成員自動融合上報探測航跡）。 |
| **EMCON** (`Emission Control`, `Alpha..Delta`) | **電磁輻射管控等級** | 管控主動雷達與通信發射以平衡隱蔽與協同：<br>• `Alpha`：**全靜默**（禁絕一切主動發射）<br>• `Bravo`：**只收不發**（僅被動接收廣播）<br>• `Charlie`：**低截獲間歇突發**（受限帶寬）<br>• `Delta`：**全功率自由輻射**。 |
| **EW** (`Electronic Warfare`) | **電子戰** | 爭奪電磁頻譜控制權的偵察、干擾壓制與反干擾行動。 |
| **ESM** (`Electronic Support Measures`) | **無源電子支援偵察** | 本機不發射電磁波，純被動截獲敵方主動雷達或電台輻射源以測向定位。 |
| **PNT / GNSS** (`Positioning, Navigation, and Timing`) | **定位、導航與授時 / 衛星導航** | 衛星導航拒止（GNSS Denial）下，無視覺地形匹配（TERCOM/DSMAC）載具將按時間累積慣導漂移誤差。 |
| **TaskVerb** | **戰術任務動詞** | 指揮官免微操意圖指令：`MoveWaypoints`（航路機動）、`PatrolCap`（戰鬥巡邏）、`ReconZone`（區域偵察）、`RelayOrbit`（中繼盤旋）、`EngageStrike`（突擊打擊）、`JamSuppress`（伴隨壓制）、`DefendHold`（要地固守）、`Escort`（伴隨護航）、`ReturnToBase`（返航歸建）。 |
| **ROE** (`Rules of Engagement`) | **交戰規則** | 開火授權門檻：`WeaponsHold`（禁止開火 / 自衛反擊）、`WeaponsTight`（確認敵性後方可開火）、`WeaponsFree`（對非友軍目標自由開火）。 |
| **WRA** (`Weapon Release Authorization`) | **武器釋放授權矩陣** | 在 ROE 允許開火前提下，規定「對何種價值目標允許動用何種彈藥、最大射程比例與齊射發數」的火控經濟性條令。 |
| **InFlightC2Command** (`in_flight_c2_commands`) | **在途指管下行命令佇列** | 按物理單程延遲排隊飛行中的指管命令；抵達拍若鏈路已被干擾或地形切斷，則投遞失敗並回報 `command_delivery_failed`（納入 `WorldSnapshot` 與 `state_hash`）。 |
| **FriendlyTelemetryReport** (`last_c2_reports`) | **友軍上行態勢回報快照** | 後方指揮席位收到的友軍最後一次成功回傳態勢；失聯或靜默期間位置與血量凍結於此快照，並隨失聯時長擴大外推誤差圈。 |

---

## 五、感知情報、航跡隔離與「四種看不見」（ISR, TrackTable & Fog of War）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **ISR** (`Intelligence, Surveillance, and Reconnaissance`) | **情報、監視與偵察** | 多模態感測器持續搜索、識別與跟蹤戰場目標的閉環過程。 |
| **RCS** (`Radar Cross Section`) | **雷達散射截面積** | 目標反射雷達波能力的等效面積（`m²`），與姿態（如 `Stealth`）直接決定被雷達探測距離。 |
| **TrackTable** (`TrackId`) | **陣營隔離情報航跡表** | 每個陣營獨立維護的觀測目標表；下行網路僅發送陣營私有 `TrackId` 與估計位置，**嚴禁洩漏敵方真實 `EntityId` 與精確座標**。 |
| **InfoKind** | **情報確定性性質** | 區分畫面資訊真偽與時效：<br>• `Actual`：**己方真值**（實線）<br>• `Observed`：**實時感測接觸**（虛線 + 誤差橢圓）<br>• `Reported`：**友鄰數據鏈轉報**<br>• `Estimated`：**慣導/外推估計**<br>• `Historical`：**失跟過期殘影**（半透明衰減）<br>• `Annotation`：**戰術標繪註記**。 |
| **CEP / ImpactZone** (`Circular Error Probable`) | **圓概率誤差 / 誤差與著彈橢圓** | 表達目標定位不確定性或彈藥散佈範圍的半長軸、半短軸與方位角橢圓。 |
| **BDA** (`Battle Damage Assessment`) | **戰果毀傷評估** | 打擊後對目標實際受損程度的偵察確認（避免將失聯或假目標誤判為已摧毀）。 |

---

## 六、多通道作用、彈道與範圍合併（Multi-Channel Effects & CoverageMerge）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **EffectorSlot** | **多通道作用器槽位** | 統一抽象動能武器、電子干擾吊艙、光電致盲器、封鎖場或後勤補給裝置的發射/作用機構。 |
| **EffectChannelId** | **正交作用通道** | 八類基礎作用性質：<br>• `KINETIC_STRUCTURAL`：**動能結構毀傷**<br>• `THERMAL_BLAST`：**熱爆衝擊波**<br>• `EM_JAMMING`：**電磁壓制干擾**<br>• `SENSOR_DAZZLE`：**光電感測致盲**<br>• `C2_CYBER_DISRUPT`：**指管網電擾斷**<br>• `MOBILITY_IMPAIR`：**機動癱瘓牽制**<br>• `AREA_DENIAL_HAZARD`：**持續區域封鎖危險場**<br>• `RESOURCE_SUPPLY`：**正向資源補給搶修**。 |
| **TrajectoryProfileKind** | **抽象彈道幾何輪廓** | 非涉密運動學軌跡類型：`StraightLine`（直射）、`BallisticArc`（拋物彈道）、`GuidedCruise`（巡航）、`TerminalDive`（末段俯衝）。 |
| **ActiveEffectVolume / AOE** (`Area of Effect`) | **持續區域效應場** | 在戰場空間存續一定拍數並按週期結算通道效果的三維體積（球體、圓柱、扇形錐）。 |
| **CoverageMerge** (`PolygonBooleanUnion`) | **覆蓋範圍布爾聯集合併** | 表現/同步層將同陣營重疊的感測圈、通信圈、防空火力圈求幾何聯集，輸出乾淨無內切碎線的外包絡環（`outer_rings`）與盲區內孔洞（`hole_rings`），**絕不竄改底層單體真實半徑**。 |

---

## 七、雙通道網路、多維時鐘與復盤（Networking, Clocks & Replay）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **QUIC Dual-Channel** | **QUIC 雙通道傳輸** | 單一加密連接內並用：**可靠有序流**（傳遞指令、快照、事件、合併圖形）與**不可靠低延遲數據報**（傳遞高頻 `StateFrame` 位姿）。 |
| **StateFrame** (`56-Byte Record`) | **高頻緊湊位姿狀態幀** | 固定 56 字節二進位運動學/狀態數據報記錄，丟包不重傳、直接由下一拍新幀覆蓋，杜絕隊頭阻塞（HOL Blocking）。 |
| **SyncTier** (`Strategic / Operational / Tactical / Unit`) | **四級戰爭同步層級** | 同時驅動網路興趣裁剪與 UI 操作語義：<br>• `Strategic`：**戰略層**（全球/戰區集群聚合）<br>• `Operational`：**戰役層**（旅團編隊與合併覆蓋網）<br>• `Tactical`：**戰術層**（分隊協同、偵打交接與彈道）<br>• `Unit`：**單體現場層**（高頻遙控接管與外置鏡頭）。 |
| **SimulationTime** (`Tick` / `state_hash`) | **權威仿真時間（拍）** | 服務端唯一固定步長（如 `50 ms / 20 Hz`）推進的確定性世界時間；快進倍速絕不改變單拍物理積分結果與 `state_hash`。 |
| **PresentationTime** (`Freeze View`) | **本地表現凍結時間** | 客戶端純本地只讀畫面定格（琥珀色防呆邊框提示），後台網路與權威世界繼續推進，解除凍結瞬間無縫追平最新態勢。 |
| **ReplayTime / RollingReplayBuffer** | **獨立復盤時間 / 實時滾動歷史緩衝** | 允許分析席位在戰役進行中獨立倒帶回看歷史拍，不阻塞主房間實時推演。 |
| **Timeline Fork** | **時間線分叉推演** | 從任意歷史快照檢查點派生完全隔離的新平行房間驗證「假設改變決策（What-if）」結果。 |
| **FactEvent** | **不可變事實事件** | 內核產出的帶 `(tick, seq_in_tick)` 雙單調序號的權威事件流，支撐警報下鑽、審計與確定性回放。 |
| **PermissionMask** | **八維正交權限掩碼** | `OBSERVATION`（觀察）、`INTERACTION`（交互）、`CONTROL`（控制）、`AUTHORING`（創作）、`PUBLISHING`（發布）、`DIRECTING`（導演）、`ANALYSIS`（分析）、`ADMINISTRATION`（管理）。 |

---

## 八、組合軍標、多層級交互與合規（Symbology, UX & IHL Compliance）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **Composite Symbology** (`APP-6 / MIL-STD-2525`) | **正交組合式軍事符號** | 不依賴靜態貼圖，由「陣營框型 × 空間域 × 編制等級 × 職能碼 × 通信/控制狀態 × 實虛線不確定性」實時合成。 |
| **Affiliation** (`Friendly / Hostile / Neutral / Unknown / Assumed / Simulated`) | **敵我識別屬性** | 友方（藍矩形）、敵方（紅菱形）、中立（綠方框）、未知/假定敵（黃/紅虛線框）、模擬演練目標（紫框）。 |
| **EchelonLevel** (`Individual` .. `Theater`) | **十級軍隊編制層級** | 單裝、班（`*`）、排（`***`）、連（`|`）、營（`||`）、團（`|||`）、旅（`X`）、師（`XX`）、軍（`XXX`）、戰區（`XXXXX`）。 |
| **Alert-to-Action Drill-Down** (`Bookmark Stack`) | **警報下鑽—處置—書籤返回閉環** | 雙擊警報自動將當前宏觀視角壓入書籤棧（`ViewBookmark`），飛掠鎖定前線告警單體接管處置，完成後一鍵彈棧返回原指揮高度。 |
| **Director Intervention** | **演練導演干預** | 持 `DIRECTING` 權限席位在運行期動態增減兵力、注入電磁干擾或故障，全程寫入獨立審計事件。 |
| **IHL / ProtectedStatus** (`International Humanitarian Law`) | **國際人道法 / 受保護對象狀態** | 對醫療單位（`MedicalUnit`）、平民設施、文化遺產與人道救援力量強制標記，任何波及均觸發不可抹除的 `ihl_audit_alert` 違規審計記錄。 |

---

## 九、三維視口渲染、資產流送與聲明式 UI（3D Viewport, RHI, 3D Tiles & RmlUi）

| 英文術語 / 代碼標識 | 標準繁中譯名 | 精確定義與架構邊界 |
|---|---|---|
| **RHI** (`Rendering Hardware Interface`, `Google Filament`) | **渲染硬體抽象層** | 由 `Filament` 承擔的跨平台底層圖形抽象（Linux / Windows / Android 原生走 **Vulkan**，macOS / iOS 原生走 **Metal**），上層 C++20 零 API 分叉；不同於在 Apple 平台上把 Vulkan 轉譯為 Metal 的 `MoltenVK`。 |
| **matc** (`.mat` → `.filamat`) | **跨平台材質交叉編譯器** | 構建期將單一份平台無關 `.mat` 著色器源碼編譯為同時內嵌 **SPIR-V (Vulkan)**、**MSL (Metal)** 與 **GLSL (OpenGL)** 的統一 `.filamat` 二進位產物。 |
| **OGC 3D Tiles 1.1 / SSE** (`Screen-Space Error`) | **OGC 三維瓦片標準 / 螢幕空間誤差** | 行星級階層細節（HLOD）地形/建築瓦片標準；`maximumScreenSpaceError` 控制節點細分粒度與 GPU 瓦片預算。 |
| **Centroid Rebasing & Camera-Relative Transform** | **局部質心重定基與相機相對變換** | 工作線程在 `f64` 下減去圖元局部質心後存儲 `f32` 頂點，渲染幀前在 CPU 執行 `f64` 矩陣減去 `eye_ecef` 送 GPU，配合動態海拔 `[near_m, far_m]` 消除行星尺度抖動與深度閃爍。 |
| **CSM** (`Cascaded Shadow Maps`) & **Hardware Instancing** | **級聯陰影貼圖與硬體實例化** | 依視錐距離切分多級陰影貼圖，配合按硬體 UBO 上限（`getMaxAutomaticInstances()`）分塊之 `InstanceBuffer` 批次繪製。 |
| **RmlUi** (`.rml` / `.rcss` / `DataModel`) | **C++20 統一聲明式介面體系** | 以類 HTML 標記（`.rml`）、CSS 樣式（`.rcss`）與 C++ 雙向響應式綁定（`DataModelHandle`）承載 3D 視口全體 HUD、戰術工作台與診斷面板；徹底淘汰即時庫 `Dear ImGui` 雙庫並存。 |
| **dp** (`Density-Independent Pixel`) vs **Drawable Pixel** | **密度無關像素 vs 實體繪製像素** | `.rcss` 佈局單位 `dp` 透過 `SetDensityIndependentPixelRatio()` 映射至 Retina / HiDPI 真實物理繪製解析度，保障字形銳利與跨 DPI 視覺尺寸一致。 |
| **Vanilla Upstream Governance** | **上游依賴原生零改動準則** | 所有第三方依賴保持 100% 原生（不直接篡改緩存源碼），衝突以共享庫符號白名單（`our_cesium_tiles`、`our_quic_net`）隔離，發現之美中不足統一沉澱於 [UPSTREAM_DEPENDENCIES.md](../UPSTREAM_DEPENDENCIES.md) 以回饋社區。 |
| **Cross-Dylib `noexcept` ABI Boundary** (`AbiStatus`) | **跨動態庫零異常 ABI 邊界** | 因預編譯靜態庫與動態庫的 `libc++abi` 標準異常 RTTI 指針隔離（`FIL-03`），所有 `SHARED` 庫導出入口強制 `noexcept` 並回傳 `AbiStatus`，由標頭內聯包裝於呼叫方自身編譯單元內重拋異常。 |
| **TemplatePresentationMeta** (`ServerWelcome.template_catalog`) | **握手表現元數據目錄** | 服務端於 `ServerWelcome` 下發的輕量級模板表現索引（`template_hash -> proxy_box_half_extents_m, glb_asset_hash, symbol, camera_mounts`），統一單機與遠端房間數據流，並對 `OnboardAI` 席位物理剝離。 |
| **Composite Presentation Key** (`EntityKey { is_track, id }`) | **己敵複合表現實體鍵** | 表現層區分己方真實 `EntityId`（`Actual / Reported`）與陣營隔離 `TrackId`（`Observed / Estimated / Historical`）的唯一複合主鍵，根絕兩套從 `1` 編號的 ID 互相覆寫。 |
| **C0 Phase-Locked Playhead** | **相位鎖定 C0 連續表現游標** | 表現層在 `120–600 Hz` 高刷下錨定當前螢幕視覺位姿銜接新網路樣本（`0.0 mm` C0 零跳變），結合 `<= 1.25 ticks` 有界外推與失聯 `Reported` 零外推保護。 |
| **glTF-to-FLU Basis Transform** ($R_{\text{gltf}\to\text{FLU}}$) & **VerticalPivotMode** | **glTF 至機體座標正交變換與垂直錨點模式** | 將標準 glTF 2.0（`+Y Up, +Z Fwd, +X Left`）以 $\det = +1$ 純旋轉映射至 OpenUR `FLU (+X Fwd, +Y Left, +Z Up)`，並區分空/潛/天質心錨點（`CenterOfMass`）與地/海觸地錨點（`GroundContact`, $y_{\text{gltf}} = 0$）。 |
| **DiskAssetLruCache & StagingTransaction** | **配額磁碟內容尋址 LRU 快取與原子暫存事務** | 物理排斥 `.ourdem` 的客戶端 `.glb` 磁碟快取：流式寫入 `staging/*.tmp` 執行配額與全量 FIPS 180-4 SHA-256 強校驗、先淘汰舊項再原子 `rename` 入 `blobs/<sha256>.glb`，且讀取二次校驗防篡改。 |
| **UnitAssetStreamBridge / Single-Flight / AssetAbortToken** | **M5 異步分塊流送橋 / 併發單飛去重 / 資產毫秒級取消令牌** | 基於 `libcurl` `HTTP 206 Range`（及 `file://`）的異步拉取與工作線程 `glTF 2.0 / KTX2 BasisU + SurfaceOrientation` 解碼橋；同 `glb_asset_hash` 百路併發合併為單次傳輸，視角跳離時透過 `curl_multi_wakeup` 在 `< 50 ms` 內中止在途連接。 |
| **UnitAssetLodState** (`A0 .. A5 / DegradedAlert`) | **單體資產五態惰性加載狀態機** | 顯式驅動 `A0_SymbolOnly`（純符號）↔ `A1_ProxyBox`（陣營高對比代理盒）→ `Streaming`（流送中保持 `A1` 零阻塞）→ `A2_A5_PbrMeshReady`（引用計數共享單份 GPU PBR 網格）或 `DegradedAlert`（缺失/損壞回退 `A1` 並匯總 `AC-030` 告警）。 |
| **ViewportNetworkCoordinator & ViewportHudController** | **視口聯網中介協調器與 12Hz 聲明式 HUD 控制器** | 收斂單機自動拉起與遠端 TLS 釘扎連線、依鏡頭高度自適應調整 `SyncTier` AOI 訂閱、驅動飛行單位連續鎖定跟隨（`[F]`），並按 `12 Hz` 節流（告警即時直通）向 `RmlUi DataModel` 同步態勢與流送遙測。 |

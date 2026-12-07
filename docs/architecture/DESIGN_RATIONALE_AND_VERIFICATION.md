# OUR 設計考量、技術權衡、經驗教訓與驗證基準

本文件彙總架構演進與第一期（`1.1a`–`1.3c`）落地實證過程中所有關鍵技術權衡、踩坑與識破的認知誤區（Lessons Learned），以及各核心模組的自動化測試設計與驗證方法基準。

---

## 一、核心術語與中英文對照規範（Single Canonical Glossary）

為嚴格遵守 DRY 原則、杜絕多處維護名詞表引發定義漂移，全系統 60+ 項核心架構概念、空間大地測量、ECS/想定、指管通信電戰、情報航跡、多通道作用、雙通道網路與軍標合規術語，統一收口維護於唯一權威字典：
- **[核心專業術語英繁對照與概念邊界規範（TERMINOLOGY_ZH_TW.md）](../design/TERMINOLOGY_ZH_TW.md)**

---

## 二、關鍵技術權衡與可行性分析

### 2.1 線協議選型：Protobuf vs 傳統 C `struct` 二進位封包
- **純 C `struct`（`#pragma pack(1)` + `memcpy`）的實證缺陷**：
  1. 對齊填充、大小端與 `enum/bool` ABI 在 Rust / C++20 / Python 三端極易產生隱蔽錯位；
  2. 無法優雅表達變長陣列（如單步不定數量的 `FactEvent`）、多態指令（`Command` 變體）與嵌套 UTF-8 字串，自寫偏移解析器極易引發越界風險與維護成本。
- **純 Protobuf 的實證短板**：
  - 解碼含大量子物件的陣列時必須動態分配記憶體；在萬級實體 `20 Hz` 運動狀態廣播下，逐個封裝 Sub-message 會消耗可觀的 CPU 解析時間。
- **OUR 的最優權衡（單一入口混合載荷）**：
  - 統一由 [proto/](../../proto/README.md) 作為唯一契約入口，所有控制指令、房間管理、組織、模板元數據、`TacticalGraphicBatch` 與 `FactEvent` 全部採用標準 **Protobuf**；
  - 僅針對唯一的高頻熱路徑封包 `StateFrame`（批量實體運動座標與姿態），採用 **固定小端字節序的緊湊 56B POD 記錄數組**（寫入前由編譯期斷言鎖定大小與偏移，並在 CI 執行 Rust/C++20/Python 黃金字節樣本對拍測試），承載於 QUIC `Datagram` 中——既保留零分配極限吞吐，又保住跨語言工具鏈統一與控制面安全。

### 2.2 AI 時代的 3D 渲染、UI 與 3D 資產技術路線
1. **為什麼不選 Unreal Engine 5 與 Godot 4？**
   - **Unreal Engine 5（硬性法律阻斷）**：本專案採用 **GPL-3.0** 開源授權，與 Unreal Engine EULA 存在**法律授權不相容**（無法合法分發包含 UE 引擎源碼/執行檔的 GPL-3.0 產物）；且其 100GB+ 龐大體系不利於輕量開源協作。
   - **Godot 4（工程性價比低）**：官方發行版為單精度 `float32`，全球尺度必須自編 `precision=double` 引擎與導出模板；同時引擎強綁自身場景樹、物理引擎與 GDScript VM，既違背「客戶端零物理權威」的純粹性，其第三方 `3D-Tiles-For-Godot` 在 Apple Silicon Metal 下的成熟度風險過高。
   - **AI 協作視角**：AI 極擅長生成結構清晰的 **C++20 / Rust 強類型代碼**對接明確渲染 API，卻不擅長排查重型可視化編輯器的場景文件序列化魔改與黑盒副作用。
2. **選型拍板：第一期純 Rust `egui`（`our-debug-2d`）+ 第二期 C++20 `Cesium Native` + `Google Filament` + `Dear ImGui`（`our-viewport`）**
   - 依賴 `Floating Origin ENU`（CPU 側以 `f64` 減去相機原點再以 `f32` 送 GPU/畫布），無需 GPU 原生雙精度即可消除全球頂點抖動。
   - 選擇 `Google Filament`（Apache 2.0）作為第二期唯一官方 PBR 渲染底座（原生支持 macOS Metal 與 Linux/Windows Vulkan，具備 CSM 級聯陰影、IBL、TAA 與動態畫質分檔）。
   - **異構空間管理共存能力**：`Filament::Scene` 僅接收局部 `f32` `Renderable`，因此 `Cesium Native`（行星 HLOD 瓦片）、`Octree/BVH`（動態集群裁剪）、`BSP/Portal`（地下坑道 `SpaceZoneId != 0`）、`Voxel` 與局部關節 `SceneGraph` 可共存於同一反向浮點深度緩衝（Reversed-Z），唯一鐵律是統一以 `f64` ECEF 錨定根節點、每幀減去相機 `origin_ecef` 後轉 `f32` 提交 GPU。
3. **3D 模型標準**：統一強制使用 **`glTF 2.0 (`.glb`)` + `KTX2` + `Meshopt`**，與主流 AI 3D 生成工具及 `OGC 3D Tiles 1.1` 完全同源。
4. **與生成式「世界模型（World Models）」的邊界**：生成式視頻/隱空間世界模型做概率像素預測，缺乏持久實體身份、精確 ECEF 座標與多視角因果一致性；OUR 以確定性 ECS + ECEF + `FactEvent` 為唯一世界真相，僅在靜態 3D 資產與 `3DGS / 3D Tiles` 戰區底圖重建上吸收 AI 生成能力。

### 2.3 跨語言雙語本地化（i18n）與系統中文字型權衡
- **為何拒絕 `rust-i18n` 過程宏與 `.ftl`（Fluent）？**
  1. 本系統包含第一期 Rust `our-debug-2d` 與第二期 C++20 `our-viewport` 雙客戶端，以及社區開放 `.toml` 模組生態。`rust-i18n` 將字串鎖死在 Rust 編譯期宏產物中，C++20 視口無法複用；Fluent `.ftl` 語法在 C++20 缺乏輕量標準解析庫且引入十餘個額外依賴。
  2. 項目全棧已統一採用 **TOML**（`server.toml`、裝備目錄、想定文件）。直接以 [locales/zh-TW.toml](../../locales/zh-TW.toml) 與 [locales/en-US.toml](../../locales/en-US.toml) 組織結構化語言包，Rust（`toml`）、C++20（`toml++`）與 Python（`tomllib`）可 **100% 原生共讀同一份語言包**。
- **Fail-Fast 對等校驗與零倉庫膨脹字型方案**：
  - 拒絕「缺詞時靜默回退英文掩蓋翻譯遺漏」：啟動與 CI 測試強制執行 `LocalePack::verify_parity_with`，任何鍵缺失、孤兒鍵或 `{placeholder}` 佔位符不一致立即報錯攔截。
  - 拒絕向 Git 倉庫提交 20MB+ `.ttc/.ttf` 二進位字型檔：`our-debug-2d` 啟動時自動按序探測作業系統原生繁/簡漢字字型（macOS `STHeiti` / `Hiragino` / `Arial Unicode`、Linux `NotoSansCJK` / `WenQuanYi`、Windows `msjh.ttc` 微軟正黑體），並支援 `--font <path>` 顯式覆蓋，徹底根除 `egui` 默認字型下的中文「豆腐塊（`□`）」。

---

## 三、關鍵經驗與血淚教訓（Lessons Learned & Critiques）

> 本節如實記載架構設計與 `1.1a`–`1.3c` 編碼審計中識破或踩過的真實陷阱，供後續開發與 Agent 嚴格引以為戒。

1. **教訓 1：避免同時提出「數學上互斥」的性能指標**
   - *案例*：按 `20 Hz`（`Δt = 50 ms`）計算，`60x` 快進要求每秒跑 `1,200 ticks`（單步預算僅 **`0.83 ms`**）；若單步耗時 `10 ms`，硬體極限倍速僅 **`5x`**。一切性能承諾必須先經算術校核，以自適應倍速節流（`adaptive_speed_throttle`）保底絕不丟步。
2. **教訓 2：勿因「不同層級不同時間流速」破壞單一因果真相**
   - *準則*：同一實時對抗房間內只有單一單調推進的 `SimulationTime`；不同層級的差異僅體現在訂閱過濾（`SyncTier`）與客戶端表現密度，多時間線推敲一律走獨立 `ReplayTime / Fork`。
3. **教訓 3：重度 C++ 庫與 Rust 不宜同進程高頻混調**
   - *準則*：跨 FFI 包裝 `Cesium Native` 異步對象圖成本極高；以 C/S 雙進程 + `proto/` QUIC 協議隔離兩端是保持代碼純淨的最優解。
4. **教訓 4：不要為「離線打包」犧牲行星級空間精度**
   - *準則*：全球地形、戰區高精 `.ourdem` 與單體模型統一走「按需流送 + 配額 LRU 快取 + `A0/A1` 顯式告警降級（`AC-030`）」。
5. **教訓 5：鎖粒度必須對齊複合實體能力（`ControlSlot` 而非 `EntityId`）**
   - *準則*：互斥租約掛載於 `(EntityId, slot_id)`，零額外複雜度同時支援單兵遙控與「一人駕機、一人控雲台」多席位協同。
6. **教訓 6：不可將表現層垂直簡化誤寫為底層架構禁令**
   - *準則*：以外置多視角攝像頭（`CameraMountSpec`）取代複雜座艙內構是表現層減負取捨，底層多槽位模型保持開放。
7. **教訓 7：軍標不是靜態貼圖庫，而是「正交參數語法 + 資訊不確定性投影」**
   - *準則*：由 `Affiliation × BattleDimension × EchelonLevel × FunctionCode × Link/Control × InfoKind` 實時合成實線、虛線誤差橢圓與過期殘影。
8. **教訓 8：高層多戰場反復推敲依靠 `RollingReplayBuffer / Fork`，而非扭曲實時時鐘**。
9. **教訓 9：聲音模擬必須拆分為「表現層 3D 空間音效（Audio LOD）」與「內核層物理聲學/水聲感知（`SensorDomain::Acoustic`）」**。
10. **教訓 10：缺乏 `TaskVerb`、通信中繼與「警報→下鑽→接管→返回」書籤閉環的沙盤，必然退化為微操災難**。
11. **教訓 11：通信不是數據鏈的子集——必須分離底層「物理通信承載（`CommsBearer`）」與上層「邏輯數據鏈網（`TDL`）」**。
12. **教訓 12：業務策劃腦圖（What）絕不可混入底層協議與庫名（How），且嚴禁借用商業網遊詞彙（如將演練導調 `SimOps` 誤稱為 `GameOps`、將模擬內核比作「物理引擎」等概念偏移）**。
13. **教訓 13：服務端內核切勿誤建「多層級分塊坐標樹」——CPU `f64` ECEF 統一真相（地表精度 `0.93 nm`）+ 客戶端 `LocalEnuFrame` `f32` 浮動原點才是最優解**。
14. **教訓 14：固定面積高密度戰區的全頻 `20 Hz` 雙向 LOS 掃描呈 $O(N^2)$ 瓶頸（`1.2d.4` 實測：`1k -> 4.96 ms`、`5k -> 88.45 ms`、`10k -> 347.02 ms`）**——萬級規模必須結合 `MinMaxQuadtree` 瓦片、分頻感知調度與小位移增量快取。
15. **教訓 15（`1.3c.2` 踩坑）：陣營隔離 `TrackId (1..N)` 與己方真實 `EntityId (1..N)` 數值重疊——客戶端狀態表嚴禁用裸 `u64` 作鍵！**
    - *根因*：為防洩漏（`AC-027`），服務端為每個陣營獨立從 `1` 開始分配單調 `track_id`。若客戶端以裸 `u64` 存儲場上目標，敵方 `Track #1` 會直接覆寫己方 `Unit #1` 長機！必須使用複合鍵 `EntityKey { is_track: bool, id: u64 }` 徹底隔離。
16. **教訓 16（`1.3c.3` 審計）：線協議「空陣列 `[]` = 訂閱全部」的隱式缺省，在 UI 全取消勾選時會引發「全取消變全開」的反直覺 Bug**
    - *準則*：UI 狀態必須顯式維護各通道布爾開關（`layer_sensor / layer_comms / layer_effectors`），當用戶全部取消勾選時顯式關閉 `enable_coverage_merge = false`，絕不依賴模糊空集合語義。
17. **教訓 17（`1.3c.3` 審計）：切勿把 ECEF 直角座標的 `Z` 軸當作局部海拔高度（Up）直接加減！**
    - *根因*：ECEF 的 `+Z` 軸指向地球北極而非天頂！在北緯 `24°` 處對 `pos_ecef.z + 1500.0`，實際產生了約 **`1,370 m` 向北水平偏航**，法向高度僅抬升約 `610 m`；同理切平面 `enu_f64_to_ecef(e, n, 1500.0)` 在遠距離處會因地球曲率下垂產生數百米高度誤差。一切海拔高度設定必須經 `ecef_to_lla -> 修改 alt_m -> lla_to_ecef` 沿橢球法向精確計算。
18. **教訓 18（`1.3c.3` 實測）：高頻環境診斷事件（如 `missing_dem_tile` 每拍 2 條 = 40 條/秒）若與戰術警報混入同一固定容量 FIFO 緩衝且不去重，6 秒內就會擠爆隊列淘汰真實警報！**
    - *準則*：客戶端事件流對持續性環境缺失告警必須執行原地時間戳更新去重，確保 `comms_link_changed`、`control_lease_fallback`、`entity_damaged` 等關鍵戰術警報絕不被背景噪音淹沒。
19. **教訓 19（產品化鐵律）：嚴禁在產品功能代碼（`src/`）中塞入任何硬編碼測試座標、裝備 ID 或槽位名稱；多版本目錄下慎用隱式 `latest_template`！**
    - *根因*：早期在 `our-debug-2d` 中硬編碼了台灣海峽初始座標、`recon_uav` 造兵按鈕與 `heavy_rocket` 槽位名；且當目錄中同邏輯 ID 存在未掛載 `IntegrityComponent` 的輕量測試版 `v2` 時，調用隱式 `latest_template` 會誤選 `v2` 導致戰略編制聚合計數失敗。
    - *準則*：測試與演示數據必須 100% 透過產品化想定文件（`[initial_camera]`、`[[initial_entities]]` 與動態讀取 `CatalogRegistry`）注入，對功能源碼零侵入；想定與導演生成優先顯式指定 `version` 或 `ContentHash`。
20. **教訓 20（`1.3b` / `1.4a` 邊界）：導演干預（`DirectorIntervention`）不可在網路層繞過內核 `Stage 1` 直接改寫 `&mut SimWorld`！**
    - *準則*：直接場外改寫既會漏記帶 `reason` 的 `EventSourceKind::Director` 審計 `FactEvent`，又會導致 `1.4a` 基於確定性輸入流重演（Replay / Fork）時丟失導演操作。一切運行期導演干預必須收斂為確定性 `KernelCommand` 進入 `Stage 0 -> Stage 1` 統一裁決與留痕。

---

## 四、各模組自動化測試與驗證方法基準（Verification Strategy）

每個模組的新增能力必須同步沉澱可重複執行的無頭自動化測試，以下為已落地與後續階段的標準驗證矩陣：

| 模組 | 核心待測不變量 | 自動化測試與實證驗證方法（含對應測試套件） |
|---|---|---|
| **M1 `our-spatial`** | 全球無奇點座標往返、跨架構位級確定性、10 萬點空間索引、四叉樹 LOS、重疊多邊形布爾聯集 | 1. **`proptest` 極區/換日線/深海/GEO 往返測試**（`tests/coords_determinism.rs`）：斷言往返誤差 `< 1 mm` 且 SHA-256 黃金位雜湊零漂移；<br>2. **10 萬點 BVH 與運動學基準**（`tests/spatial_index.rs`, `tests/kinematics.rs`, `benches/spatial_100k.rs`）：驗證亂序輸入構造結果恆等、球域查詢與暴力掃描 100% 一致；<br>3. **`.ourdem` 篡改攔截與四叉樹 LOS 對拍**（`tests/dem_store.rs`, `tests/los_quadtree.rs`, `benches/dem_los_30m.rs`）：單比特翻轉 100% Fail-Fast，隨機跨瓦片射線與精細步進真值 100% 一致；<br>4. **100 重疊圓與環形盲區孔洞聯集測試**（`tests/coverage_union.rs`）：斷言 `union_coverages_to_ecef` 輸出外環與防空近界內孔洞無自相交、無退化零面積環。 |
| **M2 `our-schema`** | 三層組件合法性、`ContentHash` 不可變與多版本隔離、編制樹無環、想定零侵入校驗 | 1. **負向 Fail-Fast 測試集**（`tests/cli_and_manifest.rs`, `tests/template_bundle.rs`, `tests/org_and_catalog.rs`）：構造缺欄位、未知鍵、超過 32 作用器上限、懸空資源池、組織自環/跨陣營上級、SHA-256 篡改，斷言 100% 報錯攔截；<br>2. **`AC-033` 多版本並存測試**：同進程載入 `v1` 與 `v2` 驗證互不覆蓋；<br>3. **想定部署校驗測試**（`i18n_and_scenario_product_check.rs`）：驗證 `[[initial_entities]]` 引用不存在模板或對無通信設施設 `is_c2_anchor = true` 時立即攔截。 |
| **M3 `our-sim-kernel`** | `1x/10x/60x` 快進位級恆等、快照還原與 Fork、`ControlSlot` 斷鏈降級、PNT 漂移、多通道作用與 SSOT | 1. **多倍速與快照往返 `proptest`**（`tests/exit_criteria_1_2b.rs`）：亂序指令 + 暫停 + 快進下逐拍 `state_hash` 與 `FactEvent` 100% 相等，任意第 `K` 步快照恢復續跑至 `K+M` 零差異；<br>2. **山體遮擋中繼、電磁斷鏈與慣導漂移**（`tests/exit_criteria_1_2c.rs`）：實證 `EM_JAMMING` 壓斷中繼同拍無跳變切回 `OnboardAI` 並永久攔截舊租約包；<br>3. **四模態感知、8 通道毀傷、母子載機與組織聚合 SSOT 對拍**（`tests/exit_criteria_1_2d.rs`, `benches/scale_1_2d.rs`）：驗證 `aggregate_org_summary` 與底層 ECS 遍歷恆等，記錄 `1k/5k/10k` 單核耗時曲線。 |
| **M4a `our-session-net`** | 三語言協議黃金字節、8 維權限 ACL、`AC-027` 零洩漏、槽位並發互斥、背壓快照重同步、1+16 弱網壓測 | 1. **Rust / C++20 / Python 黃金字節對拍**（`tests/cross_lang_golden.rs`）：驗證 56B `StateFrame` 與 Protobuf 信封跨語言零字節分歧；<br>2. **單機自動拉起與專屬 PEM 房握手**（`tests/local_autolaunch_loop.rs`, `tests/auth_and_permissions_1_3b1.rs`）：校驗令牌權限與越權指令攔截；<br>3. **`AC-027` 越權與遮擋滲透測試**（`tests/anti_leakage_1_3b2.rs`）：掃描原始下行報文字節，斷言零洩漏被遮擋或敵方真實 `EntityId` 與精確座標，並攔截同陣營偽造 `lease_token`；<br>4. **槽位搶佔、租約超時與慢客端 `Snapshot Resync`**（`tests/concurrency_resync_1_3b3.rs`）：驗證慢客端觸發重同步時絕不阻塞健康客端；<br>5. **`1 Host + 16 Guest` 5% 丟包 + 80ms 抖動 + 強殺重連壓測**（`tests/stress_16_guests_1_3b4.rs`）與 **`CoverageMerge` 陣營隔離投影測試**（`tests/coverage_merge_1_3c1.rs`）。 |
| **M4b `our-debug-2d`** | 表現層零權威、`PresentationTime` 只讀凍結追平、`500ms` 自動續租、`>2x` 接管守衛、雙語包對等、完整試玩閉環 | 1. **無頭會話凍結追平與 `EntityKey` 隔離測試**（`tests/headless_session_1_3c2.rs`）：驗證凍結期間後台持續收包、解凍瞬間追平最新拍，且 `Track #1` 絕不覆寫 `Unit #1`；<br>2. **ENU 畫布可逆投影、心跳續租與干擾斷鏈測試**（`tests/ux_symbology_1_3c3.rs`）：實證 `500 ms` 後台心跳跨越 `800 ms` 租約超時保持人工控制，注入干擾後秒級回退 `OnboardAI`；<br>3. **雙語包對等與開箱想定零侵入啟動測試**（`tests/i18n_and_scenario_product_check.rs`）：驗證 `zh-TW`/`en-US` 鍵與佔位符 100% 對等，以及 `joint_sandbox_demo.toml` 開局自動生成 7 實體、防空環形孔洞包絡與敵方航跡；<br>4. **端到端完整試玩閉環測試**（`tests/playable_loop_1_3c4.rs`）：串聯集群偵察 -> 凍結與 `4x` 接管回退守衛 -> 人工飛控 -> 強電磁斷鏈 -> 警報下鑽書籤 -> 恢復重接與雙通道打擊 -> 釋放返回。 |
| **M5 `our-asset-stream`** *(二期)* | 異步 Range 拉取、磁碟 LRU 配額、`A0/A1` 缺失降級 | 啟動本地限速與隨機 `404/500` 資產伺服器高頻跨洲跳轉，斷言主線程零卡頓、快取不超配額、損壞資產 SHA-256 攔截並穩定降級 `A0/A1`。 |
| **M6 `our-viewport`** *(二期)* | `Cesium -> Filament` 橋接、浮動原點 `1m` 無抖動、3D 交戰包線球冠 | 遠距軌道至地面 `1 m` 旋轉測試驗證無頂點抖動與 Apple Silicon Metal `60+ FPS`；斷開或修改渲染參數驗證服務端 `state_hash` 零變化。 |
| **M7 `our-replay-sdk`** *(1.4)* | 滾動歷史拖拽回看、時間線 `Fork` 隔離、慢速/崩潰 Agent 容錯、無頭批量評測 | 在線房間開啟 `16x` 獨立 `ReplayTime` 拖拽與 `Fork` 驗證原房間步頻與 `state_hash` 零波動；外部 Python Agent 阻塞 `2s` 或崩潰時自動由 `OnboardAI` 兜底。 |

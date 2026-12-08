# our-sim-kernel (M3)

OUR 專案的無頭確定性權威模擬內核（僅單向依賴 `M1: our-spatial` 與 `M2: our-schema`，對網路與表現層零感知）。

## 職責邊界（節點 `1.2b`）

1. **步驟 `1.2b.1`（已落實）：`hecs` 組件化世界骨架、`SessionClock` 與規範化 `state_hash`**
   - `SessionClock`：嚴格區分權威 `fixed_dt_ms`（不可變微步長）與宿主步進速率（`0x / 1x / Nx` 倍速調整與 CPU 上限平滑節流絕不改寫 `Δt_fixed`）；
   - Layer 0 正交 `hecs` 運行時組件集：`IdentityComponent`、`TransformComponent`、`KinematicsStateComponent`、`IntegrityComponent`、`PostureComponent`、`ResourcePoolSet`、`SignaturesComponent`、`CommsRuntimeComponent`、`SensorMountSet`、`EffectorSlotSet`、`ControlSlotSet`、`CarrierBayComponent`、`EmbarkedInComponent` 與 `PropertyBag`；
   - `SimWorld::spawn_entity` 按 `EntityTemplate::ComponentBundle` 精準掛載實際擁有的組件（無 God Struct，靜態雷達站零 `KinematicsStateComponent`），並以 `BTreeMap<EntityId, hecs::Entity>` 維持嚴格升序實例索引；
   - `SimWorld::compute_state_hash` 僅對規範領域狀態計算 `SHA-256`（剔除宿主倍速/暫停標誌與 `hecs` 內部句柄，保障雙端與快照還原完全一致）。
2. **步驟 `1.2b.2`（已落實）：單寫者 8 階段確定性流水線與 Stage 4 積分/地形/索引重建**
   - `SimWorld::submit_input`：`target_tick <= current_tick`（陳舊指令）與重複 `(target_tick, client_seq, source_entity_id)` 嚴格 Fail-Fast；
   - `SimWorld::step_one_tick` 與 `step_wall_frame`：嚴格依 `Stage 0..=7` 順序單寫者執行，Stage 0 按 `(target_tick, client_seq, source_entity_id)` 確定性收斂排序，Stage 1 顯式上報 `RejectedCommand`（絕不靜默吞掉無效目標），Stage 4 按 `EntityId` 嚴格升序跳過 `EmbarkedInComponent`、推進 `PostureComponent` 部署倒數、`EffectorSlotRuntime` 冷卻與 `ResourcePoolState` 再生、調用 `our_spatial::step_kinematics_with_env` 完成地形貼地約束並上報 `missing_dem_tiles`（`AC-030`），最終重建 `SpatialIndex3d` 並計算 `state_hash`。
3. **步驟 `1.2b.3`（已落實）：`FactEvent` 雙序號錄製與 `WorldSnapshot` 二進位序列化/恢復**
   - `FactEvent`：不可變事實事件（`SyncTier × EventSourceKind × FactPayload`），以嚴格單調 `(tick, seq_in_tick)` 編號，分別透過 `drain_fact_events()` 與 `TickReport.events` 輸出 `EntitySpawned`、`MotionIntentApplied`、`CommandRejected`、`DeployCompleted` 與 `MissingDemTile`；
   - `WorldSnapshot`：零克隆流式 `postcard` 二進位檢查點（`OURSNAP1` 前導封裝、`format_version`、`tick`、`fixed_dt_ms`、`next_entity_id`、`scenario_hash`、`state_hash`、`serialized_ecs`），恢復時強制驗證目錄指紋、實體 ID 單調性、搭載關係一致性、重建 `SpatialIndex3d` 並以 `SnapshotStateHashMismatch` 杜絕任何狀態竄改。
4. **步驟 `1.2b.4`（已落實）：`1.2b` 出口基準測試與節點驗收收口**
   - `tests/exit_criteria_1_2b.rs`：透過多組隨機 `proptest`（覆蓋極區/跨日界線/山脊/海洋水下/GEO 軌道與靜態雷達）驗證 `1x / 10x / 60x` + 亂序輸入與途中暫停下的逐拍 `state_hash` 與 `FactEvent` 流 100% 一致，並驗證任意檢查點 `K` 導出二進位快照還原續跑 `K+M` 及時間線 `Fork` 隔離不干擾。

## 職責邊界（節點 `1.2c`：控制接管、通信中繼與 PNT 漂移）

1. **步驟 `1.2c.1`（已落實）：`Stage 2` 物理通信承載連通圖與多跳中繼評估**
   - 嚴格分離物理通信承載（`RadioRf / Satcom / FreeSpaceOptical / UnderwaterAcoustic`）與邏輯數據鏈，結合 `SpatialIndex3d` 球域篩選與 `EnvProvider::query_los` 地形/地球曲率/氣水介面 3D 通視遮擋判定；
   - 支援同陣營 `is_c2_anchor` 指揮錨點與水面/空中 `Satcom` 直連上行作為 `0` 跳源頭，沿 `is_relay_capable` 節點執行確定性多源最優路徑搜索（嚴格受 `max_relay_hops`、`EmconLevel`、`jamming_ratio` 與 `COMMS/POWER` 分系統健康度約束），自動更新 `LinkState`、`active_relay_hops`、`rtt_ms`、`effective_bandwidth_bps` 並發出 `CommsLinkChanged` 事實事件。
2. **步驟 `1.2c.2`（已落實）：`ControlSlot` 四類控制主體租約互斥鎖與斷鏈降級狀態機**
   - 槽位級別（`(EntityId, slot_id)`）互斥鎖：支援複合載具多席位並行接管（區分 `drives_kinematics` 主駕槽與任務載荷槽）、`HumanRemote` 搶佔 `SimulatedOperatorAI` 並於主動釋放時無縫交還新單調 `lease_token`、同級並發搶佔確定性駁回（`SlotAlreadyLocked`）；
   - `Stage 2 -> Stage 3` 零跳變斷鏈與看門狗超時降級：一旦物理鏈路 `Lost`、載具入艙或心跳逾時（`lease_timeout_ticks`），立即吊銷舊 `lease_token` 回退 `OnboardAI / ScriptedBot`、平穩歸零暫態轉向/俯仰輸入而不重置座標與速度，並永久攔截斷鏈前積壓的舊遙控包（`InvalidOrExpiredLease`）。
3. **步驟 `1.2c.3`（已落實）：PNT / GNSS 導航拒止與慣導漂移累積模型**
   - `Stage 2` 結合地形/水下遮蔽（`EnvSample::gnss_available`）、分區 `gnss_denial_zones`、局部電磁壓制（`jamming_ratio >= 0.40`）與供能健康度即時判定 `gnss_locked` 並發出 `GnssLockChanged` 事件；
   - `Stage 4`（`pnt.rs`）以零超越函數、`EntityId` 確定性水平切面 IMU 偏置向量累積 `gnss_drift_offset_ecef`（`gnss_drift_error_m`）並驅動真實航跡橫向偏離，支援開啟視覺/地形匹配（`SetVisualMatching`，受 `POWER | SENSOR` 分系統健康與環境能見度約束）或重獲衛星鎖定時無跳變平滑收斂修正。
4. **步驟 `1.2c.4`（已落實）：`1.2c` 出口基準驗收測試套件**
   - `tests/exit_criteria_1_2c.rs`：端到端驗證山體遮擋下經高空中繼維持雙槽位 `HumanRemote` 租約、`EM_JAMMING` 壓斷中繼後同拍零跳變回退 `OnboardAI / ScriptedBot` 並永久攔截歷史舊包、無地形匹配載具於 GNSS 拒止區累積 `gnss_drift_error_m` 與恢復收斂，並以隨機 `proptest` 驗證跨 `1x / 10x / 60x`、亂序輸入、`WorldSnapshot` 還原與分叉 `Fork` 的逐拍完全一致性。

## 職責邊界（節點 `1.2d`：感知 `TrackTable`、多通道作用、任務動詞與母子載機）

1. **步驟 `1.2d.1`（已落實）：`Stage 5` 多模態感知與 per-faction 防洩漏 `TrackTable`**
   - 覆蓋 `ActiveRadar`、`ElectroOpticalIr`、`PassiveEsm`、`Acoustic` 四模態物理探測（`SpatialIndex3d` 預篩 + `within_fov_cone` + `EnvProvider::query_los` 地形/曲率/氣水邊界遮蔽 + 能見度/電子干擾/水聲衰減）；
   - 落實輻射暴露對稱性（`EMCON_ALPHA` 全靜默清零被動 ESM 暴露；`EMCON_DELTA` 主動雷達與通信暴露招致超視距被動測向與多站交叉定位收斂）、`PostureState::Stealth` 特徵與巡航節流壓制（新增 `KernelCommand::SetPosture`）、誘餌識別解除（`DecoyEmitterSpec` 遠距偽裝與近距多源/光電揭穿 `TrackDecoyUnmasked`）、通信斷鏈禁傳共享航跡，以及防洩漏投影視圖 `ProjectedTrackObservation`（非 `Actual` 僅輸出單調 `track_id` 嚴禁洩漏真實 `EntityId`）納入 `state_hash` 與 `WorldSnapshot`。
2. **步驟 `1.2d.2`（已落實）：`Stage 6` 多通道作用、抽象彈道、AOE 持續場與 Layer 1a 規則**
   - 新增 `KernelCommand::TriggerEffector`（含 `DeployingInProgress` 阻塞展開期觸發、資源扣減、冷卻讀秒、`WeaponsHold` 攔截有害通道與 `TrackId` 防洩漏瞄準）；
   - 覆蓋 `DirectLine` 通視直射、`TrajectoryInstance` 抽象彈道（`StraightLine / BallisticArc / GuidedCruise / TerminalDive`）與 `ActiveEffectVolume` 週期場（`Sphere / Cylinder / ConeSector`）；
   - 統一結算 8 類基礎通道 × `ResistanceMapping`（`KINETIC_STRUCTURAL`、`THERMAL_BLAST`、`EM_JAMMING`、`SENSOR_DAZZLE`、`C2_CYBER_DISRUPT`、`MOBILITY_IMPAIR`、`AREA_DENIAL_HAZARD`、`RESOURCE_SUPPLY`）及自定義擴展通道對 `SubsystemMask`、`suppression_ratio`、IHL 保護目標審計（`IhlAuditAlert`）與 Layer 1a `BehaviorSpec` 聲明式規則（`DeclarativeRuleTriggered`）的裁決，全程納入 `state_hash` 與 `WorldSnapshot`。
3. **步驟 `1.2d.3`（已落實）：任務動詞、`TDL` 偵打交接與 `CarrierBay` 母子載機閉環**
   - `TaskOrderComponent` 與 `KernelCommand::MissionTask`（支援對 `entity_ids` 與 `OrgHierarchy` 子樹分發 `TaskVerb`，在 `Stage 3` 端側 `OnboardAI / ScriptedBot` 自主導航，並全程納入 `state_hash` 與 `WorldSnapshot`）；
   - `KernelCommand::SetTdlMemberships` 與 `DesignateTarget`（同時校驗物理 `LinkState != Lost` 與共享邏輯 `TDL` 密鑰網，實證隔離斷網後遙控照常而偵打交接駁回 `TdlNetworkIsolated`）；
   - `KernelCommand::EmbarkControl` 動態出艙釋放與靠泊回收（檢驗 `allowed_domains`、艙位容量、回收距與即時 `EntityEmbarked` 租約降級，全程維持子機 `EntityId` 與狀態連續）。
4. **步驟 `1.2d.4`（已落實）：`1.2d` 出口基準驗收套件、SSOT 對拍與單核規模性能曲線**
   - `SimWorld::aggregate_org_summary`（`OrgAggregateSummary`）：零緩存冗餘，單一事實源直接由底層 ECS 實體推導組織子樹生存/損毀/在艙/受創數、平均健康比、資源池總和與在網存活質心；
   - `tests/exit_criteria_1_2d.rs`：整合驗證 `Stealth / Deploying` 阻塞、母艦釋放回收與 `EntityEmbarked` 吊銷遙控、`TDL` 偵打交接、8 通道 `SubsystemMask` 毀傷、`IhlAuditAlert`、Layer 1a 聲明式規則、`OrgHierarchy` 100% SSOT 對拍，以及跨 `1x / 10x / 60x`、亂序輸入、暫停、`WorldSnapshot` 還原與 `Fork` 隔離的 `proptest`；
   - `benches/scale_1_2d.rs`（`cargo bench --offline -p our-sim-kernel --bench scale_1_2d`）：Criterion 單核 `--release` 實測 `1,000 / 5,000 / 10,000` 活躍實體全 8 階段步進延遲（`4.962 ms -> 88.448 ms -> 347.02 ms/tick`，實證指出固定戰區密度下全頻 `20 Hz` 雙向 LOS 幾何掃描呈 $O(N^2)$ 瓶頸，高密度大軍團倍速上限與分頻優化須依此算術約束）。

## 職責邊界（節點 `1.4a.0`：導演干預 `Stage 1` 確定性收斂與審計底座）

1. **步驟 `1.4a.0`（已落實）：運行期導演指令全量入列、`committed_inputs` 暴露與安全撤除**
   - 將全部運行期白方干預原語（`DirectorSpawnEntity`、`DirectorDespawnEntity`、`DirectorSetEntityJamming`、`DirectorSetSubsystemDamage`、`SetGnssDenialZone`、`ClearGnssDenialZone`）統一收斂至 `Stage 0 -> Stage 1` 確定性流水線執行，若 `Stage 1` 發生實體增刪則立即同步刷新 `SpatialIndex3d` 供同拍 `Stage 2` 通信中繼評估；
   - `TickReport.committed_inputs` 原樣記錄當步經 `Stage 0` 定序提交之全量 `KernelInputEnvelope`，並強制產出攜帶白方 `reason` 的 `FactPayload::DirectorAudit`（`EventSourceKind::Director`）與 `EntityDespawned`（同步清理 `CarrierBayComponent`、`fired_behavior_rules` 與各陣營 `TrackTable` 引用，保障任意拍 `WorldSnapshot` 導出還原零懸垂引用）；
   - `SimWorld::apply_prestart_director_command` 僅限 `current_tick == 0 && is_paused` 開房預部署期複用同一套 Canonical 執行邏輯，一旦 `tick > 0` 或解凍即 Fail-Fast 拒絕（`PrestartSetupForbidden`）。
2. **步驟 `1.4a.0b`（已落實）：C2 命令下行與態勢反饋上行的物理延遲及斷鏈中斷閉環**
   - `Stage 2` 擴展單向廣播下行可達性（`downlink_rx_available` / `downlink_one_way_ms`，含強干擾 ARQ 重傳延遲膨脹與 `EMCON_BRAVO` 靜默接聽 / `EMCON_ALPHA` 守聽喚醒矩陣）；
   - 引入內核在途下行命令佇列 `in_flight_c2_commands`（高延遲衛通/水聲/重干擾鏈路發出 `CommandDispatched`，信號飛行途中若鏈路被切斷則發出 `CommandDeliveryFailed`）以及上行遙測在途佇列 `in_flight_uplink_reports` + 陣營最後已知友軍態勢快照 `last_c2_reports`，全數納入 `compute_state_hash` 與 `WorldSnapshot`。
3. **步驟 `1.4b.0`（已落實）：外部機載 `OnboardAI` 獨立槽位綁定、看門狗降級與本機感測器查詢**
   - `ControlSlotRuntime` 新增與遠程 `active_lease` 正交並存的 `onboard_ai_lease`（`SNAPSHOT_FORMAT_VERSION = 3`）：支援 `AcquireOnboardAiLease / ReleaseOnboardAiLease / OnboardAiHeartbeat / OnboardAiSlotInput`，零遠程 C2 鏈路延遲且不受 `LinkState::Lost` / `EMCON_ALPHA` 阻斷，遠程席位持鎖時退居熱備、斷鏈瞬間無縫接管；一旦外部機載進程心跳超時或斷連，立即吊銷令牌並確定性降級 `OnboardAI -> ScriptedBot`；
   - `SimWorld::project_onboard_sensor_contacts` 複用 `Stage 5` 單感測器物理探測模型（零修改 `TrackTable` 與 `state_hash`），並以 256-bit 房間鹽值雜湊生成穩定不透明 `track_or_entity_id`（`AC-027`）。

## 驗證方法

```bash
cargo test -p our-sim-kernel
cargo bench -p our-sim-kernel --bench scale_1_2d
cargo clippy --workspace --all-targets -- -D warnings
```

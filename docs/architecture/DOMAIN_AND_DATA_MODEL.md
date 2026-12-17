# OUR 靜態領域建模、類圖與核心數據結構規範

本文件從**靜態維度（DDD 限界上下文、UML 類圖與核心數據結構）**對整個系統進行結構化解構，作為 [REQUIREMENTS.md](../design/REQUIREMENTS.md) 與 [ARCHITECTURE.md](ARCHITECTURE.md) 落地為具體源碼與 `proto/` 契約的直接藍圖。

---

## 一、限界上下文總覽（Bounded Context Map）

整個系統由 7 個職責正交的限界上下文組成，真相流與表現流嚴格單向流動：

```mermaid
flowchart LR
    C1["C1: 空間與權威環境 (Spatial & Env)"]
    C2["C2: 開放目錄與內容模板 (Open Catalog)"]
    C3["C3: 權威世界真相與作用引擎 (Sim Truth)"]
    C4["C4: 組織與控制權限 (Org & C2 Control)"]
    C5["C5: 分層訂閱與觀測投影 (Sync & Observation)"]
    C6["C6: 會話時鐘與復盤分叉 (Clock & Replay)"]
    C7["C7: 純裝飾性表現與資產流送 (Presentation)"]

    C1 --> C3
    C2 --> C3
    C4 --> C3
    C3 --> C5
    C4 --> C5
    C3 --> C6
    C5 --> C7
    C2 --> C7
```

---

## 二、開放擴展的邊界回答：底層規範後，上層是否只是組合？

**結論：約 90% 的日常擴展（新單位、新軍標、新多維度殺傷/干擾、新空間表達）可以純粹靠「底層原語組合 + 聲明式配置」完成；但剩餘 ~10% 的「全新自主決策算法或複雜物理規律」不能硬塞進靜態組合表，必須交由可插拔規則/行為掛點承接。**

為兼顧無限擴展與 KISS 原則，系統劃定嚴格的**三層擴展契約**：
1. **靜態組合可解決的（100% 數據驅動，無需寫代碼）**：
   - **作戰單位組合**：從 Layer 0 原語庫選配「機動包線 + 結構分系統掩碼 + 通用資源槽 + 感測器 + 通信節點 + 作用器 + 控制槽位 + 攝像頭掛點」；
   - **軍標符號組合**：由正交語義座標（勢力框 × 空間域 × 編制層級 × 職能代碼 × 實時狀態修飾 × 不確定性）動態繪製；
   - **多性質作用與毀傷組合**：任意新武器/干擾源/工程裝備只需在配置中組合「投射幾何（直射/彈道/AOE 體積/持續場）× 作用通道向量（動能/熱爆/電磁干擾/光電致盲/C2 斷鏈/機動癱瘓/區域封鎖/正向補給）× 目標抗性映射表」；
   - **視覺與範圍表現組合**：組合 `A0–A5` 資源綁定與 `CoverageMergePolicy`（範圍合併策略）。
2. **聲明式規則可解決的（Layer 1a 條件-效果表）**：
   - 簡單門檻觸發（如低電量自動返航、ROE 授權開火條件、進入禁區觸發 IHL 審計警報）。
3. **必須留給可插拔腳本/進程的（Layer 1b `wasmtime` / Agent SDK）**：
   - 複雜無人集群協同編隊算法、多階段欺騙博弈邏輯、非線性自定義物理規則——**拒絕把 JSON/YAML 寫成難讀的圖靈完備編程語言**，將邏輯複雜度留給真正的代碼/沙箱模組。

---

## 三、靜態領域模型與核心類圖

### 3.1 開放目錄、組件化實體與三層能力架構（ECS Component-Based Composition）

底層能力與基礎屬性可窮舉為有限正交的 **Layer 0 基礎組件（Atomic Components）**；一切作戰單位（無人機、無人艇、潛航器、防空雷達、固定指揮所、中繼衛星、誘餌、彈藥或民用設施）皆透過 `EntityTemplate` 的 `ComponentBundle` **聲明式組合**而成，在 `hecs` 內核中僅掛載該實體實際擁有的組件，不設單一「全能大結構體（God Struct）」。

```mermaid
classDiagram
    class EntityTemplate {
        +ContentHash template_hash
        +TemplateId logical_id
        +u32 version
        +ProvenanceMeta provenance
        +ComponentBundle components
        +BehaviorSpec behavior_spec
        +PresentationSpec presentation_spec
    }

    class ComponentBundle {
        +IdentitySpec identity
        +Option_TransformSpec transform
        +Option_KinematicsSpec kinematics
        +Option_IntegritySpec integrity
        +Option_PostureSpec posture
        +Option_CommsSpec comms
        +List_SensorSpec sensors
        +List_EffectorSpec effectors
        +List_ResourcePoolSpec resources
        +List_ControlSlotSpec control_slots
        +Option_CarrierBaySpec carrier_bay
        +PropertyBag default_props
    }

    class EntityHandle {
        +u64 entity_id
        +hecs_Entity ecs_handle
    }

    class IdentityComponent {
        +u64 entity_id
        +ContentHash template_hash
        +FactionId faction_id
        +ProtectedStatus protected_tag
        +ProvenanceKind provenance
    }

    class TransformECEF {
        +SpaceZoneId space_zone
        +f64_x3 pos_ecef
        +f32_x4 ori_quat
    }

    class KinematicsComponent {
        +MobilityDomain domain
        +f64_x3 vel_ecef
        +f32_x3 ang_vel
        +KinematicEnvelope envelope
    }

    class StructuralIntegrity {
        +f32 overall_ratio
        +SubsystemMask subsystem_flags
        +Map_ChannelId_Resistance resistance_profile
    }

    class PostureComponent {
        +PostureState posture
        +u32 deploy_remaining_ticks
        +f32 suppression_ratio
    }

    class ResourcePoolSet {
        +Map_ResourceId_ResourcePool pools
    }

    class ResourcePool {
        +ResourceId id
        +f32 current
        +f32 max
        +f32 regen_per_sec
    }

    class SensorMount {
        +SlotId id
        +SensorDomain domain
        +f32 max_range_m
        +f32 fov_rad
        +f32 min_detectable_sig
        +bool active_emitter
    }

    class CarrierBayComponent {
        +u32 capacity
        +List_u64 embarked_children
    }

    class EmbarkedInComponent {
        +u64 parent_entity_id
    }

    class PropertyBag {
        +Map_AttrId_PropValue values
    }

    EntityTemplate "1" --> "0..*" EntityHandle : spawns
    EntityTemplate *-- ComponentBundle
    EntityHandle o-- IdentityComponent : mandatory
    EntityHandle o-- TransformECEF : spatial
    EntityHandle o-- KinematicsComponent : optional
    EntityHandle o-- StructuralIntegrity : optional
    EntityHandle o-- PostureComponent : optional
    EntityHandle o-- ResourcePoolSet : optional
    EntityHandle o-- SensorMount : optional 0..N
    EntityHandle o-- CarrierBayComponent : optional
    EntityHandle o-- EmbarkedInComponent : optional
    EntityHandle o-- PropertyBag : optional
    ResourcePoolSet *-- ResourcePool
```

- **組件化組合與系統正交原則（Systems match Component Tuples）**：
  - 運動積分系統僅迭代擁有 `(TransformECEF, KinematicsComponent)` 且無 `EmbarkedInComponent` 的實體；靜態要地/雷達站僅掛載 `TransformECEF` 而無 `KinematicsComponent`，零冗餘運算；
  - 感測系統僅迭代 `(TransformECEF, Vec<SensorMount>)`（可選讀取 `PostureComponent` 與 `CommsNode.emcon_silent`）；
  - 每個原子基礎行為只依賴明確的組件子集，上層任意新單位只需在 `ComponentBundle` 中勾選與參數化對應基礎組件即可生成，無需修改內核代碼。
- **關鍵數據不變量**：
  - `EntityTemplate` 一經發布並計算 `ContentHash (SHA-256)` 即不可變；同一引擎進程內同時運行 `v1` 與 `v2` 實體實例互不干擾（滿足 `AC-033`）。
  - `SubsystemMask`（位掩碼）至少分離 5 類正交分系統損毀狀態：`MOBILITY`（機動）、`SENSOR`（感知）、`COMMS`（通信）、`EFFECTOR`（作用器）、`POWER`（供能）——**不搞單一血條一刀切**。
  - `SensorMount` 與實體輻射特徵同時涵蓋電磁（主動雷達/通信輻射）、光電/紅外（受天氣能見度約束）與**聲學（`SensorDomain::Acoustic`，涵蓋水下聲吶與大氣被動聲紋陣列及本機 `AcousticSignature`）**；表現層的 3D 空間音頻資源（`AudioProfileSpec`）則嚴格歸屬 `PresentationSpec`，與內核聲學感知徹底分離。

---

### 3.2 多性質作用/殺傷、彈道、AOE 與範圍合併模型

本模型同時覆蓋「火力覆蓋範圍合併」、「抽象彈道與著彈示意」、「AOE 體積/持續場」與「多性質毀傷擴展」：

```mermaid
classDiagram
    class EffectorSlot {
        +SlotId id
        +EffectDeliveryKind delivery
        +EffectChannelVector channels
        +CoverageSpec coverage
        +ResourceCost cost_per_use
        +u32 cooldown_ticks
    }

    class EffectChannelVector {
        +List_ChannelContribution items
    }

    class ChannelContribution {
        +EffectChannelId channel
        +f32 base_magnitude
        +FalloffCurve falloff
    }

    class TrajectorySpec {
        +u64 trajectory_id
        +u64 source_entity
        +TrajectoryProfileKind profile
        +f64_x3 launch_ecef
        +f64_x3 target_ecef
        +u64 launch_tick
        +u64 eta_tick
        +ImpactZone impact_zone
    }

    class ImpactZone {
        +f64_x3 center_ecef
        +f32 semi_major_m
        +f32 semi_minor_m
        +f32 orientation_rad
    }

    class ActiveEffectVolume {
        +u64 volume_id
        +FactionId owner_faction
        +SpatialVolume geometry
        +EffectChannelVector channels
        +u64 expire_tick
        +u32 pulse_interval_ticks
    }

    class SpatialVolume {
        <<enumeration>>
        Sphere
        Cylinder
        ConeSector
        PolygonPrism
        ScalarFieldGrid
    }

    class CoverageMergePolicy {
        +MergeGroupKey group_by
        +MergeAlgorithm algo
        +AltitudeSliceBand band
    }

    EffectorSlot *-- EffectChannelVector
    EffectChannelVector *-- ChannelContribution
    EffectorSlot ..> TrajectorySpec : spawns
    EffectorSlot ..> ActiveEffectVolume : spawns
    TrajectorySpec *-- ImpactZone
    ActiveEffectVolume *-- SpatialVolume
    ActiveEffectVolume *-- EffectChannelVector
```

#### 核心分類字典設計
1. **`EffectChannelId`（開放註冊的作用/殺傷性質字典，內置基礎正交軸）**：
   - `KINETIC_STRUCTURAL`：物理結構破壞（扣減 `overall_ratio` 及隨機/定向分系統損傷）；
   - `THERMAL_BLAST`：熱輻射/衝擊波面效應（對軟目標與暴露感測器加權）；
   - `EM_JAMMING`：電磁壓制干擾（壓縮目標 `CommsNode.bandwidth_bps`、升高丟包/觸發斷鏈、降低雷達探測信噪比）；
   - `SENSOR_DAZZLE`：光學/紅外致盲或致眩（短時/永久致盲 `SENSOR` 分系統）；
   - `C2_CYBER_DISRUPT`：指管與數據鏈擾斷（影響 `ControlSlot` 遠程租約穩定性與命令延遲）；
   - `MOBILITY_IMPAIR`：非致命機動牽制/失能（鎖死推進或降低包線上限，如網捕/電磁脈衝/反跑道封鎖）；
   - `AREA_DENIAL_HAZARD`：持續區域封鎖/環境危險場（在場內按 `pulse_interval_ticks` 週期結算損耗或禁入警告）；
   - `RESOURCE_SUPPLY`：正向後勤/能源補給與搶修（恢復 `ResourcePool` 與 `SubsystemMask`）。
   - *擴展方式*：創作者只需在 `M2 Schema` 新增一個 `ChannelId` 與對應的目標 `ResistanceMapping`（影響哪個 `SubsystemFlags` / `PropertyBag` / `ResourcePool`），即可派生新型非致命或特殊效果，無需改動結算循環。
2. **`TrajectorySpec`（非涉密抽象彈道與投射表達）**：
   - 支援 `StraightLine`（直射/雷射）、`BallisticArc`（拋物線彈道）、`GuidedCruise`（巡航航跡）、`TerminalDive`（俯衝末端）四類純運動學幾何輪廓，結合起始/落點 ECEF 與飛行時間輸出確定性位置插值與 `ImpactZone`（著彈誤差橢圓示意），不包含任何現實涉密火控解算。
3. **`CoverageMergePolicy`（覆蓋範圍合併規則）**：
   - 在大規模沙盤中，同陣營、同性質的多個重疊覆蓋範圍（防空火力網、雷達探測網、通信中繼覆蓋圈、電子干擾區）若直接繪製幾百個交錯圓圈會導致視覺災難。
   - 系統按 `MergeGroupKey = (FactionId, CoverageKind, ChannelId, AltitudeSliceBand)` 自動進行空間合併：
     - **戰術幾何合併（`PolygonBooleanUnion`）**：投影至局部切平面對重疊圓/扇區/多邊形求布爾聯集，輸出乾淨的外輪廓與內孔洞多邊形（用於火力網、禁飛區、探測覆蓋邊界）；
     - **密集場強等值合併（`FieldIsoContour`）**：當重疊源超過閾值或需表達疊加強度時（如多重電磁干擾強度場、通訊信噪比場），寫入局部 2D/3D 網格並提取等值線（Iso-contour）。
   - *權威邊界*：**範圍合併屬於 `Sync/Presentation` 層的聚合計算，不改寫底層每個獨立實體的真實探測與作用半徑**。

---

### 3.3 組織、指揮控制槽位與四類控制主體模型

```mermaid
classDiagram
    class OrgNode {
        +OrgId org_id
        +FactionId faction_id
        +String name
        +EchelonLevel echelon
        +Option_OrgId parent_org
        +List_u64 direct_members
        +RoEPolicy roe
    }

    class ControlSlot {
        +SlotId slot_id
        +BotProfileId fallback_bot_id
        +Option_Identifier onboard_ai_id
        +bool allow_remote_takeover
        +bool drives_kinematics
        +ActiveControlMode active_mode
        +Option_ControlLease active_lease
        +Option_u64 standby_operator_session_id
        +Option_ControlLease onboard_ai_lease
    }

    class CommsNode {
        +LinkState link_state
        +bool is_c2_anchor
        +bool is_relay_capable
        +u8 active_relay_hops
        +u32 rtt_ms
        +bool downlink_rx_available
        +u32 downlink_one_way_ms
        +u64 bandwidth_bps
        +EmconLevel emcon_level
        +f32 gnss_drift_error_m
    }

    class InFlightC2Command {
        +u64 arrival_tick
        +u64 delivery_id
        +u64 client_seq
        +u64 source_entity_id
        +u64 target_entity_id
        +KernelCommand command
    }

    class FriendlyTelemetryReport {
        +u64 entity_id
        +FactionId faction_id
        +u64 reported_tick
        +Option_TransformECEF transform
        +f32 overall_ratio
        +Option_ActiveControlMode control_mode
        +Option_PostureState posture
    }

    class TaskOrder {
        +u64 order_id
        +TaskVerb verb
        +PostureState target_posture
        +RoEPolicy roe
        +Option_SpatialVolume area_or_corridor
        +Option_u64 designated_target_id
    }

    class LeaseToken {
        +UserId holder
        +ControlKind kind
        +u64 acquired_tick
        +u64 last_heartbeat_tick
    }

    class ActiveControlMode {
        <<enumeration>>
        ScriptedBot
        OnboardAI
        SimulatedOperatorAI
        HumanRemote
    }

    OrgNode "0..*" -- "0..*" EntityHandle : detached_membership
    ControlSlot *-- LeaseToken
    ControlSlot --> ActiveControlMode
    EntityHandle o-- ControlSlot : optional 0..N
    EntityHandle o-- CommsNode : optional
    EntityHandle o-- TaskOrder : optional executes
    CommsNode ..> InFlightC2Command : gates_downlink
    CommsNode ..> FriendlyTelemetryReport : gates_uplink
```

- **組織與空間解耦**：`OrgNode` 不持有物理座標；其展現位置由下屬存活成員的 ECEF 質心動態聚合得出。
- **控制降級與雙 AI 物理隔離不變量**：
  1. **遠程租約（`SimulatedOperatorAI` / `HumanRemote`）**：掛載於 `active_lease`，承受 C2 下行傳播延遲；一旦 `CommsNode.link_state == Lost`、進入母艦回收艙或心跳超時，自動吊銷遠程 `LeaseToken` 並回退至端側 `onboard_ai`（無則回退 `fallback_bot`）。
  2. **外部機載綁定（`OnboardAI`）**：掛載於獨立 `onboard_ai_lease`，與遠程 `active_lease` 正交並存（遠程持鎖期間退居熱備，斷鏈瞬間無縫接手）；僅接收本機自身狀態（含慣導漂移感知位置）與本機感測器直瞄航跡，零遠程鏈路延遲且不受 `LinkState::Lost` / `EMCON_ALPHA` 影響；一旦外部機載進程心跳超時或斷連，立即吊銷機載 `LeaseToken` 並降級至 `ScriptedBot`（`fallback_bot`）。

---

### 3.4 訂閱分層、資訊不確定性、軍標與戰術圖形模型

```mermaid
classDiagram
    class SubscriptionView {
        +SessionClientId client_id
        +FactionId viewer_faction
        +PermissionMask permissions
        +SyncTier sync_tier
        +BoundingSphereECEF focus_region
        +u32 max_bandwidth_kbps
    }

    class ObservedEntity {
        +u64 track_or_entity_id
        +InfoKind info_kind
        +ProvenanceKind provenance
        +u64 observed_tick
        +f32 confidence
        +TransformECEF est_transform
        +Option_ImpactZone pos_uncertainty
        +SymbolSpec symbol
        +ContentHash asset_template
    }

    class SymbolSpec {
        +SymbologyPackId pack_id
        +Affiliation affiliation
        +BattleDimension domain
        +EchelonLevel echelon
        +FunctionCode function_code
        +SymbolModifiers modifiers
    }

    class TacticalGraphic {
        +u64 graphic_id
        +LayerId layer_id
        +GraphicKind kind
        +SpatialVolumeOrPath geometry
        +Option_CoverageMergePolicy merge_policy
        +InfoKind info_kind
        +PermissionMask visibility
    }

    class TrackTable {
        +FactionId owner_faction
        +Map_u64_TrackRecord tracks
        +Map_u64_u64 entity_to_track_id
    }

    class TrackRecord {
        +u64 track_id
        +u64 truth_entity_id
        +InfoKind classification
        +u64 last_observed_tick
        +f32 confidence
        +TransformECEF est_transform
        +ImpactZone pos_uncertainty
    }

    SubscriptionView ..> TrackTable : reads_isolated_tracks
    TrackTable *-- TrackRecord
    SubscriptionView ..> ObservedEntity : filters_and_projects
    ObservedEntity *-- SymbolSpec
```

- **防作弊與 ID 隔離鐵律**：`TrackTable` 為每個陣營維護獨立單調的 `track_id`；當目標尚未精確識別（`InfoKind != Actual`）時，投影層只允許輸出 `TrackRecord.track_id`，**嚴禁洩漏底層真實 `EntityId`**。
- **四種「看不見」在投影管線中的精確表達**：
  1. 權限不足（`permissions` / `viewer_faction` 攔截）→ **不生成 `ObservedEntity`**（零數據洩漏）；
  2. 幾何遮擋（DEM 射線被地形阻擋）→ 未被他機中繼共享則不發現，或保留過期 `Historical` 殘影；
  3. 環境能見度衰減（霧/夜/水下）→ 縮短光電感測距離或降低 `confidence`；
  4. 資訊不確定性 → 以 `InfoKind::Observed / Estimated` + `pos_uncertainty` 誤差橢圓輸出，表現層自動渲染為虛線軍標框 + 置信橢圓。

---

### 3.5 時鐘、事實事件、滾動緩衝與跨進程契約模型

```mermaid
classDiagram
    class SessionClock {
        +u64 current_tick
        +f64 fixed_dt_sec
        +f32 requested_speed
        +f32 actual_speed
        +bool is_paused
    }

    class FactEvent {
        +u64 tick
        +u64 seq_in_tick
        +SyncTier min_tier
        +EventSource source
        +FactPayload payload
    }

    class WorldSnapshot {
        +u32 format_version
        +u64 tick
        +ContentHash state_hash
        +ContentHash scenario_hash
        +bytes serialized_c2_transit
        +bytes serialized_ecs
    }

    class TickReport {
        +u64 tick
        +ContentHash state_hash
        +List_KernelInputEnvelope committed_inputs
        +List_FactEvent events
        +List_CommandRejection rejections
    }

    class RollingReplayBuffer {
        +u32 snapshot_interval_ticks
        +Ring_WorldSnapshot checkpoints
        +Log_FactEvent event_stream
        +Log_KernelInputEnvelope input_stream
    }

    class ScenarioTriggerSpec {
        +Identifier trigger_id
        +bool repeatable
        +u32 cooldown_ticks
        +ScenarioCondition condition
        +List_ScenarioAction actions
    }

    RollingReplayBuffer *-- WorldSnapshot
    RollingReplayBuffer *-- FactEvent
    TickReport *-- FactEvent
    ScenarioTriggerSpec ..> FactEvent : emits_rule_events
```

- **單步已提交輸入閉環（`TickReport.committed_inputs`）**：所有玩家指令、槽位租約操作與白方 `DirectorIntervention` 統一收斂為可序列化的 `KernelInputEnvelope`，在 `Stage 0` 定序後原樣記錄於當步 `TickReport.committed_inputs`，確保從任意前置 `WorldSnapshot(K)` 注入 `committed_inputs(K+1..=N)` 重演時，`state_hash` 與 `FactEvent` 序列 100% 逐位一致。

- **確定性狀態雜湊計算規則（`state_hash`）**：
  - 所有集合按 `EntityId` / `VolumeId` / `OrgId` 升序遍歷；
  - 浮點數強制經確定性規範化（`-0.0` 歸一為 `+0.0`）後按小端 IEEE-754 位模式（`to_bits()`）餵入 SHA-256 / BLAKE3；
  - `PresentationTime`、`ReplayTime` 與客戶端鏡頭狀態**絕不進入 `state_hash`**。

---

### 3.6 3D 表現視口與聲明式 UI 靜態類模型（M6 `our-viewport`）

第二期 `our-viewport` 嚴格透過「符號隔離邊界（`our_cesium_tiles`）+ 唯一 RHI 封裝（`FilamentContext`）+ 唯一聲明式 UI 橋（`RmlUiFilamentBridge`）」組織跨平台渲染對象模型：

```mermaid
classDiagram
    class FilamentContext {
        +BackendChoice active_backend
        +create_windowed(handle, backend) FilamentContext
        +create_headless(w, h, backend) FilamentContext
        +load_material(filename) Material*
        +render_views(views) bool
        +render_and_capture_rgba8(views, w, h) CapturedFrameRgba8
    }

    class QualityPresetSpec {
        +GraphicsQualityPreset preset
        +u8 csm_cascades
        +u32 shadow_map_size
        +u8 msaa_samples
        +bool taa_enabled
        +bool ssao_use_gtao
    }

    class PlanetaryGlobeScene {
        +PlanetaryCameraState camera_state
        +PlanetarySunState sun_state
        +GraphicsQualityPreset quality_preset
        +tick_and_update(dt) TilesetFrameStats
        +set_quality_preset(preset, flush) PresetSwitchMetrics
        +view() View*
    }

    class CesiumTilesetBridge {
        <<our_cesium_tiles SHARED Allowlist>>
        +create(config, callbacks) CesiumTilesetBridge$
        +wgs84_geodetic_to_ecef(geodetic) EcefVec3$
        +wgs84_ecef_to_geodetic(ecef) Wgs84Geodetic$
        +decode_unit_glb_bytes(data, size) CpuDecodedUnitGlb$
        +update_view_and_load(view, dt, out) TilesetFrameStats
    }

    class QuicSessionBridge {
        <<our_quic_net SHARED Allowlist>>
        +connect(options) QuicSessionBridge$
        +connect_local_autolaunch(server_bin, scenario) QuicSessionBridge$
        +welcome() WireServerWelcome
        +drain_inbound(out_msgs, out_frames)
        +send_subscription(sub)
        +send_set_time_scale(pause, speed) u64
    }

    class EmbeddedServerProcess {
        <<our_quic_net SHARED Allowlist>>
        +spawn_local(server_bin, scenario) EmbeddedServerProcess$
        +ready_banner() ServerReadyBanner
        +shutdown()
    }

    class RmlUiFilamentBridge {
        +process_sdl_event(ev) bool
        +create_data_model(name) DataModelConstructor
        +load_and_show_document(rel_path) ElementDocument*
        +update_and_render()
        +clear_interaction_state()
        +view() View*
    }

    class ViewportHudController {
        +f32 max_sse
        +f32 sun_lon_deg
        +f32 sun_lat_deg
        +f32 sun_lux
        +bind_to_bridge(hud, backend_name)
        +consume_pending_net_cmd(net_coord, globe) bool
        +sync_globe_telemetry(globe, cam, net_coord, ui_sum, fps, ms, sw_ms, tracked)
    }

    class ViewportNetworkCoordinator {
        <<Mediator>>
        +ViewportConnectionPhase phase
        +start_and_bind(config, globe, argv0)
        +tick(globe, dt_real_sec)
        +shutdown(globe)
        +set_server_time_scale(pause, speed)
        +toggle_presentation_freeze()
        +retry_degraded_assets(globe)
    }

    class ViewportSessionState {
        +f64 real_time_elapsed_sec
        +u64 simulation_tick
        +f64 presentation_tick
        +u64 replay_tick
        +bool presentation_frozen
        +reset_from_welcome(welcome)
        +drain_and_advance(bridge, dt_real_sec)
        +update_asset_streaming_telemetry(summary)
        +poll_throttled_ui_summary(out) bool
    }

    class DynamicEntityLayer {
        +u32 active_space_zone_id
        +attach_unit_asset_streamer(bridge)
        +set_lod_policy(policy, eye_ecef)
        +sync_from_views(units, clusters, eye_ecef)
        +rebase_to_camera_eye(eye_ecef)
        +streaming_telemetry() DynamicAssetTelemetrySummary
    }

    class DiskAssetLruCache {
        <<our_cesium_tiles SHARED Allowlist>>
        +create(config) DiskAssetLruCache$
        +u64 quota_bytes
        +begin_write(expected_hash) StagingTransaction
        +put(expected_hash, bytes) CachePutResult
        +get(expected_hash) CacheGetResult
        +stats() DiskAssetCacheStats
    }

    class UnitAssetStreamBridge {
        <<our_cesium_tiles SHARED Allowlist>>
        +create(config) UnitAssetStreamBridge$
        +request_asset(hash, abort_token) u64
        +drain_completed(out_results) usize
        +stats() UnitAssetStreamStats
    }

    FilamentContext <.. PlanetaryGlobeScene : renders_into_Engine
    FilamentContext <.. RmlUiFilamentBridge : submits_ortho_View
    PlanetaryGlobeScene *-- CesiumTilesetBridge : isolated_tileset_stream
    PlanetaryGlobeScene *-- DynamicEntityLayer : f64_FloatingOrigin_A0_A5
    PlanetaryGlobeScene ..> QualityPresetSpec : applies_CSM_and_AA
    ViewportNetworkCoordinator *-- QuicSessionBridge : owns_C_NET_dual_channel
    ViewportNetworkCoordinator *-- ViewportSessionState : drives_four_clocks
    ViewportNetworkCoordinator *-- UnitAssetStreamBridge : binds_M5_streamer
    ViewportNetworkCoordinator ..> PlanetaryGlobeScene : syncs_AOI_and_entities
    ViewportSessionState ..> QuicSessionBridge : drains_Stream_and_StateFrame
    DynamicEntityLayer ..> ViewportSessionState : consumes_PresentedViews
    DynamicEntityLayer ..> UnitAssetStreamBridge : M5_Range_SingleFlight_decode
    UnitAssetStreamBridge *-- DiskAssetLruCache : atomic_SHA256_LRU_blobs
    RmlUiFilamentBridge ..> ViewportHudController : binds_DataModelHandle
    ViewportHudController ..> ViewportNetworkCoordinator : 12Hz_telemetry_and_cmds
    QuicSessionBridge *-- EmbeddedServerProcess : optional_local_mode_owner
```

---

## 四、模組靜態邊界與文件目錄約定

1. **倉庫內核層（`crates/`）**：嚴格遵守單向 DAG（[ARCHITECTURE.md §2](ARCHITECTURE.md#二模組依賴圖單向-dag)），下層不反向依賴上層。
2. **線協議層（`proto/`）**：
   - 控制與事件契約（`.proto`）：`ClientHello`、`SubscriptionUpdate`、`CommandEnvelope`（含 `PlayerCommand` / `AgentControlInput` / `DirectorIntervention`）、`FactEventBatch`、`ControlLeaseAck`、`ReplaySeekReq`；
   - 高頻批量運動狀態（`StateFrame`）：固定頭部 + 小端緊湊定長實體/聚合簇記錄數組（CI 三語言黃金字節對拍）。
3. **跨平台表現與本地化層（`crates/our-debug-2d/`、`viewport/`、`locales/`、`scenarios/`）**：
   - **第一期 2D 態勢沙盤（`crates/our-debug-2d/`）**：純 Rust `egui` 客戶端，分離無權威表現快照 `SandboxViewState`（支援 `PresentationTime` 只讀凍結與 `ViewBookmark` 書籤棧）與異步 QUIC 雙工橋 `DebugSessionBridge`（內置 `500 ms` 自動心跳續租）；
   - **第二期 3D 表現視口（`viewport/`）**：**C++20 + `Cesium Native v0.67.0` (`3D Tiles 1.1`) + `Google Filament v1.81.1`（原生 Metal / Vulkan）+ `RmlUi 6.2`（`FreeType`）+ `our_quic_net`（`ngtcp2` + `OpenSSL 3` + `Protobuf`）**；嚴格只讀消費 `ServerWelcome.template_catalog`、`ObservedEntity`、`StateFrame`、`TacticalGraphic` 與 `FactEvent`，透過符號隔離共享庫 `our_cesium_tiles` 異步流送行星地形與 `our_quic_net` 雙通道收發（兩者跨 `.dylib` 邊界均禁止拋出異常，統一走 `AbiStatus`），本地執行雙精度質心重定基與 `f64` 相機相對矩陣減算、`A0–A5` 資源佔位調度與單一聲明式 UI 渲染；
   - **跨語言共享語言包（`locales/*.toml`）**：雙端共讀 `zh-TW.toml` 與 `en-US.toml`，啟動時強制執行鍵集合與 `{placeholder}` 100% 對等校驗；
   - **零侵入產品化想定（`scenarios/*.toml` -> `CompiledScenario`）**：在不可變 `CatalogRegistry`（`templates` + `org_nodes`）基礎上正交聲明 `[initial_camera]` 與 `[[initial_entities]]` 開局經緯高部署，由 `our-schema-check` 統一校驗並由 `our-server` 於 `tick = 0` 原生實例化，**嚴禁在任何產品源碼中硬編碼測試座標或裝備 ID**。

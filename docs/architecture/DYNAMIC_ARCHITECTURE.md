# OUR 系統動態架構、執行流水線與交互時序規範

本文件從**動態維度（進程與執行緒拓撲、單步確定性流水線、核心狀態機與跨組件時序圖）**解構整套系統，與靜態建模文件 [DOMAIN_AND_DATA_MODEL.md](DOMAIN_AND_DATA_MODEL.md) 互為表裡。

---

## 一、進程與併發執行模型（Process & Threading Topology）

無論單機推演還是多人聯網，系統一律維持**雙進程 C/S 解耦拓撲**（單機時由客戶端拉起本地無頭 `our-server` 子進程並經本地迴環 `127.0.0.1` 連入）：

```mermaid
flowchart TB
    subgraph Server["our-server 進程 (Rust 無頭權威)"]
        S_NET["QUIC I/O 任務組 (tokio)"]
        S_SIM["唯一確定性主循環執行緒 (Single-Writer ECS Tick)"]
        S_AGENT["異步 Agent / Wasm 調度池"]
        S_PROJ["投影過濾與快照歸檔工作池 (SyncTier / CoverageMerge / ReplayBuffer)"]
        S_NET -->|"定序 Command / Input"| S_SIM
        S_AGENT -->|"帶 tick 標籤的非阻塞決策"| S_SIM
        S_SIM -->|"不可變 FactEvent + Truth Delta"| S_PROJ
        S_SIM -->|"本機感知切片"| S_AGENT
        S_PROJ -->|"按權限/層級裁剪之 StateFrame & EventBatch"| S_NET
    end

    subgraph Client["viewport 進程 (C++20 純表演表現層)"]
        C_NET["QUIC 雙通道隔離庫 our_quic_net (ngtcp2 + OpenSSL3 + Protobuf)"]
        C_ASSET["異步資源工作池 (Cesium Native + M5 HTTP Range + KTX2 解碼)"]
        C_RENDER["主渲染執行緒 (Google Filament + f64 相機相對矩陣 + RmlUi)"]
        C_NET -->|"ServerWelcome.template_catalog / StateFrame / FactEvent"| C_RENDER
        C_ASSET -->|"就緒網格 / 貼圖 / 回退 A0-A1 狀態"| C_RENDER
        C_RENDER -->|"Subscription / CommandEnvelope"| C_NET
    end

    S_NET <-->|"proto/ QUIC Stream + Datagram"| C_NET
```

### 關鍵併發設計鐵律
1. **模擬內核單寫者無鎖循環（Single-Writer Deterministic Loop）**：`S_SIM` 執行緒獨佔寫入 `hecs::World`，循環內**禁止任何阻塞式網路 I/O、磁碟寫入或外部鎖等待**。
2. **異步計算與確定性邊界分離**：外部 Python/LLM Agent 思考、重型 `CoverageMergePolicy` 多邊形聯集運算、磁碟 `WorldSnapshot` 壓縮與 `RollingReplayBuffer` 落盤全數移交 `S_AGENT` 與 `S_PROJ` 異步工作池，結果透過有界隊列在下一個 `tick` 邊界有序注入，確保主循環耗時可預測。

---

## 二、權威內核單步確定性流水線（Single-Tick Pipeline）

每推進一個固定邏輯微步長 `Δt_fixed`（如 `50 ms` 或 `100 ms`，嚴禁隨倍速放大），`our-sim-kernel` 嚴格按以下 **8 個階段** 順序執行：

```mermaid
flowchart TD
    T0["Stage 0: 時鐘推進與輸入收斂 (按 tick, client_seq, entity_id 嚴格排序)"]
    T1["Stage 1: 導演干預與本地席位解鎖裁決 (實體增刪即刷新空間索引)"]
    T2["Stage 2: 物理通信鏈路評估 + C2 下行在途佇列投遞與離散指令裁決"]
    T3["Stage 3: ControlSlot 仲裁與自治步進 (HumanRemote > SimulatedOp > OnboardAI > ScriptedBot)"]
    T4["Stage 4: 運動學積分、地形約束與彈道推進 (query_env + 重建 3D ECEF 空間索引)"]
    T5["Stage 5: 感知探測與目標跟蹤更新 (DEM 通視 LOS + 主動輻射暴露 -> TrackTable)"]
    T6["Stage 6: 多通道作用、AOE 場結算、Layer 1 規則與 C2 上行遙測在途投遞"]
    T7["Stage 7: 規範化 state_hash 計算、快照歸檔與防洩漏投影分發"]

    T0 --> T1 --> T2 --> T3 --> T4 --> T5 --> T6 --> T7
```

- **快進執行循環**：當請求倍速為 `Nx` 且未暫停時，外層步進器在單個現實幀週期內連續呼叫 `tick(Δt_fixed)` `K` 次；若實測 CPU 耗時超過預算上限，`actual_speed` 自動平滑下調但不跳步、不修改 `Δt_fixed`。
- **導演干預收斂鐵律（`Stage 1` 唯一入口）**：一切運行期 `DirectorInterventionCmd`（動態增刪實體 `spawn_entity` / `despawn_entity`、注入電磁干擾 `set_entity_jamming`、注入分系統故障 `set_subsystem_damage`、更新/清除 GNSS 拒止區 `set_gnss_denial_zone` / `clear_gnss_denial_zone`）必須統一轉換為 `KernelCommand` 進入 `Stage 0 -> Stage 1` 輸入隊列裁決（唯獨 `tick == 0` 開房暫停預部署態允許透過同一套 Canonical 執行器寫入 `tick = 0` 基準態，絕不回溯改寫任何已提交 `tick >= 1` 的狀態），並在當步 `TickReport.committed_inputs` 完整留存，同時強制產出帶 `EventSourceKind::Director` 與 `reason` 的 `director_audit` `FactEvent`（投影層僅對 `DIRECTING` 權限可見，零跨陣營 `EntityId` 洩漏）；若 `Stage 1` 發生實體增刪，立即重建 3D ECEF 空間索引供同一步 `Stage 2` 通信拓撲評估使用。

---

## 三、核心動態交互與狀態機

### 3.1 `ControlSlot` 四類控制主體切換與斷鏈降級狀態機

```mermaid
stateDiagram-v2
    [*] --> ScriptedBot : 實體初始化默認兜底
    ScriptedBot --> OnboardAI : 啟用機載自主算法
    OnboardAI --> SimulatedOperatorAI : 遠程席位申請租約且鏈路正常
    SimulatedOperatorAI --> HumanRemote : 真人點擊接管 ControlSlot (NBA/FIFA 切換)
    HumanRemote --> SimulatedOperatorAI : 真人釋放控制權交還模擬操作員
    HumanRemote --> OnboardAI : 主動釋放(無遠程AI) 或 CommsLost / LeaseTimeout
    SimulatedOperatorAI --> OnboardAI : CommsLost / EM_JAMMING 壓斷鏈路
    OnboardAI --> ScriptedBot : 機載 AI 異常 / Fuel 耗盡或無配置
    ScriptedBot --> HumanRemote : 鏈路正常時真人直接接管
```

- **不變量**：所有狀態轉移僅切換控制輸出源，絕不重置 `EntityId`、位置與速度向量；斷鏈恢復後必須重新申請 `LeaseToken`，不允許歷史斷鏈瞬間積壓的舊遙控包突變覆寫當前狀態。

---

### 3.2 C2 物理鏈路延遲/斷鏈、動態接管與雙模式異步外部 AI 運行時序

```mermaid
sequenceDiagram
    autonumber
    actor Player as 真人指揮/遙控 (Client)
    participant RemoteAI as 外部 SimulatedOperatorAI (後方席位)
    participant Net as our-session-net (QUIC 閘門/投影)
    participant Kernel as our-sim-kernel (8-Stage Loop)
    participant Onboard as 外部/內置 OnboardAI (前線機載端側)

    Note over Player,Kernel: 階段 A：高延遲鏈路命令在途飛行與中途斷鏈風險 (1.4a.0b)
    Player->>Net: 下達衛通/水聲編隊 MissionTask
    Net->>Kernel: Stage 1 計算單程物理延遲 Δticks -> 入列 in_flight_c2_commands
    Kernel-->>Net: FactEvent::CommandDispatched(arrival_tick)
    alt 信號抵達 arrival_tick 時下行仍可達
        Kernel->>Kernel: Stage 2b 投遞生效 -> MissionOrderAssigned
    else 信號飛行途中遭遇強 EM_JAMMING / 山體遮蔽斷鏈
        Kernel-->>Net: FactEvent::CommandDeliveryFailed(CommsLinkLost)
    end

    Note over RemoteAI,Onboard: 階段 B：雙模式外部 AI 正交並存與真人動態搶佔 (1.4b)
    Onboard->>Net: AcquireLease(UAV#3, role=ONBOARD_AI)
    Net->>Kernel: 綁定 onboard_ai_lease (僅下發本機感知 + 加鹽本機航跡)
    RemoteAI->>Net: AcquireLease(UAV#3, role=SIMULATED_OPERATOR_AI)
    Net->>Kernel: 授予遠程 active_lease (OnboardAI 自動退居心跳熱備)
    Player->>Net: 真人點擊接管 ControlSlot
    Kernel-->>Net: 搶佔為 HumanRemote (保存 RemoteAI 為 standby)

    Note over Kernel,Onboard: 階段 C：突遭電磁壓制斷鏈 -> 機載 AI 零延遲接力與上行態勢凍結
    Kernel->>Kernel: Stage 2 判定 CommsNode.link_state = Lost
    Kernel->>Kernel: Stage 3 吊銷遠程 active_lease -> 切換 ActiveControlMode::OnboardAI
    Kernel-->>Net: FactEvent::CommsLinkChanged(Lost) + ControlLeaseFallback(OnboardAI)
    Net-->>Player: 停止實時 StateFrame -> 凍結最後回傳位置並隨時間擴大誤差橢圓
    Onboard->>Net: 提交機載 ControlInput / SetPosture(Stealth)
    Net->>Kernel: 直通內部航電匯流排 (零 C2 延遲、不受斷鏈阻斷)

    opt 外部 OnboardAI 進程阻塞 > 2s 或崩潰斷連
        Kernel->>Kernel: Stage 3 看門狗吊銷 onboard_ai_lease -> 降級 ScriptedBot (時鐘零卡頓)
    end
```

---

### 3.3 多層級訂閱切換、範圍合併與 `A0–A5` 惰性流送時序

```mermaid
sequenceDiagram
    autonumber
    actor Viewer as 指揮員 / 觀察者
    participant Render as Filament 表現層 (Client)
    participant Asset as M5 資產與 Cesium 流送
    participant Server as our-server (Proj Worker)

    Viewer->>Render: 從軌道宏觀拉近至戰術編隊 (L_Strategic -> L_Tactical)
    Render->>Server: SubscriptionUpdate(sync_tier=L_Tactical, focus_bbox, layers)
    Server->>Server: 依 PermissionMask 過濾 + 計算 CoverageMergePolicy(多邊形聯集)
    Server-->>Render: ObservedEntity 批量 + MergedCoverage 多邊形 + A0 SymbolSpec
    Render->>Render: 立即以 A0 動態軍標符號與合併防空/感知範圍渲染(零阻塞)

    Viewer->>Render: 繼續聚焦至某型無人機外置攝像頭視角 (L_Unit)
    Render->>Server: SubscriptionUpdate(sync_tier=L_Unit, target_entity)
    Render->>Asset: 檢查本地 LRU 快取並異步拉取 TemplateHash 對應 glTF/KTX2
    alt 資產拉取成功並解壓就緒
        Asset-->>Render: 升級掛載 A5 高精模型與外置攝像頭掛點
    else 網路超時或資產缺失
        Asset-->>Render: 維持 A1 幾何代理盒 + A0 軍標並觸發 UI 缺失提示
    end
```

---

### 3.4 全 Host 實時推進與高層獨立 `ReplayTime / Fork` 滾動回看時序

```mermaid
sequenceDiagram
    autonumber
    participant Host as Host 實時 SimulationTime
    participant Buffer as RollingReplayBuffer
    actor Tactical as 前線操作員 (Live 1x)
    actor Commander as 軍團級指揮員 (ReplayTime)

    par 實時房間因果推進
        Host->>Tactical: 持續推送當前 tick 態勢與 FactEvent
        Host->>Buffer: 定期歸檔 WorldSnapshot + 全量 FactEvent 流
    and 高層指揮員獨立回看多戰場 (完全不影響 Live)
        Commander->>Buffer: 開啟滾動回看 (ReplaySeek: T-15min, speed=16x)
        Buffer-->>Commander: 載入最近前置 WorldSnapshot + 重演 FactEvent 流
        Note over Commander: 指揮員在獨立 ReplayTime 高倍速反復查看多個局部戰場動向
        opt 需要假設推演 ("如果從 T-10min 改派編隊會怎樣?")
            Commander->>Buffer: RequestFork(checkpoint_tick = T-10min)
            Buffer->>Host: 拉起全新隔離的 SessionInstance B (獨立房間與狀態)
        end
        Commander->>Host: 點擊 Catch-up 切回實時同步視角
    end
```

---

### 3.5 多通道作用、彈道與 AOE 結算動態流程

```mermaid
flowchart LR
    A["EffectorSlot 觸發並扣除 ResourcePool"] --> B{"投射幾何類型?"}
    B -->|"直射/瞬間光束"| C["立即 DEM LOS 與交點判定"]
    B -->|"抽象彈道 TrajectorySpec"| D["生成飛行實例 -> 每 tick 推進至 eta_tick 落點 ImpactZone"]
    B -->|"持續場/區域 AOE"| E["生成 ActiveEffectVolume -> 按 pulse_interval_ticks 週期掃描空間索引"]
    C & D & E --> F["遍歷範圍內目標計算距離衰減 FalloffCurve"]
    F --> G["ChannelContribution × 目標 ResistanceMapping"]
    G --> H["按通道分別更新: StructuralIntegrity / SubsystemMask / CommsNode / PropertyBag / ResourcePool"]
    H --> I["輸出不可變 FactEvent (含 BDA 不確定性投影給觀測者)"]
```

---

### 3.6 3D 表現視口單幀流水線：雙通道 QUIC、四頻時鐘、`f64` 浮點原點、`M5` 惰性流送與 `RmlUi` 正交合成時序（`2.1a–2.1b`）

```mermaid
sequenceDiagram
    autonumber
    actor User as 鍵鼠操作 / F12 面板交互
    participant SDL as SDL2 Event & HiDPI
    participant Hud as ViewportHudController & RmlUi
    participant Coord as ViewportNetworkCoordinator (Mediator)
    participant Quic as QuicSessionBridge (C_NET our_quic_net)
    participant State as ViewportSessionState (Four Clocks)
    participant Globe as PlanetaryGlobeScene & DynamicEntityLayer
    participant Stream as Cesium & UnitAssetStreamBridge (our_cesium_tiles)
    participant Filament as FilamentContext (Metal / Vulkan)

    User->>SDL: 鼠標點擊/拖拽/滾輪/熱鍵 (Space / [/] / P / F / R / F12)
    SDL->>Hud: process_sdl_event(按 drawable/logical 縮放座標)
    alt HUD 捕獲交互或觸發 net_cmd
        Hud->>Coord: consume_pending_net_cmd(Pause / 1x..16x / Freeze / Retry AC-030)
        Coord->>Quic: 非阻塞入隊 SetTimeScaleCmd (或不阻斷 C_NET 本地凍幀)
    else 未命中 UI 元素
        SDL->>Globe: 更新 WGS84 鏡頭錨點/斜距/俯仰角 (f64)
    end

    Coord->>Quic: drain_inbound() O(1) 交換可靠 Stream 與 56B StateFrame
    Quic-->>State: ingest_network_batch() + advance_clocks(dt_real_sec)
    Coord->>Quic: 按鏡頭高度/斜距節流發送 WireSubscriptionUpdate(Strategic..Unit + AOI)
    Coord->>Globe: sync_session_entities(State) [若啟用 F 跟隨則先鎖定單位最新 ECEF]
    Globe->>Stream: drain_completed() 消費已於工作線程打包好切線的 PBR .glb 與 3D Tiles
    Globe->>Filament: CPU f64 (pos_ecef - eye_ecef) -> mat4f 單次提交 (A0/A1/Streaming/A2..A5)
    Globe-->>State: update_asset_streaming_telemetry(A0..A5 + M5 LRU + AC-030)

    opt 達 12 Hz 節流週期或 AC-030 / DISCONNECTED 告警跳變
        State-->>Hud: poll_throttled_ui_summary() -> DirtyAllVariables()
    end
    Hud->>Hud: flush_deferred_destructions() + Context::Update() + Context::Render()
    Filament->>Filament: render_views({globe.view(), hud.view()}) 雙 View 正交合成
```

---

## 四、動態運行時硬性邊界與背壓策略（Backpressure & Fault Isolation）

1. **網路下行擁塞背壓**：
   - QUIC `Datagram`（高頻 `StateFrame`）只發最新幀快照，隊列滿時**直接丟棄舊運動幀**，嚴禁排隊積壓製造延遲雪崩；
   - QUIC `Stream`（可靠 `FactEvent` 與控制租約）積壓超過安全水位時，觸發「基準快照重同步（Snapshot Resync）」，一次性重置客戶端狀態後繼續增量流。
2. **表現層平滑與暫停隔離**：
   - 當某客戶端本地按下「表現層只讀暫停（凍結畫面仔細標註）」時，`PresentationTime` 停止推進，但背景 `C_NET` 仍正常接收並緩衝最新 `FactEvent` 與狀態；恢復播放時無縫追趕或留存於滾動復盤視角。
3. **資源取消風暴防護**：
   - 用戶快速拖拽地球跨洲跳轉時，所有已離開當前視錐與 `SyncTier` 的未完成 HTTP Range 資產請求立即觸發 `AbortToken` 取消，禁止過期資源擠佔頻寬與顯存。

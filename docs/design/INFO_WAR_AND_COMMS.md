# OUR 通信承載、數據鏈與信息戰（InfoWar）領域規範

本文件釐清 **物理通信、戰術數據鏈（TDL）與廣義信息戰（Information Warfare）** 在戰爭模擬沙盤中的層次關係、數據抽象與規則邊界，作為 [REQUIREMENTS.md](REQUIREMENTS.md) 與 [DOMAIN_AND_DATA_MODEL.md](../architecture/DOMAIN_AND_DATA_MODEL.md) 在信息域的專題細化。

> **合規聲明**：本文定義的所有電子戰、數據鏈、PNT 拒止與信息欺騙機制均為**抽象化模擬表達與教學性博弈規則**，不包含任何現實軍用數據鏈波形密碼、真實電子對抗頻譜參數或現實網路攻擊技術。

---

## 一、核心概念釐清：通信並不包含在數據鏈中

在架構與領域認知上，必須嚴格糾正「通信包含在數據鏈中」的誤解——**事實恰好相反：數據鏈（TDL）與語音/文本指揮通道是構建在「物理通信承載（Comms Bearer）」之上的邏輯網路層**：

```mermaid
flowchart BT
    L1["Layer 1: 物理通信承載與電磁頻譜 (Comms Bearer: RF/SATCOM/光通信/水聲)"]
    L2A["Layer 2a: 戰術數據鏈網路 (TDL: 機對機格式化態勢/Track/偵打交接/Mesh)"]
    L2B["Layer 2b: 指揮與控制通道 (C2: 遙控控制鏈路 ControlSlot / 語音與指令文本)"]
    L3["Layer 3: 信息域與認知作戰 (InfoWar: 情報融合/欺騙誘餌/電磁靜默/認知態勢)"]

    L1 --> L2A
    L1 --> L2B
    L2A --> L3
    L2B --> L3
```

| 層次 | 職責與物理本質 | 受哪些戰場因素制約 |
|---|---|---|
| **物理通信承載 (`CommsBearer`)** | 無線電頻段（UHF/SHF/Ka）、衛星轉發（SATCOM）、自由空間光通信、水下聲通信等物理傳輸通路。 | 發射功率、天線增益/方向性、視距地形遮擋（DEM LOS）、距離衰減、雨衰/環境噪聲、物理層 `EM_JAMMING` 壓制。 |
| **戰術數據鏈 (`TacticalDataLink / TDL`)** | 承載於物理層之上的機器間協議網路（如戰場共享網、蜂群自組網 Mesh、偵打引導鏈）；決定**「誰入網、何種更新頻率、共享哪些 `Track`」**。 | 入網授權密鑰/頻道組、TDMA/Mesh 帶寬容量上限、多跳中繼跳數（`active_relay_hops`）、`C2_CYBER_DISRUPT` 網路層擾斷。 |
| **C2 控制鏈路 (`ControlLink`)** | 承載後方席位（`HumanRemote` / `SimulatedOperatorAI`）對前線 `ControlSlot` 的實時遙控與圖傳回傳。 | 同時依賴物理連通性與足夠上/下行帶寬；對延遲高度敏感，斷鏈直接觸發端側 `OnboardAI` 接管。 |

---

## 二、信息戰（Information Warfare）五大抽象領域支柱

信息戰在本沙盤中貫穿「感知—傳輸—裁決—認知」全鏈路，抽象為五個可組合擴展的領域支柱：

### 2.1 電磁頻譜戰與輻射管控（EW & EMCON）
- **輻射暴露對稱性（Emission Exposure）**：凡是主動開啟雷達、主動聲吶或高功率通信/中繼發射機的單位，必然向周圍空間擴散特徵信號，可被敵方無源電子支援偵察（**ESM / ELINT**）在更遠距離發現並測向（三角交叉定位產生 `Observed` 誤差橢圓）。
- **四級電磁靜默管控（`EmconLevel`）**：
  - `EMCON_ALPHA`（全靜默）：禁用所有主動雷達與遠程發射，僅保留被動感知與端側 `OnboardAI` 運行（暴露風險最低，但無法接受後方遙控與上傳態勢）；
  - `EMCON_BRAVO`（有限接聽）：僅允許接收衛星/高空單向廣播，禁止上行回傳；
  - `EMCON_CHARLIE`（低截獲間歇爆發）：允許短脈衝 Burst 同步態勢與任務指令；
  - `EMCON_DELTA`（無限制）：全功率數據鏈、雷達與遙控開放。
- **壓制干擾（`EM_JAMMING`）**：向空間扇區或全向注入噪聲功率，壓低受影響範圍內的信噪比（SNR），按強度造成通信帶寬驟降、延遲飆升或鏈路中斷。

### 2.2 電磁誘餌與信號欺騙（Decoys & Spoofing）
- 支持在 `M2 Schema` 定義**電子誘餌/假目標載荷**（`DecoyEmitter`）：低成本無人機或漂浮浮標可模擬高價值艦艇/戰機/防空雷達的電磁與雷達散射特徵，在敵方感測器投影中產生 `InfoKind::Observed` 的虛假 `Track`（真身隱藏或伴隨，考驗敵方識別延遲與火力浪費）。

### 2.3 PNT 導航戰（GNSS Denial & Spoofing）
- **PNT 拒止**：大範圍強干擾屏蔽衛星導航信號時，失去外部定位源的無人載具只能依賴慣導推算，按 `gnss_drift_error_m` 隨時間累積認知座標偏差（除非單位具備視覺/地形匹配能力）。
- **PNT 誘導欺騙（抽象規則）**：高階電子戰單元可向未加密民用頻段目標發送偏移時間/位置偽信號，誘導敵方無保護無人機偏離預定航線或誤判禁飛區。

### 2.4 數據鏈與指管擾斷（`C2_CYBER_DISRUPT`）
- 區別於物理層無線電盲區，抽象表達對邏輯數據鏈網路的擾斷效應：
  - 節點入網失效（該節點從共享 `TDL` 網絡剔除，變成信息孤島）；
  - 指令注入延遲或帶寬搶佔（遠程席位操作摩擦急劇升高）；
  - **可識別性原則**：被 `C2_CYBER_DISRUPT` 孤立的單位本身物理完好，但與己方戰場態勢失去共享，極易引發誤判。

### 2.5 認知域與態勢透明度對抗（Cognitive & Information Presentation）
- 呼應 OPMSP 第 5.2 節 `Information Domain` 與 `Cognitive Domain`：
  - 沙盤支持將「虛假情報注入」、「戰場輿論/民用避險公告」與「過期/矛盾情報報告（`Reported / Conflicting`）」作為抽象事件呈現給指揮席位，讓高層指揮員在真假難辨的不確定態勢下進行博弈決策。

---

## 三、核心靜態結構掛點（無需大改內核）

```text
CommsNode (掛載於 EntityInstance)
├── bearers: SmallVec<[CommsBearerSpec; 2]>     // RF / SATCOM / Optical / Acoustic
├── tdl_memberships: SmallVec<[TdlNetId; 2]>    // 加入的戰術數據鏈邏輯網
├── emcon_level: EmconLevel                     // Alpha | Bravo | Charlie | Delta
├── is_relay_capable: bool
├── active_relay_hops: u8
├── rtt_ms / downlink_one_way_ms: u32           // 含光速/水聲傳播、Burst 幀化與干擾 ARQ 重傳膨脹
├── downlink_rx_available: bool                 // 單向廣播下行可達標誌（支撐 Bravo 靜默接聽與 Alpha 守聽喚醒）
├── gnss_locked: bool
├── gnss_drift_offset_ecef: [f64; 3]            // 本機自知座標與真實座標的累積偏移
└── link_state: Connected | Degraded | Lost
```

### 3.1 C2 命令下行與態勢反饋上行的物理延遲及中斷規則（`1.4a.0b`）

嚴禁讓遠程無線載具（掛載 `CommsNode` 且 `is_c2_anchor == false`）在斷鏈或高延遲介質下享有「瞬時穿牆指令」或「友軍上帝視角」：

1. **三類下行指令 × 四級 `EMCON` 接收矩陣**：
   - **雙向交互控制（`AcquireControlLease`、`ControlSlotInput`、`LeaseHeartbeat`、`DesignateTarget`）**：要求雙向鏈路在網（`link_state != Lost`，即 `Charlie | Delta`），斷鏈或靜默即駁回 `CommsLinkLost`；
   - **單向戰術指令廣播（`MissionTask`、`SetPosture`、`TriggerEffector`、`SetVisualMatching`、`SetTdlMemberships`、`SetLocalControlMode`、`EmbarkControl`）**：要求 `downlink_rx_available == true` 且 `emcon_level != Alpha`（允許 `Bravo` 單向靜默接聽改航，但 `Alpha` 全靜默隔離戰術數據機；注：內核端側無槽位直驅原語 `SetMotionIntent` 從不暴露於遠程網路協議，遠程席位搖桿輸入一律走 `ControlSlotInput` 雙向交互控制）；
   - **守聽信道喚醒（`SetEmconLevel`）**：要求物理波束可達（`downlink_rx_available == true`），若受地形遮擋、超距、強干擾（`>= 0.95`）或 `COMMS/POWER` 損毀阻斷，同樣無法喚醒並駁回 `CommsLinkLost`；
   - **有線回傳錨點（`is_c2_anchor == true`）或無無線組件固定設施**：只要供能完好（`overall_ratio > 0` 且無 `POWER` 損毀），與後方席位維持 `0 ms` 有線直連。
2. **在途飛行佇列與中途斷鏈丟包（`InFlightC2Command`）**：
   - 單程離散延遲拍數按物理傳播與干擾 ARQ 重傳耗時計算：
     $$\Delta \text{ticks} = \left\lfloor \frac{\text{one\_way\_ms} + \Delta t_{\text{fixed}} / 2}{\Delta t_{\text{fixed}}} \right\rfloor$$
   - 近距視距無線電（`one_way_ms ~ 1 ms < 25 ms`）當拍生效（$\Delta \text{ticks} = 0$）；GEO 衛通（`125 ms` $\rightarrow 3$ 拍）、多跳干擾重傳鏈路與水下聲學鏈路（`1,500 m/s`，數公里即數十至上百拍）進入 `in_flight_c2_commands` 佇列並發出 `command_dispatched`；
   - 當抵達 `arrival_tick` 時再次校驗目標下行可達性：若信號飛行途中遭遇強電磁壓制或地形遮蔽斷鏈，指令投遞失敗並向指揮席發出 `command_delivery_failed`（全部在途狀態納入 `state_hash` 與 `WorldSnapshot`）。
3. **友軍上行遙測延遲與失聯凍結（`FriendlyTelemetryReport`）**：
   - 前線無線單位僅在雙向上行開通（`link_state != Lost`）時按單程延遲向後方 C2 上報自身狀態（`last_c2_reports` + `in_flight_uplink_reports`）；
   - 一旦失聯或進入 `Alpha / Bravo` 禁發態，後方非白方席位：① 停止接收該單位的高頻 `StateFrame` 運動報文、本機產生的戰損/狀態 `FactEvent`（如 `entity_damaged`）及實時感測覆蓋圈；② 態勢圖上該友軍轉為虛線 `Estimated` / `Historical` 框，位置與血量嚴格凍結在斷鏈前最後一次成功回傳值（`observed_tick = reported_tick`），並隨失聯時長擴大慣導外推誤差圓（`ImpactZone`），直至恢復通聯重新回傳。

---

## 四、信息戰與數據鏈關鍵驗證方法（自動化測試基準）

1. **EMCON 暴露對拍測試**：將單位切換為 `EMCON_ALPHA`（全靜默），驗證敵方 ESM 感測器探測率為 0；切換為 `EMCON_DELTA` 發射雷達後，敵方被動 ESM 立即在超視距位置生成帶交叉誤差橢圓的 `Observed` 輻射源軌跡。
2. **數據鏈與物理鏈分離測試**：切斷兩架無人機共享的 `TDL` 網路密鑰（`C2_CYBER_DISRUPT`）但保持各自與後方基地的 `CommsBearer` 完好，驗證兩機各自仍可被後方遙控，但停止共享彼此發現的目標 `Track`（`Sensor-to-Shooter` 中斷）。
3. **誘餌欺騙與 BDA 識別測試**：投放模擬大型水面艦電磁特徵的無人誘餌，驗證敵方遠距感測先將其標記為低置信度 `Observed` 高價值目標，待近距光電/多源確認後才修正標籤為誘餌並更新 `confidence`。
4. **GNSS 拒止漂移測試**：對無視覺匹配能力的無人機開啟區域 GNSS 拒止，驗證其真實 ECEF 座標按慣導漂移逐漸偏離目標航線，開啟視覺匹配或飛出干擾區後漂移停止或修正。

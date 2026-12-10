# 多域戰鬥單位譜系、軍標字典與 3D 資產規範（Combat Units & 3D Asset Standard）

本文件補全並統一 **OUR (Open Unmanned waR)** 業務策劃（[REQUIREMENTS.md](REQUIREMENTS.md)、[FUNCTIONAL_MINDMAP.md](FUNCTIONAL_MINDMAP.md §2.2)）與領域數據契約（[DOMAIN_AND_DATA_MODEL.md](../architecture/DOMAIN_AND_DATA_MODEL.md)）之間關於**具體戰鬥單位譜系、軍標符號字典、3D 模型（`.glb / KTX2`）幾何與掛點標準**的完整規格。

> **現狀與邊界聲明（誠實實證）**：
> - `M2: our-schema` 與 `M3: our-sim-kernel` 已完整交付支撐全部下列單位的 **Layer 0 原子組件**（`MobilityDomain::{Air, Ground, Surface, Subsurface, Space}`、`SensorDomain` 4 模態、`CommsBearerKind` 4 承載、`EffectChannelId` 8 通道、`CarrierBaySpec`、`DecoyEmitterSpec`、`ProtectedStatus`、`BehaviorSpec`）。
> - 目前倉庫內的 [scenarios/joint_sandbox_demo.toml](../../scenarios/joint_sandbox_demo.toml) 僅包含 5 個驗證用最小原型模板（偵察無人機、察打/電戰無人機、防空飛彈車、固定預警雷達、野戰醫院）；**完整多域標準裝備目錄（`catalogs/open_reference_v1/`）、`WRA` 武器釋放授權矩陣執行器、以及 `M5` 3D `.glb / KTX2` 參考單位資產包**已正式納入 [ROADMAP.md](../architecture/ROADMAP.md) 各對應階段並附可自動化檢驗之出口標準。

---

## 一、官方開放參考多域戰鬥與保障單位譜系（`catalogs/open_reference_v1/`）

所有單位嚴禁使用「God Struct 兵種硬編碼」，一律由 `ComponentBundle` 組合而成；`logical_id` 統一採用 `our:<domain>/<archetype>` 命名空間，且全數強制標註 `ProvenanceKind`（公開可查參考構型採用 `FictionalParam` 並附 SPDX 授權聲明）。

### 1.1 空中域（`MobilityDomain::Air`）

| `logical_id` | 職能定位 | 關鍵 Layer 0 組件組合 | 預設 `function_code` | 典型 `ControlSlot` 與自主行為 |
|---|---|---|---|---|
| `our:air/recon_relay_uav` | 中空長航時偵察與數據鏈中繼無人機 | `Kinematics(Air)` + `Sensors(EO/IR, PassiveESM)` + `Comms(RadioRF + Satcom, is_relay_capable=true, max_relay_hops=3)` + `Posture(Stealth/Combat)` | `AIR/UAV/RECON` | `flight_control` + `payload_gimbal`；支持 `ReconZone` / `RelayOrbit`，斷鏈時依 `OnboardAI` 維持安全高度盤旋中繼 |
| `our:air/strike_ew_uav` | 察打一體暨伴隨電戰無人機 | `Kinematics(Air)` + `Sensors(EO/IR, ActiveRadar)` + `Effectors(Trajectory::GuidedCruise[KINETIC/THERMAL], PersistentVolume[EM_JAMMING])` + `ResourcePool(munitions, battery)` | `AIR/UAV/STRIKE` | `flight_control` + `weapons`；支持 `DesignateTargetCmd` 偵打交接與 `JamSuppress` |
| `our:air/loitering_fpv` | 低成本巡飛彈 / FPV 蜂群單體 | `Kinematics(Air)`（高過載高機動）+ `Sensors(EO/IR)` + `Effectors(Trajectory::TerminalDive, self_destruct_on_hit)` + `Signatures`（低 RCS，高近距聲紋 `acoustic_sig`） | `AIR/MUNITION/LOITER` | `flight_control`；受限單程電池資源池，`ResourceRatioBelow` 觸發強制接敵或安全自毀 |
| `our:air/decoy_uav` | 電磁與雷達假目標誘餌機 | `Kinematics(Air)` + `Signatures(decoy_emitter: spoofed_rcs_m2=18.0, spoofed_em_emission=0.95, spoofed_function_code="AIR/FIGHTER/MULTI")` + `Comms(RadioRF)` | `AIR/UAV/DECOY` | `flight_control`；誘騙敵方 `TrackTable` 呈現高價值偽目標，消耗無 `WRA` 過濾的敵方防空彈藥 |
| `our:air/aew_relay_aircraft` | 高空大功率預警與戰區指管中繼平台 | `Kinematics(Air)` + `Sensors(ActiveRadar 250km+, PassiveESM)` + `Comms(RadioRF + Satcom + FSO, max_relay_hops=4)` + 多個 `CameraMount` | `AIR/AEW/RELAY` | `flight_control` + `battle_management`；戰役級態勢樞紐，高主動輻射特徵，需護航（`Escort`） |

### 1.2 地面域（`MobilityDomain::Ground`）

| `logical_id` | 職能定位 | 關鍵 Layer 0 組件組合 | 預設 `function_code` | 典型 `ControlSlot` 與自主行為 |
|---|---|---|---|---|
| `our:ground/ugv_recon_strike` | 輪式/履帶多用途無人戰車 | `Kinematics(Ground)` + `Sensors(EO/IR, Acoustic)` + `Effectors(DirectLine/Trajectory[KINETIC], 煙霧/遮蔽)` + `Posture(Transit/Combat/Stealth)` | `GND/UGV/COMBAT` | `drive_helm` + `turret_weapons`；嚴格受地表高程與坡度/水體約束 |
| `our:ground/sam_battery_mobile` | 機動中遠程防空系統 | `Kinematics(Ground)` + `Posture(Deploying: deploy_transition_ticks=60)` + `Sensors(ActiveRadar)` + `Effectors(Trajectory::GuidedCruise[KINETIC/THERMAL])` + `ResourcePool(interceptors)` | `GND/AD/SAM` | `drive_helm` + `fire_control`；`Deploying` 過渡期鎖閉發射；受 `WRA` 條令約束防止誤耗攔截彈於誘餌機 |
| `our:ground/ew_radar_static` | 固定式遠程預警與干擾站 | **省略 `KinematicsSpec`**（靜止建築）+ `Sensors(ActiveRadar, PassiveESM)` + `Effectors(ConeSector[EM_JAMMING, SENSOR_DAZZLE])` + `Integrity` | `GND/EW/RADAR` | `radar_ops`；純防禦/感知節點，可注入分系統毀傷（`SENSOR` / `POWER` 軸）驗證局部癱瘓 |
| `our:ground/mobile_c2_gcs` | 機動野戰指揮車 / 無人機地面控制站（`C2 Anchor`） | `Kinematics(Ground)` + `Comms(RadioRF + Satcom, is_relay_capable=true)` + `Posture(Deploying)` | `GND/C2/HQ` | `drive_helm`；以 `is_c2_anchor = true` 生成，失去或斷網將切斷所屬直連單元的遠程遙控 |
| `our:ground/logistics_ugv` | 工程搶修與前線彈藥/電源補給無人車 | `Kinematics(Ground)` + `Effectors(DirectLine[RESOURCE_SUPPLY])` + `ResourcePool(cargo_munitions, repair_kit)` | `GND/CSS/SUPPLY` | `drive_helm` + `supply_rig`；透過 `EffectChannelId::RESOURCE_SUPPLY` 恢復友軍彈藥與修復 `SubsystemMask` |

### 1.3 海面域（`MobilityDomain::Surface`）與水下域（`MobilityDomain::Subsurface`）

| `logical_id` | 職能定位 | 關鍵 Layer 0 組件組合 | 預設 `function_code` | 典型 `ControlSlot` 與自主行為 |
|---|---|---|---|---|
| `our:surface/usv_interceptor` | 高速無人自殺/攔截艇（蜂群） | `Kinematics(Surface)`（強制貼合 `water_surface_alt_m`）+ `Sensors(EO/IR, ActiveRadar)` + `Effectors(DirectLine/TerminalDive)` + `Signatures(低 RCS)` | `SEA/USV/STRIKE` | `helm` + `weapons`；水面飽和突擊或海岸封控 |
| `our:surface/usv_drone_carrier` | 無人海空兩棲母艦（搭載平台） | `Kinematics(Surface)` + `CarrierBaySpec(capacity=6, allowed_domains=[Air, Surface, Subsurface])` + `Comms(Satcom + RadioRF + UnderwaterAcoustic)` + `Sensors` | `SEA/USV/CARRIER` | `helm` + `deck_ops`；支持 `EmbarkControlCmd` 釋放出艙獨立作戰與歸建回收補給 |
| `our:subsurface/uuv_recon_strike` | 自主水下潛航器 | `Kinematics(Subsurface)`（允許水下負高程與深度機動）+ `Sensors(Acoustic)` + `Comms(UnderwaterAcoustic)` + `Posture(Stealth)` + `Effectors(Trajectory[KINETIC])` | `SUB/UUV/RECON` | `helm`；高延遲水聲通信、`EMCON_ALPHA` 靜音潛航時被動聲紋特徵顯著收縮 |
| `our:subsurface/sonar_buoy` | 空投/艦佈被動聲吶浮標 | 靜態懸浮或低速漂流（`Kinematics(Subsurface)` 微包線）+ `Sensors(Acoustic 360°)` + `Comms(RadioRF)` + `ResourcePool(battery)` | `SUB/SENSOR/SONOBUOY` | 純自治（`allow_remote_takeover=false`），電池耗盡自動失效 |

### 1.4 太空/軌道域（`MobilityDomain::Space`）與受保護民用目標（`ProtectedStatus`）

| `logical_id` | 職能定位 | 關鍵 Layer 0 組件組合 | 預設 `function_code` | 典型 `ControlSlot` 與自主行為 |
|---|---|---|---|---|
| `our:space/leo_isr_relay_sat` | 近地軌道光電偵察與通信中繼衛星 | `Kinematics(Space)`（無氣動阻尼）+ `Sensors(EO/IR, PassiveESM)` + `Comms(Satcom + FreeSpaceOptical, is_relay_capable=true)` | `SPC/SAT/RELAY_ISR` | 軌道週期性過境提供跨洲際高 RTT 中繼鏈路與廣域掃描 |
| `our:civilian/hospital_clinic` | 受國際人道法（IHL）保護醫療設施 | `IdentitySpec(protected_status=MedicalUnit)` + `TransformSpec` + `IntegritySpec`（無任何 `EffectorSpec`） | `CIV/MED/HOSPITAL` | 無遙控槽；任何陣營向其落彈或施放危害場必觸發高優先級 `IhlViolationWarning` 審計事件 |
| `our:civilian/merchant_vessel` | 中立民用商船 / 基礎設施載體 | `IdentitySpec(protected_status=CivilianPopulation)` + `Kinematics(Surface)` + `Comms(RadioRF)` | `CIV/SEA/MERCHANT` | 依預定航線 `MoveWaypoints` 航行，作為戰場附帶毀傷與目標甄別測試樣本 |

---

## 二、武器釋放授權矩陣（WRA）與交戰規則（ROE）級聯契約

對齊 [REQUIREMENTS.md §2.3](REQUIREMENTS.md#二戰爭模擬沙盤核心領域需求) 與 `our-schema` 字典：

1. **ROE（能不能打）**：由 `RoEPolicy::{WeaponsFree, WeaponsTightAuthorized, WeaponsHold}` 控制開火前提與交戰授權。
2. **WRA（對誰用什麼彈、打多少）**：為解決「防空陣地將昂貴攔截彈浪費在廉價誘餌機/FPV 蜂群」的結構性問題，在 `BehaviorSpec` 中定義 `WeaponReleaseRule`（按目標推測域 `BattleDimension`、最低跟蹤置信度 `min_confidence`、目標價值等級與允許動用的 `effector_slot_id`、最大射程比例 `max_range_ratio`、單輪齊射上限 `salvo_count`）。
3. **實施排程**：`WRA` 結構體驗證與內核自治開火裁決將在 [ROADMAP.md](../architecture/ROADMAP.md) 階段 `2.2` 前的內核擴展子步中落地（詳見路線圖），不以未實作功能冒充已實作。

---

## 三、統一 `function_code` 軍標字典（`pack_id = "our_app6_v1"`）

`our-debug-2d`（2D `egui` 向量圖符）與 `our-viewport`（3D/HUD `A0` 軍標與 `SymbolSpec` 紋理/字形圖集）**必須共享同一份數據驅動 `function_code` 前綴階層規範**，禁止客戶端硬編碼個別單位名稱：

- **格式**：`<DIM>/<CLASS>/<ROLE>`（全部大寫 ASCII，符合 `our_schema::Identifier` 規則）：
  - `AIR/UAV/*`（`RECON`, `STRIKE`, `DECOY`, `RELAY`）、`AIR/MUNITION/LOITER`、`AIR/AEW/RELAY`
  - `GND/UGV/*`（`COMBAT`, `RECON`）、`GND/AD/SAM`、`GND/EW/RADAR`、`GND/C2/HQ`、`GND/CSS/SUPPLY`
  - `SEA/USV/*`（`STRIKE`, `CARRIER`）、`SUB/UUV/*`（`RECON`, `STRIKE`）、`SUB/SENSOR/SONOBUOY`
  - `SPC/SAT/RELAY_ISR`
  - `CIV/MED/HOSPITAL`、`CIV/SEA/MERCHANT`、`CIV/INFRA/POWER`
- **未知碼退化原則（Graceful Generic Glyph）**：若創作者自定義全新 `function_code`（例如 `AIR/UAV/WEATHER`）而當前軍標包未收錄該葉節點圖符，視口依前綴逐級回退繪製上級類別幾何框與 `BattleDimension` 基底徽標，並將葉節點字串原文顯示於標籤（嚴禁空白或崩潰）。

---

## 四、3D 單位資產（`glTF 2.0 / .glb + KTX2`）座標系、尺度與純表演活動節點規範

所有 `M5` 單體 3D 資產與外置攝像頭掛點（`CameraMountSpec`）必須嚴格遵守以下幾何契約，以確保**客戶端零世界權威**且不同創作者／AI 生成之模型可直接掛載：

### 4.1 嚴格右手座標變換（`glTF 2.0` <-> OpenUR `FLU` 機體局部座標）

- **OpenUR 內核機體座標系（`FLU`）**：`+X` 為機頭前向（Forward）、`+Y` 為左舷（Left）、`+Z` 為上方（Up）。
- **glTF 2.0 標準局部座標系**：`+Y` 為上方（Up）、`+Z` 為機頭前向（Forward）、`+X` 為左舷（Left）。
- **純旋轉映射矩陣 $R_{\text{gltf}\to\text{FLU}}$（行列式 $\det = +1$，零鏡像翻轉）**：
  $$\mathbf{p}_{\text{FLU}} = \begin{bmatrix} x_F \\ y_L \\ z_U \end{bmatrix} = \begin{bmatrix} 0 & 0 & 1 \\ 1 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix} \begin{bmatrix} x_{\text{gltf}} \\ y_{\text{gltf}} \\ z_{\text{gltf}} \end{bmatrix}, \quad \mathbf{p}_{\text{gltf}} = \begin{bmatrix} y_L \\ z_U \\ x_F \end{bmatrix}$$
  - 所有 `CameraMountSpec.offset_body_flu_m = [x_F, y_L, z_U]` 掛點位置與 `proxy_box_half_extents_m = [hx_F, hy_L, hz_U]` 代理盒半尺寸，均在 FLU 下定義並經同一矩陣映射至 Filament 局部場景節點。

### 4.2 尺度、原點錨定與 `A0–A5` LOD 預算

| 規範維度 | 硬性標準 |
|---|---|
| **單位尺度** | `1.0 glTF unit = 1.0 meter`（嚴禁厘米/毫米縮放因子遺留於 Root Node） |
| **原點（Origin / Pivot）** | **地面/海面單位**：模型最底端接地面/水線中心 `y_gltf = 0.0`（對齊地表/海面）；**空中/水下/軌道單位**：幾何中心/質心 `[0, 0, 0]` |
| **包絡一致性** | `.glb` 主網格包圍盒半尺寸須與 `PresentationSpec.proxy_box_half_extents_m` 在各軸誤差 `<= ±10%`（防止 `A1` 代理盒切換至 `A2–A5` 模型時畫面突跳） |
| **材質與紋理** | PBR Metallic-Roughness；基礎色/法線/ORM 優先編碼為 `KTX2 (BasisU UASTC / ETC1S)`，單體最大貼圖尺寸 `<= 1024×1024`（`A5`） |
| **LOD 面數與顯存預算** | `A0`：純 2D/Billboard 軍標（0 三角面）；`A1`：實例化 12 面代理盒；`A2`（遠景精簡）：`<= 500` 三角面；`A5`（單體外置攝像頭特寫）：`<= 15,000` 三角面 |

### 4.3 純表演活動節點與攝像頭掛點命名約定（Zero Simulation Authority）

為實現高逼真純表現層動畫而不污染內核確定性（`state_hash` 零變化），`.glb` 內部節點可選遵循以下保留前綴，由 `our-viewport` 表現層按純裝飾規則驅動：

| 節點名稱約定 | 局部旋轉軸（glTF） | 表現層驅動來源 |
|---|---|---|
| `rotor_*` / `prop_*` | 繞自身局部 `Y`（旋翼）或 `Z`（推進螺旋槳）軸連續旋轉 | 依 `StateFrame` 速度與 `PostureState` 計算純視覺角速度（`PresentationTime`） |
| `turret_yaw` / `gun_pitch` | `turret_yaw` 繞 `+Y`，`gun_pitch` 繞 `+X` | 只讀跟隨 `ObservedEntity` 目標方位或遙控雲台角度（不回寫內核） |
| `gimbal_yaw` / `gimbal_pitch` | 光電吊艙雙軸萬向節 | 跟隨 `ControlInput.gimbal_yaw/pitch` 或鎖定點進行純視覺插值 |
| `cam_mount_<mount_id>` | 空節點（Empty Transform） | 可選輔助標定節點，用於離線校準工具自動導出並回填 `CameraMountSpec.offset_body_flu_m` |

### 4.4 離線參考資產倉與零硬編碼生成管線（`viewport/tools/our-gen-unit-assets`）

- 嚴守「產品代碼（`src/`）零硬編碼測試網格與參數」鐵律：所有公開標準戰鬥單位的低多邊形 PBR `.glb`（含 `rotor_*` / `gimbal_*` / `turret_*` 節點與標準 `KTX2` / PBR 材質）均由獨立離線資產生成器 `our-gen-unit-assets` 構建並輸出至獨立資產目錄（含 `manifest.sha256` 供 `catalogs/open_reference_v1/` 引用與 `M5` HTTP Range 測試伺服）。

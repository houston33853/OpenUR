# OUR 跨進程線協議規範 (`proto/`)

本目錄為 `our-server`（Rust 無頭權威內核）與外部客戶端（C++20 `viewport`、Python/Rust 策略 Agent、`our-debug-2d`）之間的**唯一線協議契約**。

---

## 一、雙通道與混合載荷約定

| 通道類型 | QUIC 承載方式 | 編碼格式 | 承載內容與背壓規則 |
|---|---|---|---|
| **可靠全序控制/事件通道** | QUIC Bidirectional `Stream` | **Protobuf (`our_protocol.proto`)** | `ClientHello`、`ServerWelcome`（含統一表現元數據 `initial_camera` 與 `template_catalog`，對 `OnboardAI` 席位物理剝離）、`SubscriptionUpdate`、`CommandEnvelope`、`FactEventBatch`、`ControlLeaseAck`、`ObservedSnapshotBatch`、`TacticalGraphicBatch`、`TimeScaleSync`、`ReplayStatusAck`、`ForkSessionAck`。<br>*背壓*：超過安全水位時觸發 `Snapshot Resync`。 |
| **高頻批量運動狀態通道** | QUIC Unreliable `Datagram` | **固定小端緊湊二進位 (`StateFrame`)** | 僅傳輸視窗內已授權實體的實時位置、速度、四元數姿態與狀態掩碼。<br>*背壓*：隊列滿時直接丟棄舊報文，絕不排隊阻塞。 |

---

## 二、高頻二進位報文 `StateFrame` 字節佈局規範

為避免萬級實體高頻廣播下的動態堆分配開銷，QUIC `Datagram` 內的 `StateFrame` 強制採用**小端序（Little-Endian）、8 字節對齊、零填充歧義**的固定佈局，單個封包嚴格控制在 `1,200 bytes` 以內（避免 IP 分片）：

### 2.1 幀頭 `StateFrameHeader`（固定 24 Bytes）

| 偏移量 (Bytes) | 大小 | 欄位名稱 | 型別 | 說明 |
|---|---|---|---|---|
| `0` | 4 | `magic` | `u32` | 固定為 ASCII `b"OURS"`（線上字節 `[0x4F, 0x55, 0x52, 0x53]`，對應小端 `u32` 值 `0x5352554F`） |
| `4` | 2 | `flags` | `u16` | `bit 0`: `0 = UnitRecord, 1 = ClusterRecord`; `bit 1`: `is_replay_frame`; 其餘置 `0` |
| `6` | 2 | `record_count` | `u16` | 後續記錄條數（上限 `<= 20`，保證 `24 + 20 * 56 = 1144 B < 1200 B`） |
| `8` | 8 | `tick` | `u64` | 所屬權威邏輯 `SimulationTime` 或 `ReplayTime` tick |
| `16` | 4 | `frame_seq` | `u32` | 單調遞增幀序號，用於接收端丟棄亂序到達的過期 Datagram |
| `20` | 4 | `reserved_crc32` | `u32` | 對齊預留（可選報文級校驗和，默認 `0`） |

### 2.2 單條運動記錄 `UnitMotionRecord`（固定 56 Bytes，`flags bit 0 = 0`）

| 偏移量 (Bytes) | 大小 | 欄位名稱 | 型別 | 說明 |
|---|---|---|---|---|
| `0` | 8 | `track_or_entity_id` | `u64` | 實體持久 ID（僅 `InfoKind::Actual` 允許下發真實 `EntityId`；未識別目標必須發送 per-faction 隔離的 `TrackId`，嚴禁洩漏真實 `EntityId`） |
| `8` | 8 | `pos_x_ecef` | `f64` | WGS84 ECEF X（米） |
| `16` | 8 | `pos_y_ecef` | `f64` | WGS84 ECEF Y（米） |
| `24` | 8 | `pos_z_ecef` | `f64` | WGS84 ECEF Z（米） |
| `32` | 4 | `vel_x` | `f32` | ECEF 速度 X（m/s） |
| `36` | 4 | `vel_y` | `f32` | ECEF 速度 Y（m/s） |
| `40` | 4 | `vel_z` | `f32` | ECEF 速度 Z（m/s） |
| `44` | 8 | `ori_quat_i16` | `[i16; 4]` | 歸一化四元數 `(x, y, z, w)` 量化至 `[-32767, 32767]`（誤差 $< 0.003^\circ$） |
| `52` | 4 | `packed_status` | `u32` | `bits 0..7`: `health_u8`; `bits 8..9`: `LinkState`; `bits 10..12`: `ActiveControlMode`; `bits 13..15`: `InfoKind`; `bits 16..23`: `space_zone_id (u8)`; 其餘保留 |

### 2.3 聚合簇運動記錄 `ClusterMotionRecord`（同為固定 56 Bytes，`flags bit 0 = 1`）

供 `L_Strategic / L_Operational` 訂閱視角在全局高密度推演下接收組織聚合質心運動，與 `UnitMotionRecord` 等長對齊：

| 偏移量 (Bytes) | 大小 | 欄位名稱 | 型別 | 說明 |
|---|---|---|---|---|
| `0` | 8 | `org_id` | `u64` | 組織節點或戰術簇唯一標識 |
| `8` | 8 | `centroid_x_ecef` | `f64` | 成員聚合質心 ECEF X（米） |
| `16` | 8 | `centroid_y_ecef` | `f64` | 成員聚合質心 ECEF Y（米） |
| `24` | 8 | `centroid_z_ecef` | `f64` | 成員聚合質心 ECEF Z（米） |
| `32` | 4 | `mean_vel_x` | `f32` | 聚合平均速度 X（m/s） |
| `36` | 4 | `mean_vel_y` | `f32` | 聚合平均速度 Y（m/s） |
| `40` | 4 | `mean_vel_z` | `f32` | 聚合平均速度 Z（m/s） |
| `44` | 4 | `dispersion_radius_m` | `f32` | 成員分佈包絡半徑（米） |
| `48` | 4 | `active_member_count` | `u32` | 當前聚合內活躍實體數量 |
| `52` | 4 | `packed_summary` | `u32` | `bits 0..7`: 平均完整度 `avg_health_u8`; `bits 8..11`: `EchelonLevel`; `bits 12..14`: `InfoKind`; 其餘保留 |

---

## 三、跨語言契約驗證要求

1. **編譯期斷言**：Rust 側（`std::mem::size_of` / `offset_of!`）與 C++20 側（`static_assert(sizeof(UnitMotionRecord) == 56)`）必須鎖死結構尺寸與偏移量。
2. **黃金字節樣本測試**：`proto/` 變更時，CI 必須自動跑通「Rust 寫出二進位樣本 → C++20 與 Python `struct.unpack('<Qdddfff4hI', ...)` 讀取比對」與 Protobuf 往返編解碼黃金樣本測試，零誤差方可合併。
3. **安全邊界**：
   - 下行 `UnitMotionRecord.track_or_entity_id` 與 `ObservedEntity.track_or_entity_id` 必須經 `TrackTable` 投影；`InfoKind != ACTUAL && InfoKind != REPORTED` 時嚴禁填入真實 `EntityId` 及 `asset_template_hash`（`AC-027`）。
   - `ServerWelcome.template_catalog`（`TemplatePresentationMeta`）僅下發 32B `template_hash`、`proxy_box_half_extents_m`、`glb_asset_hash` 與軍標/掛點元數據，重型 `.glb / KTX2` 二進位資產一律走帶外 `M5` `HTTP 206 Range` 內容尋址拉取，禁止塞入 QUIC 會話通道。

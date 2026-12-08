# our-agent-sdk (Python)

純異步 Python QUIC 外部策略 Agent SDK（`ROADMAP.md §1.4b.2`），與 Rust [`crates/our-agent-sdk`](../../crates/our-agent-sdk/README.md) 同構：一份策略代碼可分別以 `AgentRole.ONBOARD_AI`（端側機載，僅見本機與本機感測器航跡）或 `AgentRole.SIMULATED_OPERATOR_AI`（後方 C2 模擬操作員，見陣營共享航跡）接入 `our-server`。

## 範例（< 50 行）

```bash
python sdk/python/examples/minimal_policy_agent.py <host:port> <cert_sha256> <entity_id> [onboard|operator] [token]
```

`host:port` 與 `cert_sha256` 取自 `our-server` 啟動時輸出的 readiness JSON。

## 依賴與 Protobuf

- 運行時依賴：`aioquic`、`protobuf`、`cryptography`、`grpcio-tools`（見 `pyproject.toml`）。
- `our_protocol_pb2` 在首次使用時由 `grpcio-tools` 內置的 `protoc` 從 [`proto/our_protocol.proto`](../../proto/our_protocol.proto) 編譯到以 `proto` 內容哈希與 protobuf 運行時版本為鍵的臨時快取目錄（原子發佈，多進程並發安全）；不需要宿主機安裝 `protoc`，倉庫不提交生成文件。`.proto` 缺失或編譯失敗時立即報錯。

## 線協議與安全

- ALPN `our-v1`；控制面為單條 QUIC 雙向流上的 `u32 LE` 長度前綴 Protobuf 信封；高頻態勢為 QUIC Datagram 上的 `24B` 頭 + `56B` 記錄 `StateFrame`（`our_agent_sdk/state_frame.py`，與 `proto/tests/golden_verify.py` 同佈局）。
- TLS：`AgentConnectConfig` 必須且只能指定 `pinned_cert_sha256`（對葉證書 DER 做 SHA-256 釘扎，握手完成後、發送任何應用位元組前校驗，不符即 `TlsVerificationError`）或 `ca_pem_path`；沒有「不校驗」模式。
- 授權：服務端對 `is_agent_client` 握手以 `PermissionMask::AGENT_MAX` 截斷權限。

## 活性與故障隔離（Lesson 24）

SDK 沒有獨立的後台心跳任務。`ControlInput` / `LeaseHeartbeat` 只在 `run_slot_policy` 中策略返回後發送；策略阻塞（含 `time.sleep()` 凍結整個事件迴圈）或進程被 `SIGKILL` 時不再有任何輸入，服務端 `Stage 3` 看門狗按 `lease_timeout_ticks` 撤銷租約並降級（`SimulatedOperatorAI -> OnboardAI`，`OnboardAI -> ScriptedBot`），房間時鐘不受影響。`session.close()` 在發出 `CONNECTION_CLOSE` 後最多再等 `0.5 s`，不等待 QUIC closing 階段（長凍結後 RTT 估計被污染，實測會拖到 2–3 秒以上）。

## 硬體協議邊界

本目錄禁止出現任何現實飛控協議依賴或標識（`REQUIREMENTS.md §8.2`），由測試靜態審計。

## 驗證

```bash
cargo test -p our-agent-sdk --test python_sdk_e2e_1_4b2
```

測試用 `uv` 建立持久 venv（Python 3.12，`CARGO_TARGET_TMPDIR`），啟動真實 `our-server` 與真實 Python 子進程，覆蓋：雙角色閉環與 `EM_JAMMING` 熱備接力、`2.3 s` 整進程凍結（房間 `>= 42` tick 零卡頓）、`SIGKILL` 後降級 `ScriptedBot`、證書釘扎不符時在發送任何應用位元組前失敗、`< 50` 行範例與硬體協議審計。

依賴 `uv` 與網路（首次建 venv 需下載 wheel）；缺失時測試直接失敗，不跳過。

# 小白 IR command 模組（第二版併入，送審用）

檔案：`ir_cmd.h`、`ir_cmd.c`、`CMakeLists.txt`。ESP-IDF v6 RMT 新 API，TX GPIO5、RX GPIO10，不刷機交付。

## 整合說明

1. 把三個檔案放進韌體 components/ir_cmd/（CMakeLists 已宣告 REQUIRES esp_driver_rmt nvs_flash esp_timer log freertos）。
2. 宣告位置：在 gadget command 宣告清單加入 ir.send / ir.learn / ir.list / ir.delete（JSON schema 見設計文件，parameters 與 ir_cmd.h 函式簽名一一對應）。
3. Handler 接法：command handler 只做參數解析與結果序列化，邏輯全在模組內：
   - ir.send → 先 `ir_router_check(device, action, candidates, sizeof)`，false 時回 router_rejected + candidates，不呼叫發射；true 才 `ir_send(device, action, repeat)`，把 ir_result_t 序列化回傳。
   - ir.learn → 確認使用者明確要求學習後呼叫 `ir_learn(device, action, timeout_s, overwrite)`；overwrite=true 須經使用者確認，handler 不得自行帶 true。
   - ir.delete → 同上，須確認旗標。
   - 狀態改變類動作（power_on/off 等）首次執行前的複述確認在路由器層做，模組不感知對話。
4. 初始化：app_main 或 gadget 初始化時呼叫一次 `ir_cmd_init()`（需 nvs_flash_init 已完成）。模組內部有 mutex，handler 可從任意 task 呼叫。
5. NVS 格式：namespace `ir_codes`；key `index` 為 JSON 索引（id/device/action/protocol/carrier_hz）；每筆碼 blob key `c_<id>`，格式 [ver:u8][proto:u8][carrier_hz:u16][repeat_gap_ms:u16][payload]，nec payload 為 address+command 各 u16，raw payload 為 count:u16 + durations u16 陣列（µs）。NVS key 上限 15 字元，所以用短 id 不用名稱拼 key。
6. 已知未驗證：IRM56384 載波頻率範圍與發射距離官方未載明，carrier 預設 38kHz（範例值），逐筆可調；NVS 分區 48KB（partitions_muse.csv nvs 0xC000，與配對/設定共用），IR blob 總量上限 8KB（保守值，超限學習被拒）；索引上限 64 筆；RX invert_in=true 依 IRM56384 active-low 輸出假設，實機學習驗收第一項就是驗這個，若學不到碼先翻這個旗標。

## 驗收

依設計文件驗收清單 12 項逐項測，結果附 build log 送三位審查，審過才刷。

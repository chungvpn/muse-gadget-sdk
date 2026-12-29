# xiaobai-camera-sd

小白（Stack-chan K151 / CoreS3）GC0308 鏡頭 backend、camera.capture command、
SD GPIO35 方向切換模組。ESP-IDF component 形式，依設計文件
xiaobai-camera-sd-design.md 實作。**未刷機；刷機前須三位審查通過。**

## 檔案
- include/xb_camera.h、src/xb_camera.c — esp32-camera backend
- include/xb_sd35.h、src/xb_sd35.c — SPI3 仲裁、GPIO35 方向切換、SD 掛載/寫入/驗證
- include/xb_command.h、src/xb_command.c — camera.capture JSON command adapter
- test/xb_verify_main.c — 裝置端驗證入口（test build 專用）
- CMakeLists.txt、idf_component.yml — component 定義

## 整合步驟
1. 把本目錄放進韌體專案 components/xiaobai-camera-sd。
2. sdkconfig 確認：PSRAM 啟用（80MHz）、CONFIG_GC0308_SUPPORT=y、
   FATFS 與 SDSPI 相關選項、cJSON 與 mbedtls base64 啟用。
3. 開機順序（重要）：
   a. HAL 初始化系統 I2C（GPIO11/12）一次。
   b. xb_sd35_init_and_mount() — SD 先進 SPI mode，早於 LCD SPI 通訊。
   c. LCD panel init；之後所有 LCD SPI 流量包在
      xb_spi3_acquire_lcd()/xb_spi3_release_lcd(dc) 之間。
      若 LCD 驅動（M5GFX/esp_lcd）自己管理 DC=GPIO35，必須停用其
      自行切換或改走本模組仲裁，兩邊同時管 GPIO35 會對打。
   d. xb_camera_init()，sccb_i2c_port 填 HAL 系統 I2C 的 port。
4. Command 註冊：把 xb_command_camera_capture 掛到 SDK command
   dispatch，cmd 名稱 camera.capture。SDK envelope 欄位名未提供，
   adapter 的 JSON 欄位需與 SDK 規格對齊後凍結；SDK 若支援二進位
   附件，改送 jpeg 原始 bytes，拿掉 image_b64。

## 已知未驗證項（實機驗證前不算完成）
- 本機無 ESP-IDF 工具鏈，未做 idf.py build；只做 host gcc 語法檢查
  （stub headers，-Wall -Wextra 通過，僅 stub 造成的 sign 警告）。
  「可編譯」指 component 結構與 API 用法依上游文件，實編待總指揮環境。
- esp32-camera 元件在 CMake 的 REQUIRES 名稱 espressif__esp32-camera
  依 component registry 慣例，實編時若名稱不同需調整。
- sccb_i2c_port 傳既有 port 的行為依 esp32-camera 新版 SCCB_Use_Port；
  所用版本若不支援，需 patch sccb 層（設計文件第 3 節）。
- IDF SD 共用匯流排修復：查不到對應版本/commit。IDF 官方文件只給
  初始化順序要求（SD 先掛載、其他 CS idle），未找到 GPIO35 方向
  衝突的官方修復紀錄；本模組以方向切換設計繞過，不依賴該修復。
  若總指揮有修復的 commit 連結，提供後再核對是否可簡化。
- 軟體 JPEG VGA 約 76ms、capture 延遲目標皆未實測，test 入口已備
  20 次取樣輸出 capture_ms/encode_ms。
- SD clock 預設 4MHz，驗證通過後階梯升 10/20MHz。

## 驗證（test build）
app_main 呼叫 xb_verify_run()：SD 掛載、10MB pattern 寫讀比對、
相機初始化、QVGA/VGA 各 20 次 capture 延遲、command 加 save_to_sd。
刷機仍受三位審查門檻約束。

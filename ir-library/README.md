# 小白 IR 碼庫（SD 卡）/ Xiaobai IR code library (SD card)

把 `ir/` 整個資料夾複製到 SD 卡根目錄，變成 `/sdcard/ir/...`，韌體
`ir.list_dir` / `ir.send_file` 直接讀 Flipper `.ir` 格式（raw 與
NEC/NECext/Samsung32/SIRC/RC5/RC6 解析）。

Copy the whole `ir/` folder to the SD-card root (`/sdcard/ir/...`); the
firmware `ir.list_dir` / `ir.send_file` commands read Flipper `.ir` files
directly (raw + NEC/NECext/Samsung32/SIRC/RC5/RC6).

⚠️ **距離警告**：小白紅外線發射功率有限，實測有效距離約 **1.2 米內**，
要舉高、對準才有機會。玩玩可以，不實用，不能當正式遙控器；日常控制請用
原廠遙控器或萬用遙控器。

⚠️ **Range warning**: Xiaobai's IR transmitter is weak — usable range is
about **1.2 m**, aimed and raised. Fun to play with, not practical; it does
not replace a real remote.

## 內容 / Contents

九類 / nine categories: `ACs`, `TVs`, `Fans`, `Heaters`, `Air_Purifiers`,
`Audio_and_Video_Receivers`, `Projectors`, `LED_Lighting`, `Humidifiers`
（1,235 個文字檔；上游附帶的照片檔未收錄 / 1,235 text files; upstream
photo attachments are not included).

## 來源與授權 / Source & license

- `ir/` 來自 [Flipper-IRDB](https://github.com/Lucaslhm/Flipper-IRDB)，
  授權 **CC0-1.0**。注意上游聲明：commit `2319685` 之前的提交不在 CC0
  涵蓋範圍內，轉散布時請自行留意出處。
  `ir/` comes from [Flipper-IRDB](https://github.com/Lucaslhm/Flipper-IRDB)
  under **CC0-1.0**; upstream notes commits prior to `2319685` are not
  covered by that dedication.
- 收集時另外備援了 SmartIR codes（MIT，見
  [smartHomeHub/SmartIR](https://github.com/smartHomeHub/SmartIR)）與
  probonopd/irdb（自訂授權：使用前須先在上游開 issue 告知、附授權聲明，
  並於要求時提供至多三份產品；見
  [probonopd/irdb](https://github.com/probonopd/irdb)）。這兩套格式韌體
  目前不直接讀，且 irdb 授權條件未履行前不宜整包轉散布，因此本 repo
  只放連結、不鏡像檔案；需要的人請直接到上游取得並遵守各自授權。
  SmartIR codes (MIT) and probonopd/irdb (custom license requiring prior
  notice via an upstream issue, an attribution notice, and up to three
  product copies on request) were collected as backups; the firmware does
  not read those formats, so they are linked, not mirrored, here.

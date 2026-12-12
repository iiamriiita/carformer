# CarFormer Phase 1 – 資料收集系統

研究問題：發生負面駕駛事件後，車上 AI 助理什麼時候開口最恰當？
系統結構對應研究團隊的 `Phase1_Data.xlsx`（3 個情境 × 24 位受測者）。

| 網址 | 用途 |
|---|---|
| https://iiamriiita.github.io/carformer/ | 實驗頁：研究人員坐在受測者旁邊操作 |
| https://iiamriiita.github.io/carformer/analysis/ | 分析頁（研究團隊，用同一組帳號登入） |

```
index.html           # 實驗頁
supabase/schema.sql  # 資料庫：scenarios / participants / runs / marks + phase1_summary view
```

## 資料庫設定（第一次或改版時）

1. Supabase → **SQL Editor** → 貼上 `supabase/schema.sql` 全部內容 → **Run**。
   v2 會刪掉 v1 的 `sessions`、`markers` 測試資料表。
2. Authentication 關閉公開註冊；研究人員帳號由 **Authentication → Users → Add user** 建立（勾 Auto Confirm User）。
3. 前端只放 publishable key，資料安全由 RLS 保護（沒登入讀寫不了）。絕對不要把 secret / service_role key 放進程式碼。

## 實驗流程

1. 登入 → 輸入受測者編號（P01–P24；試做用 P00）。系統依 Order 表自動帶出情境順序。情境一律以 A 道路受阻、B 險些碰撞、C 時間壓力＋繞道 表示；1、2、3 只代表第幾個做。
2. **報到**：日期、開始時間、Conductor、Note-taker、同意書、錄影同意、已完成所有駕駛、情境順序都必填（眼動檔案、技術問題選填），沒填完不能開始情境。研究人員的影片進度條上會顯示事件時間（E）和受測者的標記，都可以拖動。
3. **每個情境**
   1. 選擇該情境的錄影檔（只在這台電腦播放，不上傳）。
   2. 確認事件發生時間：自動帶入此情境的預設值；不準時把影片拖到事件處按 **E** 修正。
      第一次試做時，找到正確時間後按「存為此情境的預設值」，之後每次自動帶入。
   3. 按「開始受測者標記」→ 全螢幕，只顯示影片與中英文提示。受測者按空白鍵開始播放，
      覺得 AI 助理該開口時按空白鍵（可按多次）。看的時候可按 P 暫停、← → 倒退／快轉 5 秒，
      也可以拖曳下方進度條；每個標記都會出現在進度條上，可以直接拖動。
      影片結束後進入確認畫面：時間軸上顯示所有標記（不顯示秒數），受測者可以點標記看那一刻的畫面、
      用 ← → 或拖曳微調、刪除或按 A 新增，按「確認完成」才回到研究人員畫面。Esc 可提前結束。
      Marked time = 最早的那個標記。
   4. 研究人員備註（選填）：當下觀察、Notes。
4. 第 3 個情境結束後按「完成 Session」。

訪談（情境 Q1、Q2、沒標記的原因，以及結尾 Q3–Q5）不在實驗當下填，之後到分析頁補：總覽的「訪談待補」可直接列出還沒填的部分。

- 每個欄位一修改就先存在這台電腦，再自動上傳雲端；右上角燈號顯示同步狀態，斷線會自動補傳。
- Run valid 預設有效；技術問題可在情境頁勾「此 run 無效」，或之後在分析頁修改。
- 右上角可切換中文 / English。

## 分析

`phase1_summary` view 與 Excel Summary 分頁同一套規則：
used = 有效且有 Δt；離群值 = 超出該情境 mean ± 2 SD（少於 2 筆不判定）；Final mean = 排除離群值後的平均 → Phase 2 開口時機。
分析頁 `/analysis/` 用同一套規則在瀏覽器裡計算，內容有：

- **總覽**：情境摘要表（→ Phase 2 開口時機）、Δt 分佈圖（每點一位受測者，紅圈 = 離群值）、24 × 3 進度表、資料品質檢查
- **資料表**：依情境 / 狀態 / 受測者篩選，也可以用關鍵字搜尋 Q1、Q2、未標記原因、觀察備註、Notes（符合的字會標亮）；點一列可改為無效、修正事件時間、寫 Notes
- **受測者**：報到資料；點一位受測者可補填結尾訪談 Q3–Q5
- **補填訪談**：資料表點一列即可填 Q1、Q2（或沒標記的原因）
- **匯出 Excel**：和 Phase1_Data.xlsx 同樣的分頁與欄位（Order、Sessions、Phase1_Data、Interview_Overall、Summary，另加 Marks）；也可匯出 CSV
- P00 等試做資料預設不列入統計，可勾選「包含試做資料」

兩個頁面左上角的 CarFormer 選單可以互相切換（從實驗頁切換前會先把資料上傳）。也可在 Supabase Table Editor 直接查看原始資料。

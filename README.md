# CarFormer Phase 1 – Timestamp Marker（Supabase 後端版）

前端是同學原本的工具，新增了 **Supabase 雲端儲存**：每個標記、刪除、訪談筆記都會自動同步到雲端資料庫，同時在本機瀏覽器留一份備份。影片不會上傳，只記錄檔名與長度。

```
carformer/
├── index.html           # 前端（已串接 Supabase）
├── config.js            # 填入 Supabase URL 與 anon key
└── supabase/schema.sql  # 資料表、權限 (RLS)、分析用 views
```

## 一次性設定（約 10 分鐘）

1. **建立專案**：到 supabase.com 註冊並 New project（免費方案就夠用；Region 選離你近的）。
2. **建立資料表**：左側 **SQL Editor** → New query → 貼上 `supabase/schema.sql` 全部內容 → Run。
3. **關閉公開註冊**：**Authentication → Sign In / Providers**，把 *Allow new users to sign up* 關掉，只保留 Email。
4. **建立研究人員帳號**：**Authentication → Users → Add user → Create new user**，輸入 email、密碼，勾選 *Auto Confirm User*。每位研究助理一個帳號。
5. **填設定檔**：**Project Settings → API**（或 *API Keys*），把 *Project URL* 和 *anon / publishable key* 貼到 `config.js`。
   - anon key 是公開金鑰，放在前端是正常的；沒登入的人透過 RLS 一律讀不到、寫不進資料。
   - **絕對不要**把 `service_role` / secret key 放進前端。

## 開啟工具

直接雙擊 `index.html` 就能用。若想讓多台電腦用同一個網址，可以把整個資料夾放到 GitHub Pages / Netlify 等靜態網站（仍需登入才能存取資料）。

## 實驗流程

1. 右上角 **Sign In** 登入。
2. 輸入 **Participant ID**、選 **Scenario** → **Open Session**。
   - 同一位受試者 × 同一情境只會有一筆 session；之後再開會自動載入之前存的所有標記與筆記，可以接著做。
   - Session 開啟期間這兩個欄位會鎖住，避免資料標到錯的受試者。
3. 載入影片，照原本的方式按 `E` / `Space` 標記、存 marker、寫訪談筆記。
4. 狀態燈號：
   - 🟢 *All saved to cloud*：全部已存到雲端
   - 🟡 *n pending*：還有 n 筆待同步（每 20 秒、網路恢復時會自動重試，也可按 **Sync Now**）
   - 🔴 *Sync failed*：資料仍安全存在本機，連線恢復後會補傳
5. 做完按 **Close Session**，換下一位受試者。

> 沒填 `config.js` 時是**離線模式**：資料只存在該電腦的瀏覽器，仍可匯出 JSON/CSV（跟原版一樣）。

## 資料匯出與分析

- **Table Editor** 開 `markers_flat`（所有受試者的攤平標記表）→ 右上 Export → CSV，可直接丟進 R / SPSS / Python。
- `delay_stats_by_event`：每種事件的 n、平均延遲、SD、中位數，供 Phase 2 設計用。
- 也可以在 SQL Editor 自己查，例如：
  ```sql
  select participant_id, event_type, avg(delay_delta_sec)
  from markers_flat where marker_category = 'SUPPORT_PAIR'
  group by 1, 2 order by 1, 2;
  ```
- 頁面上原本的 Export JSON / CSV 按鈕仍保留，可當額外備份。

## 資料表結構

| 表 | 說明 |
|---|---|
| `sessions` | 一位受試者 × 一個情境；含影片檔名/長度與三題 post-session 訪談筆記。`(participant_id, scenario)` 唯一 |
| `markers` | 每筆 STRESSOR 或 SUPPORT_PAIR，欄位與原本 JSON 匯出一致；`session_id` 關聯 sessions，刪 session 會一併刪除 |

## 注意事項

- Participant ID 請用代碼（P01…），不要填真實姓名，符合 IRB 去識別化。
- 試做（pilot）請用不同 ID，例如 `P01-pilot`，避免和正式資料混在一起。
- 免費方案的專案若 7 天沒有任何存取會被暫停（資料不會刪，到 dashboard 按 Restore 即可）；正式收資料期間建議每週至少開一次。

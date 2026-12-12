// =============================================================================
// CarFormer Phase 1 – Supabase 連線設定
// anon / publishable key 本來就是設計給前端用的公開金鑰，資料安全由 RLS（需登入）保護。
// 絕對不要把 service_role / secret key 放在這裡。
// 兩個值留空 = 離線模式（只存在這台電腦的瀏覽器備份，仍可匯出 JSON/CSV）。
// =============================================================================
window.CARFORMER_CONFIG = {
  SUPABASE_URL: 'https://kopfsmxkghaduwplemko.supabase.co',
  SUPABASE_ANON_KEY: 'sb_publishable_kT66cDesDZvgtFkQNIC3OA_nJpFsdR5'
};

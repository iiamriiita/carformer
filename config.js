// =============================================================================
// CarFormer Phase 1 – Supabase 連線設定
// 到 Supabase Dashboard → Project Settings → API 複製下列兩個值。
// anon / publishable key 本來就是設計給前端用的公開金鑰，資料安全由 RLS（需登入）保護。
// 兩個值留空 = 離線模式（只存在這台電腦的瀏覽器備份，仍可匯出 JSON/CSV）。
// =============================================================================
window.CARFORMER_CONFIG = {
  SUPABASE_URL: '',        // e.g. 'https://abcdefghijkl.supabase.co'
  SUPABASE_ANON_KEY: ''    // e.g. 'eyJhbGciOi...' 或 'sb_publishable_...'
};

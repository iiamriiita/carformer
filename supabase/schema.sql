-- =============================================================================
-- CarFormer Phase 1 – Supabase schema
-- 在 Supabase Dashboard → SQL Editor 貼上並執行一次即可。
-- =============================================================================

create extension if not exists pgcrypto;

-- -----------------------------------------------------------------------------
-- 1. sessions：一位受試者 × 一個情境 = 一個 session
-- -----------------------------------------------------------------------------
create table if not exists public.sessions (
  id                          uuid primary key default gen_random_uuid(),
  participant_id              text not null,
  scenario                    text not null,
  video_filename              text,
  video_duration_sec          numeric(10,2),
  -- Final post-session interview notes
  ideal_moment_definition     text not null default '',
  differences_between_events  text not null default '',
  moments_not_to_speak        text not null default '',
  created_by                  uuid default auth.uid() references auth.users(id),
  created_at                  timestamptz not null default now(),
  updated_at                  timestamptz not null default now(),
  unique (participant_id, scenario)
);

-- -----------------------------------------------------------------------------
-- 2. markers：Stressor 單筆紀錄 或 Stressor + Preferred Support 配對
--    id 由前端產生（UUID），重送時以 upsert 去重，網路不穩也不會重複寫入。
-- -----------------------------------------------------------------------------
create table if not exists public.markers (
  id                uuid primary key,
  session_id        uuid not null references public.sessions(id) on delete cascade,
  marker_category   text not null check (marker_category in ('STRESSOR', 'SUPPORT_PAIR')),
  event_type        text not null,
  event_time_sec    numeric(10,2),
  support_time_sec  numeric(10,2),
  delay_delta_sec   numeric(10,2),
  timing_cue        text,
  earlier_vs_later  text,
  emotional_state   text,
  reason            text,
  created_by        uuid default auth.uid() references auth.users(id),
  created_at        timestamptz not null default now()
);

create index if not exists markers_session_id_idx on public.markers(session_id);

-- -----------------------------------------------------------------------------
-- 3. Row Level Security：只有登入的研究人員可以讀寫；匿名者一律拒絕。
--    （請同時在 Authentication 設定中關閉公開註冊，研究人員帳號由管理者建立。）
-- -----------------------------------------------------------------------------
alter table public.sessions enable row level security;
alter table public.markers  enable row level security;

drop policy if exists "researchers full access" on public.sessions;
create policy "researchers full access" on public.sessions
  for all to authenticated using (true) with check (true);

drop policy if exists "researchers full access" on public.markers;
create policy "researchers full access" on public.markers
  for all to authenticated using (true) with check (true);

grant select, insert, update, delete on public.sessions to authenticated;
grant select, insert, update, delete on public.markers  to authenticated;

-- -----------------------------------------------------------------------------
-- 4. 分析用 views（Table Editor 可直接匯出 CSV）
-- -----------------------------------------------------------------------------

-- 攤平的 marker 表：每列帶受試者與情境
create or replace view public.markers_flat
with (security_invoker = true) as
select
  s.participant_id,
  s.scenario,
  s.video_filename,
  m.marker_category,
  m.event_type,
  m.event_time_sec,
  m.support_time_sec,
  m.delay_delta_sec,
  m.timing_cue,
  m.earlier_vs_later,
  m.emotional_state,
  m.reason,
  m.created_at,
  m.id         as marker_id,
  s.id         as session_id
from public.markers m
join public.sessions s on s.id = m.session_id
order by s.participant_id, s.scenario, m.created_at;

-- Phase 2 用：各事件類型的延遲統計（全部受試者）
create or replace view public.delay_stats_by_event
with (security_invoker = true) as
select
  event_type,
  count(*)                                   as n,
  count(distinct s.participant_id)           as n_participants,
  round(avg(delay_delta_sec), 3)             as mean_delay_sec,
  round(stddev_samp(delay_delta_sec), 3)     as sd_delay_sec,
  percentile_cont(0.5) within group (order by delay_delta_sec) as median_delay_sec,
  min(delay_delta_sec)                       as min_delay_sec,
  max(delay_delta_sec)                       as max_delay_sec
from public.markers m
join public.sessions s on s.id = m.session_id
where m.marker_category = 'SUPPORT_PAIR'
group by event_type
order by event_type;

grant select on public.markers_flat         to authenticated;
grant select on public.delay_stats_by_event to authenticated;

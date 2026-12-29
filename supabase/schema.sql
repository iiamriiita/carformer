-- =============================================================================
-- CarFormer Phase 1 – Supabase schema (v2)
-- 結構對應研究團隊的 Phase1_Data.xlsx：
--   scenarios    = 情境設定（3 列）
--   participants = Sessions + Interview_Overall（一位受測者一列）
--   runs         = Phase1_Data（一位受測者 × 一個情境 = 一列）
--   marks        = 受測者每次按空白鍵的紀錄（第一次 = Marked time）
--
-- 在 Supabase Dashboard → SQL Editor 貼上並執行一次即可。
-- ⚠️ 會刪除 v1 的 sessions / markers 資料表（只有測試資料）。
-- =============================================================================

create extension if not exists pgcrypto;

-- v1 cleanup ------------------------------------------------------------------
drop view  if exists public.markers_flat;
drop view  if exists public.delay_stats_by_event;
drop table if exists public.markers;
drop table if exists public.sessions;

-- 1. scenarios ----------------------------------------------------------------
create table if not exists public.scenarios (
  scenario           text primary key,
  scenario_number    int  not null unique check (scenario_number between 1 and 3),
  name_zh            text not null,
  name_en            text not null,
  default_onset_sec  numeric(10,2)   -- 預設事件發生時間；試做量測後填入
);

insert into public.scenarios (scenario, scenario_number, name_zh, name_en) values
  ('Blocked',                1, '道路受阻',        'Blocked'),
  ('Near miss',              2, '險些碰撞',        'Near miss'),
  ('Time pressure + detour', 3, '時間壓力＋繞道',  'Time pressure + detour')
on conflict (scenario) do nothing;

-- 2. participants -------------------------------------------------------------
create table if not exists public.participants (
  participant_id        text primary key,
  scenario_order        text,            -- e.g. '2-1-3'
  session_date          date,
  start_time            time,
  conductor             text,
  note_taker            text,
  consent_signed        boolean,
  recording_consent     boolean,
  practice_done         boolean,
  eye_tracking_file     text,
  technical_issues      text,
  q3_timing_preference  text,            -- 不同情境是否該在不同時間開口
  q4_silent_moments     text,            -- 不舒服但希望助理保持安靜的時刻
  q5_other              text,
  completed_at          timestamptz,
  created_by            uuid default auth.uid() references auth.users(id),
  created_at            timestamptz not null default now(),
  updated_at            timestamptz not null default now()
);

-- 3. runs ---------------------------------------------------------------------
create table if not exists public.runs (
  id                      uuid primary key default gen_random_uuid(),
  participant_id          text not null references public.participants(participant_id) on delete cascade on update cascade,
  scenario                text not null references public.scenarios(scenario),
  run_number              int check (run_number between 1 and 3),
  recording_file          text,
  video_duration_sec      numeric(10,2),
  event_onset_sec         numeric(10,2),
  onset_source            text check (onset_source in ('preset', 'manual', 'auto')),
  marked_time_sec         numeric(10,2),
  delta_sec               numeric(10,2) generated always as (marked_time_sec - event_onset_sec) stored,
  no_moment_marked        boolean not null default false,
  q1_why                  text,
  q2_earlier_later        text,
  no_mark_why             text,
  conductor_observations  text,
  notes                   text,
  run_valid               boolean not null default true,
  created_by              uuid default auth.uid() references auth.users(id),
  created_at              timestamptz not null default now(),
  updated_at              timestamptz not null default now(),
  unique (participant_id, scenario)
);

-- 4. marks --------------------------------------------------------------------
create table if not exists public.marks (
  id          uuid primary key,          -- 由前端產生，重送時不會重複
  run_id      uuid not null references public.runs(id) on delete cascade,
  time_sec    numeric(10,2) not null,
  created_by  uuid default auth.uid() references auth.users(id),
  created_at  timestamptz not null default now()
);

-- 結尾訪談合併成一個 Closing interview note（舊的 Q3–Q5 內容搬進來，只在還沒填時）
alter table public.participants add column if not exists closing_notes text not null default '';
update public.participants
set closing_notes = concat_ws(E'\n',
      nullif('Q3: ' || nullif(trim(coalesce(q3_timing_preference, '')), ''), 'Q3: '),
      nullif('Q4: ' || nullif(trim(coalesce(q4_silent_moments, '')), ''), 'Q4: '),
      nullif('Q5: ' || nullif(trim(coalesce(q5_other, '')), ''), 'Q5: '))
where closing_notes = ''
  and (coalesce(q3_timing_preference, '') <> '' or coalesce(q4_silent_moments, '') <> '' or coalesce(q5_other, '') <> '');

-- 每個標記各自一筆：各有自己的 Q1、Q2（之後在分析頁補填）
alter table public.marks add column if not exists q1_why           text not null default '';
alter table public.marks add column if not exists q2_earlier_later text not null default '';
alter table public.marks add column if not exists updated_at       timestamptz not null default now();

-- 舊資料：原本寫在 run 上的 Q1/Q2 搬到那個 run 最早的標記（只在標記還沒填時）
update public.marks m
set q1_why = coalesce(r.q1_why, ''), q2_earlier_later = coalesce(r.q2_earlier_later, '')
from public.runs r
where m.run_id = r.id
  and m.q1_why = '' and m.q2_earlier_later = ''
  and (coalesce(r.q1_why, '') <> '' or coalesce(r.q2_earlier_later, '') <> '')
  and m.id = (select m2.id from public.marks m2 where m2.run_id = r.id order by m2.time_sec, m2.created_at limit 1);
create index if not exists marks_run_id_idx on public.marks(run_id);

-- 每個情境可以有好幾個負面事件；受測者的標記不受事件限制 ----------------------
--   scenarios.default_events : 情境預設的事件清單 [{n, label, onset_sec}]
--   runs.events              : 這一輪實際的事件時間 [{n, label, onset_sec, source, no_mark_why}]
--                              （每段錄影時間不同，所以每輪各自存；source = preset / manual / auto，auto = 模擬器的 .events.json）
--   marks.event_number       : 參考用：標記之前最近的事件（分析時一律依時間重新判斷，改事件時間會跟著變）
--   runs.event_onset_sec / marked_time_sec 保留作相容：= 第一個事件的時間 / 最早的標記
alter table public.scenarios add column if not exists default_events jsonb not null default '[]'::jsonb;
alter table public.runs      add column if not exists events         jsonb not null default '[]'::jsonb;
alter table public.marks     add column if not exists event_number   int;
-- 分析頁可以把標記設成「不依附任何事件」：沒有 Δt，不算進統計
alter table public.marks     add column if not exists detached       boolean not null default false;
-- 分析頁的觀察備註：每個標記一格（沒有標記的事件存在 runs.events 的 observation）
alter table public.marks     add column if not exists observation    text not null default '';
-- 研究人員手動指定的標記編號：'1'、'2'… = 算到該事件；'a'、'b'… = 其他標記；null = 自動
alter table public.marks     add column if not exists mark_label     text;

-- 舊資料庫：允許 onset_source = 'auto'（模擬器自動載入的事件）
alter table public.runs drop constraint if exists runs_onset_source_check;
alter table public.runs add  constraint runs_onset_source_check check (onset_source in ('preset', 'manual', 'auto'));

-- 舊資料：原本的單一事件時間變成事件 1；舊標記都算事件 1
update public.scenarios
set default_events = jsonb_build_array(jsonb_build_object('n', 1, 'label', '', 'onset_sec', default_onset_sec))
where default_events = '[]'::jsonb and default_onset_sec is not null;
update public.runs
set events = jsonb_build_array(jsonb_build_object('n', 1, 'label', '', 'onset_sec', event_onset_sec,
                                                  'source', coalesce(onset_source, 'manual'), 'no_mark_why', ''))
where events = '[]'::jsonb and event_onset_sec is not null;
update public.marks set event_number = 1 where event_number is null;

-- 5. Row Level Security：只有登入的研究人員可以讀寫 ---------------------------
alter table public.scenarios    enable row level security;
alter table public.participants enable row level security;
alter table public.runs         enable row level security;
alter table public.marks        enable row level security;

drop policy if exists "researchers full access" on public.scenarios;
create policy "researchers full access" on public.scenarios
  for all to authenticated using (true) with check (true);
drop policy if exists "researchers full access" on public.participants;
create policy "researchers full access" on public.participants
  for all to authenticated using (true) with check (true);
drop policy if exists "researchers full access" on public.runs;
create policy "researchers full access" on public.runs
  for all to authenticated using (true) with check (true);
drop policy if exists "researchers full access" on public.marks;
create policy "researchers full access" on public.marks
  for all to authenticated using (true) with check (true);

grant select, insert, update, delete on public.scenarios, public.participants, public.runs, public.marks to authenticated;

-- 6. Summary views：與分析頁同一套規則 -------------------------------------
--   只算正式受測者 P01–P24（其他編號是測試資料）
--   只有數字標記（事件發生後的第一個標記，或研究人員手動指定）列入統計，每個事件最多一筆；字母標記只供質性分析（is_numbered = false）
--   phase1_summary      ：同一情境所有事件的 Δt 合併計算（目前採用的算法）
--   phase1_event_marks  ：一個事件一列的原始資料（以後想改成分事件計算，可直接用這張）
--   outlier = Δt 落在該情境 mean ± 2 SD 之外（used 少於 2 筆時不判定）
--   final   = 排除離群值後的平均 → Phase 2 開口時機
drop view if exists public.phase1_summary_all_marks;
drop view if exists public.phase1_summary;
drop view if exists public.phase1_event_marks;

create view public.phase1_event_marks
with (security_invoker = true) as
with ev0 as (
  select r.id as run_id, (e->>'n')::int as n, coalesce(e->>'label', '') as label,
         (e->>'onset_sec')::numeric as onset_sec, coalesce(e->>'no_mark_why', '') as no_mark_why
  from public.runs r cross join lateral jsonb_array_elements(r.events) e
),
ev as (        -- win_start: a mark from 3 s before an event's onset counts for it (but never past halfway to the previous event)
  select ev0.*, greatest(onset_sec - 3, (lag(onset_sec) over w + onset_sec) / 2) as win_start
  from ev0 window w as (partition by run_id order by onset_sec nulls last)
),
mark_ev as (   -- each mark is counted from the last event whose window (3 s before its onset) has started, unless its number was set by hand
  select m.id as mark_id, m.run_id, coalesce(
    (select ev.n from ev where ev.run_id = m.run_id and ev.n::text = m.mark_label limit 1),
    (select ev.n from ev where ev.run_id = m.run_id and ev.win_start is not null and ev.win_start <= m.time_sec order by ev.onset_sec desc limit 1),
    (select ev.n from ev where ev.run_id = m.run_id order by ev.onset_sec nulls last, ev.n limit 1)) as n
  from public.marks m
  where not m.detached
),
numbered as (  -- the one mark that is the response to each event: chosen by hand, else the first mark from 3 s before its onset on, without a letter
  select distinct on (me.run_id, me.n) me.mark_id
  from mark_ev me
  join public.marks m on m.id = me.mark_id
  join ev on ev.run_id = me.run_id and ev.n = me.n
  where m.mark_label = ev.n::text
     or (coalesce(m.mark_label, '') !~ '^[a-z]+$' and m.time_sec >= ev.win_start)
  order by me.run_id, me.n, (m.mark_label is not distinct from ev.n::text) desc, m.time_sec
)
select
  r.participant_id,
  r.scenario,
  r.run_number,
  ev.n                                       as event_number,
  ev.label                                   as event_label,
  ev.onset_sec                               as event_onset_sec,
  m.id                                       as mark_id,
  m.time_sec                                 as marked_time_sec,
  round(m.time_sec - ev.onset_sec, 2)        as delta_sec,
  m.q1_why,
  m.q2_earlier_later,
  ev.no_mark_why,
  r.run_valid,
  r.participant_id ~ '^P(0[1-9]|1[0-9]|2[0-4])$' as is_study_participant,
  nu.mark_id is not null                     as is_numbered   -- false = lettered mark: qualitative only, not in phase1_summary
from public.runs r
join ev on ev.run_id = r.id
left join mark_ev me on me.run_id = r.id and me.n = ev.n
left join public.marks m on m.id = me.mark_id
left join numbered nu on nu.mark_id = m.id
union all
-- marks unlinked from every event (set on the analysis page): no event, no Δt
select r.participant_id, r.scenario, r.run_number, null::int, '', null::numeric, m.id, m.time_sec, null::numeric,
       m.q1_why, m.q2_earlier_later, '', r.run_valid, r.participant_id ~ '^P(0[1-9]|1[0-9]|2[0-4])$', false
from public.marks m join public.runs r on r.id = m.run_id
where m.detached;

grant select on public.phase1_event_marks to authenticated;

create view public.phase1_summary
with (security_invoker = true) as
with used as (
  select scenario, delta_sec
  from public.phase1_event_marks
  where run_valid and is_study_participant and is_numbered and delta_sec is not null
),
stats as (
  select scenario, count(*) as n_used, avg(delta_sec) as mean_dt, stddev_samp(delta_sec) as sd_dt
  from used group by scenario
),
flagged as (
  select u.scenario, u.delta_sec,
         (s.n_used >= 2 and (u.delta_sec < s.mean_dt - 2 * s.sd_dt or u.delta_sec > s.mean_dt + 2 * s.sd_dt)) as is_outlier
  from used u join stats s using (scenario)
),
kept as (
  select scenario, count(*) as n_kept, avg(delta_sec) as final_mean, stddev_samp(delta_sec) as final_sd
  from flagged where not is_outlier group by scenario
),
no_mark as (
  select scenario, count(*) as n_no_moment
  from public.runs
  where run_valid and no_moment_marked and participant_id ~ '^P(0[1-9]|1[0-9]|2[0-4])$'
  group by scenario
)
select
  sc.scenario_number,
  sc.scenario,
  coalesce(s.n_used, 0)                         as n_used,
  round(s.mean_dt, 2)                           as mean_delta_sec,
  round(s.sd_dt, 2)                             as sd_sec,
  round(s.mean_dt - 2 * s.sd_dt, 2)             as lower_limit_sec,
  round(s.mean_dt + 2 * s.sd_dt, 2)             as upper_limit_sec,
  coalesce(s.n_used, 0) - coalesce(k.n_kept, 0) as n_outliers,
  coalesce(k.n_kept, 0)                         as n_kept,
  round(k.final_mean, 2)                        as final_mean_delta_sec,
  round(k.final_sd, 2)                          as final_sd_sec,
  coalesce(nm.n_no_moment, 0)                   as n_no_moment_marked
from public.scenarios sc
left join stats   s  on s.scenario  = sc.scenario
left join kept    k  on k.scenario  = sc.scenario
left join no_mark nm on nm.scenario = sc.scenario
order by sc.scenario_number;

grant select on public.phase1_summary to authenticated;

-- 7. 讓 Supabase API 立即認得新資料表（避免 "Could not find the table ... in the schema cache"）
notify pgrst, 'reload schema';

-- Run once in Supabase -> SQL Editor BEFORE publishing the page with numbered and lettered marks.
-- Safe to run again. Changes no stored marks, events or answers.
--   * adds marks.mark_label (null = automatic index) and, if missing, marks.detached (true = not linked to any event)
--   * the summary views now count only numbered marks (the response to each event);
--     lettered marks stay in phase1_event_marks with is_numbered = false
begin;
alter table public.marks add column if not exists mark_label text;
alter table public.marks add column if not exists detached boolean not null default false;

create or replace view public.phase1_event_marks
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

create or replace view public.phase1_summary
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

commit;
notify pgrst, 'reload schema';

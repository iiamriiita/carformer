-- Run once in Supabase -> SQL Editor BEFORE publishing the page that loads .events.json files.
-- Lets runs.onset_source hold 'auto' (event times loaded from the simulator). No data is changed.
begin;
alter table public.runs drop constraint if exists runs_onset_source_check;
alter table public.runs add  constraint runs_onset_source_check
  check (onset_source in ('preset', 'manual', 'auto'));
commit;
notify pgrst, 'reload schema';

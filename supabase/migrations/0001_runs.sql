-- Run log for the demo dashboard: every agent task + every model turn / tool call.
create table if not exists public.runs (
  id uuid primary key default gen_random_uuid(),
  created_at timestamptz not null default now(),
  task text not null,
  model text,
  backend text check (backend in ('sim','hardware')) default 'sim',
  outcome text,
  detail text
);

create table if not exists public.events (
  id bigint generated always as identity primary key,
  run_id uuid references public.runs(id) on delete cascade,
  created_at timestamptz not null default now(),
  kind text not null,          -- 'model_turn' | 'tool_call' | 'observation' | 'note'
  payload jsonb not null default '{}'::jsonb,
  image_path text              -- optional camera snapshot in storage bucket 'snapshots'
);

alter table public.runs enable row level security;
alter table public.events enable row level security;
-- Public read for the live demo dashboard; writes only via service role (bypasses RLS).
create policy "public read runs" on public.runs for select using (true);
create policy "public read events" on public.events for select using (true);

alter publication supabase_realtime add table public.runs, public.events;

insert into storage.buckets (id, name, public) values ('snapshots','snapshots', true)
on conflict (id) do nothing;

---
name: board
description: Show and manage the AircraftDesign work board (docs/STATUS.md) - what is in work, what waits on the user, and starting, finishing, parking or adding items. Use for /board, and when asked what to do next or what is in progress.
argument-hint: "[start|done|park|add|now] [item]"
---

# Work board

The request is: `$ARGUMENTS`

Work from `/home/td6834/source/AircraftDesign`. The board is generated from the
headers described under "Tracking work" in AGENTS.md, and from
`docs/streams.toml`, which caches the streams in the GitHub project "AircraftDesign
streams" (ThomasDavid0 user project; the number is `PROJECT` in
`scripts/streams_sync.py`). The project owns which streams exist, their Status (Now,
Next, Later, Parked, Done) and order; `streams.toml` owns each stream's `next`,
`where` and `items`. `scripts/streams_sync.py` moves data between them. If it cannot
reach GitHub it says so and changes nothing: carry on with the cached file. Never
edit `docs/STATUS.md` by hand.

Match an item by file name or title. If more than one matches, ask.

## No arguments: report

1. Run `python3 scripts/streams_sync.py pull`, `python3 scripts/streams_sync.py push`
   (skip both if GitHub is unreachable), `python3 scripts/status_board.py`, then
   `python3 scripts/status_board.py --stale`.
2. Read `docs/STATUS.md`. Do not read the plans.
3. Report briefly:
   - each Now stream: its next step and who it waits on, and the Next streams by name;
   - how many other items wait on the user, naming the oldest few;
   - stale items, and anything in Now that looks finished or contradicts what you
     know.
4. Ask which item to take.

## start <item>

1. Read the header and the plan. If it is `needs-decision`, go through the open
   decisions one at a time and record the answers before writing any code.
2. If it needs code, branch off `main` (or off the branch the item says it builds
   on). When other sessions may be working in this checkout, work in a worktree
   under `~/source/worktrees/<item>/` so their checkout is not switched.
3. Set `state: in-progress`, `where:` (branch and worktree) and `updated`. If the
   item belongs to a Now stream, update the stream too. Regenerate, commit and
   push only those files, running `streams_sync.py push` first so the project sees it.
4. If it is not in any stream, say so and ask which stream it joins (or a new one).
   More than four Now streams is only a warning, but say so.

## done <item>

1. Check what is actually true: branches merged, tests run, sweeps regenerated.
2. Set the state: `needs-check` if the user has not looked at it, otherwise
   `done`. Update `code`, `next` and `updated`, and remove `where`.
3. A stream whose items are all done: tell the user, who closes its issue in the
   project (Status Done). Run `streams_sync.py push`, regenerate, commit and push.

## park <item>

Set `state: parked`, with `next` saying why and what would restart it. Take it out
of its stream (edit `items` in `streams.toml`). Run `streams_sync.py push`,
regenerate, commit and push.

## add <description>

Check that no existing item covers it. Create `docs/tasks/<slug>.md` with a header,
a `# Title` and a few lines of context. Regenerate, commit and push. Do not start
the work.

## now

Move a stream between Now, Next, Later, Parked and Done, or reorder them, in the
project (the user drags in the web UI, or you use `gh project item-edit` with the
Status field); then `streams_sync.py pull` and regenerate. `streams_sync.py new NAME
[--status Next]` makes a stream: an issue labelled `stream` in AircraftDesign, added
to the project. Edit `next`, `where` and `items` in `docs/streams.toml` and run
`streams_sync.py push`; never overwrite the user's description at the top of an issue.

#!/usr/bin/env python3
"""Generate docs/STATUS.md from the headers of the plan and task files and docs/streams.toml.

Each file in docs/plans, docs/tasks and each docs/plans/*/README.md starts with:

    ---
    state: needs-check
    code: branch
    next: "What has to happen next, in one line"
    updated: 2026-11-29
    where: "Optional: the branch or worktree holding the work"
    ---

Run with no arguments to rewrite the board, --check to fail if it is out of date, or
--stale [DAYS] to list open items not updated for DAYS days (default 7).
"""

import datetime
import json
import re
import sys
import tomllib
from pathlib import Path

DOCS = Path(__file__).resolve().parents[1] / "docs"
BOARD = DOCS / "STATUS.md"
STREAMS = DOCS / "streams.toml"
NOW_LIMIT = 4  # more streams in Now only gives a warning
STREAM_STATUSES = ("Now", "Next", "Later", "Parked", "Done")
ISSUES = "https://github.com/ThomasDavid0/AircraftDesign/issues"

# state: (group, heading), in the order they appear on the board
STATES = {
    "needs-decision": ("Waiting on you", "Decide"),
    "needs-check": ("Waiting on you", "Check or approve"),
    "in-progress": ("For an agent", "In progress"),
    "ready": ("For an agent", "Ready to start"),
    "parked": ("Not active", "Parked"),
    "done": ("Not active", "Done"),
}
CODE = {
    "none": "not written",
    "branch": "branch",
    "main": "main",
}


def sources() -> list[Path]:
    return sorted(
        [
            *DOCS.glob("plans/*.md"),
            *DOCS.glob("plans/*/README.md"),
            *DOCS.glob("tasks/*.md"),
        ]
    )


def parse(path: Path) -> dict:
    text = path.read_text(encoding="utf-8")
    match = re.match(r"---\n(.*?)\n---\n", text, re.DOTALL)
    if not match:
        raise ValueError("no header")
    item = {}
    for line in match[1].splitlines():
        key, _, value = line.partition(":")
        value = value.strip()
        item[key.strip()] = json.loads(value) if value.startswith('"') else value
    if item.get("state") not in STATES:
        raise ValueError(f"state must be one of {', '.join(STATES)}")
    if item.get("code") not in CODE:
        raise ValueError(f"code must be one of {', '.join(CODE)}")
    datetime.date.fromisoformat(item.get("updated", ""))
    if item["state"] != "done" and not item.get("next"):
        raise ValueError("next is required unless the state is done")
    title = re.search(r"^# (.+)$", text[match.end() :], re.MULTILINE)
    if not title:
        raise ValueError("no '# title' line")
    item["title"] = title[1].strip()
    item["link"] = path.relative_to(DOCS).as_posix()
    return item


def cell(value: str) -> str:
    return value.replace("|", "\\|")


def streams(items: list[dict]) -> list[dict]:
    """The streams in docs/streams.toml, in project order, each with its items' headers.

    `status` is the stream's status in the GitHub project (default Now) and `issue`
    the number of its issue; scripts/streams_sync.py keeps both up to date.
    """
    by_name = {i["link"].removesuffix(".md"): i for i in items}
    found = tomllib.loads(STREAMS.read_text(encoding="utf-8")).get("stream", [])
    for stream in found:
        missing = {"name", "next", "where", "items"} - stream.keys()
        if missing:
            raise ValueError(f"a stream lacks {', '.join(sorted(missing))}")
        stream.setdefault("status", "Now")
        if stream["status"] not in STREAM_STATUSES:
            raise ValueError(
                f"{stream['name']}: status must be one of {', '.join(STREAM_STATUSES)}"
            )
        unknown = [n for n in stream["items"] if n not in by_name]
        if unknown:
            raise ValueError(f"{stream['name']}: no such item {', '.join(unknown)}")
        stream["items"] = [by_name[n] for n in stream["items"]]
        if (
            stream["status"] != "Done"
            and stream["items"]
            and all(i["state"] == "done" for i in stream["items"])
        ):
            raise ValueError(
                f"{stream['name']}: every item is done, set its status to Done"
            )
    return found


def waiting_on(stream: dict) -> str:
    groups = {STATES[i["state"]][0] for i in stream["items"]}
    names = {"Waiting on you": "you", "For an agent": "agent"}
    return ", ".join(v for k, v in names.items() if k in groups) or "nobody"


def stream_name(stream: dict) -> str:
    name = cell(stream["name"])
    return f"[{name}]({ISSUES}/{stream['issue']})" if "issue" in stream else name


def render_now(now: list[dict]) -> list[str]:
    out = ["", "## Now", ""]
    out += ["| Stream | Next | Waiting on | Where | Items |"]
    out += ["| --- | --- | --- | --- | --- |"]
    for stream in now:
        links = "<br>".join(
            f"[{cell(i['title'])}]({i['link']}) ({i['state'].replace('-', ' ')})"
            for i in stream["items"]
        )
        out.append(
            f"| **{stream_name(stream)}** | {cell(stream['next'])} "
            f"| {waiting_on(stream)} | {cell(stream['where'])} | {links} |"
        )
    return out


def render_others(others: list[dict]) -> list[str]:
    """Streams that are not in Now (and not Done), by status."""
    out = ["", "## Other streams", ""]
    out += ["| Status | Stream | Waiting on | Next | Items |"]
    out += ["| --- | --- | --- | --- | --- |"]
    for status in STREAM_STATUSES:
        for stream in others:
            if stream["status"] == status:
                out.append(
                    f"| {status} | {stream_name(stream)} | {waiting_on(stream)} "
                    f"| {cell(stream['next'])} | {len(stream['items'])} |"
                )
    return out


def render(items: list[dict], found: list[dict]) -> str:
    now = [s for s in found if s["status"] == "Now"]
    others = [s for s in found if s["status"] not in ("Now", "Done")]
    counts = {s: sum(i["state"] == s for i in items) for s in STATES}
    waiting = sum(n for s, n in counts.items() if STATES[s][0] == "Waiting on you")
    intro = (
        "Generated by `scripts/status_board.py` from the headers in `plans/` and "
        "`tasks/` and from `streams.toml` (the streams in the GitHub project "
        "'AircraftDesign streams', see `scripts/streams_sync.py`). Do not edit this file; edit those and run "
        "the script."
    )
    totals = (
        f"**{waiting} waiting on you**, "
        f"{counts['in-progress']} in progress, {counts['ready']} ready, "
        f"{counts['parked']} parked, {counts['done']} done."
    )
    out = ["# Status", "", intro, "", totals, *render_now(now)]
    if others:
        out += render_others(others)
    group = None
    for state, (state_group, heading) in STATES.items():
        rows = [i for i in items if i["state"] == state]
        if not rows:
            continue
        rows.sort(key=lambda i: i["title"].lower())
        rows.sort(key=lambda i: i["updated"], reverse=True)
        if state_group != group:
            group = state_group
            out += ["", f"## {group}"]
        out += ["", f"### {heading} ({len(rows)})", ""]
        if state == "done":
            out += [f"- [{i['title']}]({i['link']})" for i in rows]
            continue
        out += ["| Item | Next | Code | Updated |", "| --- | --- | --- | --- |"]
        out += [
            f"| [{cell(i['title'])}]({i['link']}) | {cell(i['next'])} "
            f"| {cell(', '.join(filter(None, [CODE[i['code']], i.get('where')])))} "
            f"| {i['updated']} |"
            for i in rows
        ]
    return "\n".join(out) + "\n"


def stale(items: list[dict], days: int) -> list[str]:
    limit = (datetime.date.today() - datetime.timedelta(days=days)).isoformat()
    old = [
        i
        for i in items
        if STATES[i["state"]][0] != "Not active" and i["updated"] < limit
    ]
    return [
        f"{i['updated']}  {i['state']:15}  {i['link']}"
        for i in sorted(old, key=lambda i: i["updated"])
    ]


def main() -> int:
    items, errors = [], []
    for path in sources():
        try:
            items.append(parse(path))
        except ValueError as error:
            errors.append(f"{path.relative_to(DOCS.parent)}: {error}")
    if errors:
        print("\n".join(errors), file=sys.stderr)
        return 1
    args = sys.argv[1:]
    if args[:1] == ["--stale"]:
        print("\n".join(stale(items, int(args[1]) if args[1:] else 7)))
        return 0
    try:
        found = streams(items)
        board = render(items, found)
    except ValueError as error:
        print(f"docs/streams.toml: {error}", file=sys.stderr)
        return 1
    if sum(s["status"] == "Now" for s in found) > NOW_LIMIT:
        print(f"warning: more than {NOW_LIMIT} streams in Now", file=sys.stderr)
    if "--check" in args:
        if not BOARD.exists() or BOARD.read_text(encoding="utf-8") != board:
            print("docs/STATUS.md is out of date", file=sys.stderr)
            return 1
    else:
        BOARD.write_text(board, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Keep docs/streams.toml and the GitHub project "AircraftDesign streams" in step.

The project (ThomasDavid0 user project, see PROJECT) owns which streams exist, their Status
(Now, Next, Later, Parked, Done), their order, issue titles and the description at the
top of each issue. docs/streams.toml owns each stream's next step, where, and items
(plans and tasks under docs/). Run locally, never from an Action. If GitHub cannot be
reached the commands say so and change nothing.

    streams_sync.py pull [--items-from-issue]   refresh streams.toml from the project
    streams_sync.py push [--dry-run]            send next, where, waiting on, updated and
                                                the item list to the project; create
                                                issues for streams that have none
    streams_sync.py new NAME [--status Next]    add a stream to streams.toml and push

Needs a gh token with the `project` scope.
"""

import argparse
import json
import re
import subprocess
import sys
import time
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import status_board  # noqa: E402

ORG = "ThomasDavid0"  # a user, not an organisation
REPO = f"{ORG}/AircraftDesign"
PROJECT = 1
LABEL = "stream"
BLOCK = re.compile(
    r"<!-- board:items start -->\n(.*?)\n?<!-- board:items end -->", re.DOTALL
)
LINK = re.compile(r"\]\(https://github\.com/[^)\s]+?/blob/[^/)\s]+/docs/([^)\s]+?)\.md\)")
BLOB = f"https://github.com/{REPO}/blob/main/docs"

QUERY = """
query($org: String!, $number: Int!) {
  user(login: $org) {
    projectV2(number: $number) {
      id
      fields(first: 40) {
        nodes {
          ... on ProjectV2FieldCommon { id name }
          ... on ProjectV2SingleSelectField { options { id name } }
        }
      }
      items(first: 100) {
        nodes {
          id
          content {
            ... on Issue {
              id number title body state
              labels(first: 20) { nodes { name } }
            }
          }
          fieldValues(first: 30) {
            nodes {
              ... on ProjectV2ItemFieldSingleSelectValue {
                name field { ... on ProjectV2FieldCommon { name } }
              }
              ... on ProjectV2ItemFieldTextValue {
                text field { ... on ProjectV2FieldCommon { name } }
              }
              ... on ProjectV2ItemFieldDateValue {
                date field { ... on ProjectV2FieldCommon { name } }
              }
            }
          }
        }
      }
    }
  }
}
"""


class SyncError(Exception):
    pass


# --- talking to GitHub -------------------------------------------------------------


def gh(*args: str) -> str:
    try:
        done = subprocess.run(["gh", *args], capture_output=True, text=True, timeout=120)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise SyncError(f"cannot run gh: {error}") from error
    if done.returncode:
        raise SyncError(f"gh {' '.join(args[:3])} failed: {done.stderr.strip()}")
    return done.stdout


def graphql(query: str, **variables) -> dict:
    args = ["api", "graphql", "-f", f"query={query}"]
    for key, value in variables.items():
        args += ["-F" if isinstance(value, int) else "-f", f"{key}={value}"]
    return json.loads(gh(*args))["data"]


def fetch() -> dict:
    data = graphql(QUERY, org=ORG, number=PROJECT)
    return normalise(data["user"]["projectV2"])


# --- pure functions, tested without a network -------------------------------------------


def normalise(project: dict) -> dict:
    """The project response as {id, fields: {name: {id, options}}, streams: [...]}.

    Streams are the issues labelled `stream`, in project order.
    """
    fields = {
        f["name"]: {"id": f["id"], "options": {o["name"]: o["id"] for o in f.get("options", [])}}
        for f in project["fields"]["nodes"]
        if f.get("name")
    }
    streams = []
    for node in project["items"]["nodes"]:
        issue = node.get("content") or {}
        labels = [label["name"] for label in issue.get("labels", {}).get("nodes", [])]
        if LABEL not in labels:
            continue
        values = {}
        for value in node["fieldValues"]["nodes"]:
            if value and value.get("field"):
                values[value["field"]["name"]] = value.get("name") or value.get("text") or value.get("date")
        streams.append(
            {
                "item_id": node["id"],
                "issue_id": issue["id"],
                "issue": issue["number"],
                "name": issue["title"],
                "body": issue.get("body") or "",
                "closed": issue["state"] == "CLOSED",
                "status": values.get("Status"),
                "next": values.get("Next", ""),
                "where": values.get("Where", ""),
                "waiting": values.get("Waiting on"),
                "updated": values.get("Items updated"),
            }
        )
    return {"id": project["id"], "fields": fields, "streams": streams}


def split_body(body: str) -> tuple[str, list[str]]:
    """The user's description and the item paths in the generated block of an issue body."""
    match = BLOCK.search(body)
    if not match:
        return body.strip(), []
    return body[: match.start()].strip(), LINK.findall(match[1])


def render_block(paths: list[str], by_path: dict[str, dict]) -> str:
    lines = []
    for path in paths:
        item = by_path.get(path)
        if item is None:
            lines.append(f"- [{path}]({BLOB}/{path}.md)")
            continue
        state = item["state"].replace("-", " ")
        lines.append(f"- [{item['title']}]({BLOB}/{path}.md) - {state}, {status_board.CODE[item['code']]}")
    return "<!-- board:items start -->\n" + "\n".join(lines) + "\n<!-- board:items end -->"


def render_body(body: str, paths: list[str], by_path: dict[str, dict]) -> str:
    """Replace the generated block, keeping everything the user wrote."""
    block = render_block(paths, by_path)
    if BLOCK.search(body):
        return BLOCK.sub(lambda _: block, body, count=1)
    return (body.rstrip() + "\n\n" if body.strip() else "") + block + "\n"


def derived(stream: dict, by_path: dict[str, dict]) -> dict:
    """Waiting on and Items updated, worked out from the items' headers."""
    items = [by_path[p] for p in stream["items"] if p in by_path]
    waiting = status_board.waiting_on({"items": items}).replace(", ", " and ")
    return {
        "Waiting on": waiting,
        "Items updated": max((i["updated"] for i in items), default=None),
    }


def merge_pull(current: list[dict], remote: list[dict], items_from_issue: bool = False):
    """streams.toml as it should be after a pull, and warnings.

    Order, name, status and issue come from the project. next, where and items stay as in
    the file, unless the stream is new to it (then the project's Next and Where and the
    issue's list). A difference between the file's items and the issue's list is reported;
    --items-from-issue takes the issue's.
    """
    known = {s["issue"]: s for s in current if "issue" in s}
    unlinked = {s["name"]: s for s in current if "issue" not in s}
    out, warnings = [], []
    for stream in remote:
        _, issue_items = split_body(stream["body"])
        old = known.get(stream["issue"]) or unlinked.get(stream["name"])
        status = "Done" if stream["closed"] else (stream["status"] or "Next")
        if old is None:
            items = issue_items
            next_, where = stream["next"], stream["where"]
        else:
            items = issue_items if items_from_issue else old["items"]
            if set(issue_items) != set(old["items"]) and not items_from_issue and "issue" in old:
                warnings.append(
                    f"{stream['name']}: the issue lists different items from streams.toml; "
                    "kept streams.toml (push to update the issue, or pull --items-from-issue)"
                )
            next_, where = old["next"], old["where"]
        out.append(
            {
                "name": stream["name"],
                "issue": stream["issue"],
                "status": status,
                "next": next_,
                "where": where,
                "items": items,
            }
        )
    for old in current:
        if not any(o["name"] == old["name"] or o.get("issue") == old.get("issue") for o in out):
            warnings.append(f"{old['name']}: not in the project yet; kept in streams.toml")
            out.append(old)
    return out, warnings


def plan_push(streams: list[dict], remote: list[dict], by_path: dict[str, dict]) -> list[dict]:
    """Writes needed to bring the project in line with streams.toml; nothing for what matches.

    Each write is {"stream", "kind": "create"|"field"|"body", ...}.
    """
    by_issue = {r["issue"]: r for r in remote}
    writes = []
    for stream in streams:
        if "issue" not in stream:
            writes.append({"stream": stream, "kind": "create"})
            continue
        current = by_issue.get(stream["issue"])
        if current is None:
            raise SyncError(f"{stream['name']}: issue #{stream['issue']} is not in the project")
        wanted = {"Next": stream["next"], "Where": stream["where"], **derived(stream, by_path)}
        have = {
            "Next": current["next"],
            "Where": current["where"],
            "Waiting on": current["waiting"],
            "Items updated": current["updated"],
        }
        for field, value in wanted.items():
            if value is not None and value != have[field]:
                writes.append({"stream": stream, "kind": "field", "field": field, "value": value, "current": current})
        _, issue_items = split_body(current["body"])
        if issue_items != stream["items"] or not BLOCK.search(current["body"]):
            body = render_body(current["body"], stream["items"], by_path)
            if body != current["body"]:
                writes.append({"stream": stream, "kind": "body", "body": body, "current": current})
    return writes


def render_toml(streams: list[dict]) -> str:
    header = [
        f"# The streams of work, cached from the GitHub project \"AircraftDesign streams\" ({ORG}, project {PROJECT}).",
        "# `scripts/streams_sync.py pull` refreshes status, issue and order from the project; `push` sends",
        "# `next`, `where`, the items and the derived fields back. Edit `next`, `where` and `items` here.",
        "# Items are paths under docs/ without the .md. Run scripts/status_board.py after editing.",
    ]
    out = ["\n".join(header)]
    for s in streams:
        lines = ["[[stream]]", f"name = {json.dumps(s['name'], ensure_ascii=False)}"]
        if "issue" in s:
            lines.append(f"issue = {s['issue']}")
        lines.append(f"status = {json.dumps(s['status'])}")
        lines.append(f"next = {json.dumps(s['next'], ensure_ascii=False)}")
        lines.append(f"where = {json.dumps(s['where'], ensure_ascii=False)}")
        lines.append(f"items = {json.dumps(s['items'])}")
        out.append("\n".join(lines))
    return "\n\n".join(out) + "\n"


# --- commands ------------------------------------------------------------------------------


def load_toml() -> list[dict]:
    return tomllib.loads(status_board.STREAMS.read_text(encoding="utf-8")).get("stream", [])


def items_by_path() -> dict[str, dict]:
    found = [status_board.parse(p) for p in status_board.sources()]
    return {i["link"].removesuffix(".md"): i for i in found}


def set_field(project: dict, write: dict) -> None:
    field = project["fields"][write["field"]]
    value = write["value"]
    flag = {"Next": "--text", "Where": "--text", "Items updated": "--date"}.get(write["field"])
    args = [
        "project", "item-edit", "--id", write["current"]["item_id"],
        "--project-id", project["id"], "--field-id", field["id"],
    ]  # fmt: skip
    if flag:
        args += [flag, value]
    else:
        args += ["--single-select-option-id", field["options"][value]]
    gh(*args)


def create_stream(project: dict, stream: dict, by_path: dict[str, dict]) -> int:
    body = render_body("What this stream is for.", stream["items"], by_path)
    url = gh("issue", "create", "-R", REPO, "--title", stream["name"], "--label", LABEL, "--body", body).strip()
    number = int(url.rsplit("/", 1)[1])
    added = json.loads(gh("project", "item-add", str(PROJECT), "--owner", ORG, "--url", url, "--format", "json"))
    status = project["fields"]["Status"]
    gh(
        "project", "item-edit", "--id", added["id"], "--project-id", project["id"],
        "--field-id", status["id"], "--single-select-option-id", status["options"][stream.get("status", "Next")],
    )  # fmt: skip
    return number


def cmd_pull(args) -> int:
    remote = fetch()["streams"]
    merged, warnings = merge_pull(load_toml(), remote, args.items_from_issue)
    status_board.STREAMS.write_text(render_toml(merged), encoding="utf-8")
    for warning in warnings:
        print(f"warning: {warning}", file=sys.stderr)
    print(f"{len(merged)} streams pulled")
    return 0


def cmd_push(args) -> int:
    project = fetch()
    by_path = items_by_path()
    streams = load_toml()
    writes = plan_push(streams, project["streams"], by_path)
    if not writes:
        print("nothing to push")
        return 0
    for write in writes:
        label = write.get("field") or write["kind"]
        print(f"{write['stream']['name']}: {label}")
    if args.dry_run:
        return 0
    changed = False
    for write in writes:
        stream = write["stream"]
        if write["kind"] == "create":
            stream["issue"] = create_stream(project, stream, by_path)
            stream.setdefault("status", "Next")
            changed = True
        elif write["kind"] == "field":
            set_field(project, write)
        else:
            graphql(
                "mutation($id: ID!, $body: String!) { updateIssue(input: {id: $id, body: $body}) { issue { id } } }",
                id=write["current"]["issue_id"], body=write["body"],
            )  # fmt: skip
    if changed:
        # The project lists new items a moment after they are added, so wait for them.
        wanted = {s["issue"] for s in streams if "issue" in s}
        for _ in range(10):
            project = fetch()
            if wanted <= {r["issue"] for r in project["streams"]}:
                break
            time.sleep(2)
        status_board.STREAMS.write_text(render_toml(merge_pull(streams, project["streams"])[0]), encoding="utf-8")
        for write in plan_push(load_toml(), project["streams"], by_path):
            if write["kind"] == "field":
                set_field(project, write)
    return 0


def cmd_new(args) -> int:
    streams = load_toml()
    if any(s["name"] == args.name for s in streams):
        raise SyncError(f"{args.name}: a stream of that name exists")
    streams.append(
        {"name": args.name, "status": args.status, "next": args.next, "where": "not started", "items": []}
    )
    status_board.STREAMS.write_text(render_toml(streams), encoding="utf-8")
    return cmd_push(argparse.Namespace(dry_run=False))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    pull = sub.add_parser("pull")
    pull.add_argument("--items-from-issue", action="store_true")
    push = sub.add_parser("push")
    push.add_argument("--dry-run", action="store_true")
    new = sub.add_parser("new")
    new.add_argument("name")
    new.add_argument("--status", default="Next", choices=status_board.STREAM_STATUSES)
    new.add_argument("--next", default="Decide what this stream is for")
    args = parser.parse_args(argv)
    try:
        return {"pull": cmd_pull, "push": cmd_push, "new": cmd_new}[args.command](args)
    except SyncError as error:
        print(f"streams_sync: {error}; nothing changed", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

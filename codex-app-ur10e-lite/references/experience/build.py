"""Search the UR10e field notes, or render a portable offline index."""
import argparse
import csv
import json
import re
from html import escape
from pathlib import Path

BASE = Path(__file__).resolve().parent
FIELDS = "id stage title cause reuse verify keywords".split()
LABELS = {"cause": "原因与线索", "reuse": "处理方法", "verify": "怎样核对"}


def records():
    with (BASE / "lessons.tsv").open(encoding="utf-8", newline="") as src:
        reader = csv.DictReader(src, delimiter="\t")
        if reader.fieldnames != FIELDS:
            raise ValueError("Unexpected columns in lessons.tsv")
        seen = set()
        for row in reader:
            if None in row or not all(v and v.strip() for v in row.values()):
                raise ValueError(f"Invalid fields on line {reader.line_num}")
            number = row["id"]
            if not re.fullmatch("[A-Z]*[0-9]+", number) or number in seen:
                raise ValueError(f"Invalid or duplicate ID on line {reader.line_num}")
            seen.add(number)
            yield row


def matches(row, query):
    text = " ".join(row.values()).casefold()
    return all(word in text for word in query.casefold().split())


def html_page(data):
    cards = []
    for row in data:
        text = {k: escape(v) for k, v in row.items()}
        body = "".join(f"<dt>{label}</dt><dd>{text[k]}</dd>" for k, label in LABELS.items())
        cards.append(
            f'<details id="{text["id"]}" data-stage="{text["stage"]}" '
            f'data-keywords="{text["keywords"]}">'
            f'<summary><code>{text["id"]}</code><strong>{text["title"]}</strong>'
            f'<small>{text["stage"]}</small></summary><dl>{body}</dl>'
            f'<a href="#{text["id"]}">定位到本条 #{text["id"]}</a></details>'
        )
    options = "".join(f"<option>{escape(k)}</option>" for k in dict.fromkeys(r["stage"] for r in data))
    template = (BASE / "page.html").read_text(encoding="utf-8")
    return template.replace("{{options}}", options).replace("{{cards}}", "\n".join(cards))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--find", default="", metavar="WORDS", help="Match every space-separated term")
    cli.add_argument("--stage", help="Exact topic name")
    cli.add_argument("--id", help="Exact note ID, e.g. P1 or 01")
    output = cli.add_mutually_exclusive_group()
    output.add_argument("--json", action="store_true")
    output.add_argument("--html", type=Path, metavar="PAGE", help="Write a standalone HTML index")
    args = cli.parse_args()
    hits = [r for r in records() if (not args.id or args.id.upper() == r["id"])
            and (not args.stage or args.stage == r["stage"]) and matches(r, args.find)]
    if args.json:
        print(json.dumps(hits, ensure_ascii=False, indent=2))
    elif args.html:
        if args.html.resolve() in {BASE / name for name in ("page.html", "lessons.tsv", "build.py")}:
            cli.error("Output would overwrite the source")
        args.html.write_text(html_page(hits), encoding="utf-8")
    elif not hits:
        print("没有匹配的经验条目。")
    else:
        for row in hits:
            print(f"{row['id']}  {row['stage']} · {row['title']}")
            for key, label in LABELS.items():
                print(f"  {label}  {row[key]}")
            print()


if __name__ == "__main__":
    main()

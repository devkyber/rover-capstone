"""Check that relative Markdown links in the repository resolve.

Usage: python3 tools/check_docs.py
Web links are not fetched; only local files and #anchors are checked.
"""
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
LINK = re.compile(r"\[[^\]]*\]\(([^)\s]+)\)")
SKIP = {"build", "install", "log", "logs", "private", ".git", "node_modules"}


def anchors(path):
    out = set()
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("#"):
            title = line.lstrip("#").strip().lower()
            slug = re.sub(r"[^\w\- ]", "", title).replace(" ", "-")
            out.add(slug)
    return out


def main():
    bad = []
    for md in ROOT.rglob("*.md"):
        if md.name.endswith(".local.md") or SKIP & set(md.relative_to(ROOT).parts):
            continue
        in_code = False
        for n, line in enumerate(md.read_text(encoding="utf-8").splitlines(), 1):
            if line.startswith("```"):
                in_code = not in_code
            if in_code:
                continue
            for target in LINK.findall(line):
                if re.match(r"^[a-z]+:", target):
                    continue
                file_part, _, anchor = target.partition("#")
                dest = (md.parent / file_part).resolve() if file_part else md
                if not dest.exists():
                    bad.append(f"{md.relative_to(ROOT)}:{n}: missing {target}")
                elif anchor and dest.suffix == ".md" and anchor not in anchors(dest):
                    bad.append(f"{md.relative_to(ROOT)}:{n}: no anchor #{anchor}")
    for b in bad:
        print(b)
    print(f"{'FAIL' if bad else 'OK'}: {len(bad)} broken link(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

"""Validate local links and source metadata in the teaching repository."""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[1]
MARKDOWN = [ROOT / "README.md", *ROOT.glob("docs/**/*.md")]
LINK_PATTERN = re.compile(r"!?\[[^\]]*\]\(([^)]+)\)")


def main() -> int:
    broken: list[tuple[str, str]] = []
    characters = 0
    for file in MARKDOWN:
        text = file.read_text(encoding="utf-8")
        characters += len(text)
        for raw in LINK_PATTERN.findall(text):
            target = unquote(raw.split("#", 1)[0].strip())
            if not target or "://" in target or target.startswith("mailto:"):
                continue
            if not (file.parent / target).resolve().exists():
                broken.append((str(file.relative_to(ROOT)), raw))

    source_map = ROOT / "docs" / "03_论文原理解读" / "source_map.json"
    with source_map.open(encoding="utf-8") as stream:
        json.load(stream)

    paper = (ROOT / "docs" / "03_论文原理解读" / "paper.md").read_text(
        encoding="utf-8"
    )
    print(
        f"markdown_files={len(MARKDOWN)} characters={characters} "
        f"original_pairs={paper.count('**Original:**')} "
        f"chinese_pairs={paper.count('**中文:**')} broken_links={len(broken)}"
    )
    for file, target in broken:
        print(f"BROKEN {file}: {target}")
    return 1 if broken else 0


if __name__ == "__main__":
    sys.exit(main())

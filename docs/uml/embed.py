"""Refreshes the Mermaid blocks in docs/uml.md from the clang-uml output in docs/uml/*.mmd.

Run from the repo root after `clang-uml -g mermaid -g plantuml`. Each `## <title>` section of
docs/uml.md whose title matches a diagram's `title:` in .clang-uml gets that diagram's Mermaid.
"""

import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[2]
PAGE = ROOT / "docs" / "uml.md"
FRONT_MATTER = re.compile(r"^---\ntitle: (.*?)\n---\n", re.S)


def main():
    page = PAGE.read_text()
    for path in sorted((ROOT / "docs" / "uml").glob("*.mmd")):
        text = path.read_text()
        match = FRONT_MATTER.match(text)
        if not match:
            raise SystemExit(f"{path.name}: no title in its front matter")
        title, diagram = match.group(1).strip(), text[match.end():].strip()
        section = re.compile(
            r"(## " + re.escape(title) + r"\n\n```mermaid\n).*?(\n```)", re.S)
        page, count = section.subn(
            lambda m: m.group(1) + diagram + m.group(2), page)
        if count != 1:
            raise SystemExit(f"docs/uml.md has no '## {title}' section for {path.name}")
    PAGE.write_text(page)


if __name__ == "__main__":
    main()

"""Refreshes the Mermaid blocks in docs/uml.md from docs/uml/*.mmd.

Run from the repo root after clang-uml and abridge.py. Each `## <title>` section of docs/uml.md
whose title matches a diagram's `title:` gets that diagram's Mermaid; diagrams without a section
(the full overview) are skipped.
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
        # The section's first Mermaid block, after any text under the heading.
        section = re.compile(
            r"(^## " + re.escape(title) + r"\n(?:(?!^## ).)*?```mermaid\n).*?(^```)",
            re.S | re.M)
        page, count = section.subn(
            lambda m: m.group(1) + diagram + "\n" + m.group(2), page)
        if count == 0:
            print(f"skipped {path.name}: docs/uml.md has no '## {title}' section")
        elif count > 1:
            raise SystemExit(f"docs/uml.md has more than one '## {title}' section")
    PAGE.write_text(page)


if __name__ == "__main__":
    main()

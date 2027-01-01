#!/usr/bin/env python3
"""Lists British spellings in the repository's text files, or rewrites them with --fix.

A line that contains "old spelling" is left alone.
"""
import re
import subprocess
import sys

TEXT = re.compile(r"\.(cpp|hpp|h|md|py|txt|cmake|yaml|yml|qrc|desktop|sh|ps1|in|json|html|bat|nsi|cff|manifest)$")

# pattern (matched in any case, also inside identifiers) -> American spelling in lower case
WORDS = [
    (r"colour", "color"), (r"behaviour", "behavior"), (r"neighbour", "neighbor"), (r"honour", "honor"),
    (r"favour", "favor"), (r"harbour", "harbor"),
    (r"centred", "centered"), (r"centring", "centering"), (r"centre", "center"),
    (r"metre", "meter"), (r"litre", "liter"), (r"fibre", "fiber"), (r"calibre", "caliber"),
    (r"grey(?!hound)", "gray"), (r"licenc(?=e)", "licens"), (r"(?<![a-z])defence", "defense"), (r"practis(?=e|ing)", "practic"),
    (r"travell", "travel"), (r"levell", "level"), (r"labell", "label"), (r"modell", "model"), (r"signall", "signal"),
    (r"totall(?=ed|ing)", "total"), (r"cancell(?=ed|ing)", "cancel"), (r"focuss", "focus"),
    (r"(recogn|summar|organ|initial|normal|optim|serial|synchron|visual|priorit|util|custom|linear|minim|maxim|memor"
     r"|categor|general|emphas|apolog|parametr|quant|digit|raster)is(?=e|ing|ation)", r"\1iz"),
    (r"(special|real)is(?=e\b|ed|es\b|ing|ation)", r"\1iz"),
    (r"analys(?=ed|ing|er|e\b)", "analyz"),
    (r"(toward|afterward|backward|forward|upward|downward|onward)s", r"\1"),
    (r"amongst", "among"), (r"whilst", "while"), (r"learnt", "learned"), (r"artefact", "artifact"),
    (r"judgement", "judgment"), (r"acknowledgement", "acknowledgment"), (r"anticlockwise", "counterclockwise"),
    (r"\bkerb", "curb"), (r"storeys", "stories"), (r"storey", "story"), (r"manoeuvre", "maneuver"),
    (r"catalogue", "catalog"), (r"sceptic", "skeptic"), (r"\bageing\b", "aging"), (r"\bmaths\b", "math"),
    (r"\bfulfil\b", "fulfill"), (r"\benrol\b", "enroll"), (r"\bprogramme(?!r)", "program"), (r"\btyre", "tire"),
    (r"\bmould", "mold"), (r"\bper cent\b", "percent"),
]
URL = re.compile(r"(https?://[^\s)\"'>]+)")


def like(found, word):
    if found.isupper() and len(found) > 1:
        return word.upper()
    return word[0].upper() + word[1:] if found[0].isupper() else word


def american(line):
    parts = URL.split(line)
    for i in range(0, len(parts), 2):  # the odd ones are links
        for pattern, word in WORDS:
            parts[i] = re.sub(pattern, lambda m: like(m.group(0), m.expand(word)), parts[i], flags=re.IGNORECASE)
    return "".join(parts)


def main():
    fix = "--fix" in sys.argv[1:]
    root = subprocess.check_output(["git", "rev-parse", "--show-toplevel"], text=True).strip()
    listed = subprocess.check_output(["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
                                     cwd=root, text=True).split("\0")
    found = 0
    for name in listed:
        if not TEXT.search(name) or name.startswith(("upstream/", ".claude/skills/american-english/", "plugins/.vscode/")):
            continue
        path = f"{root}/{name}"
        try:
            with open(path, encoding="utf-8", newline="") as file:
                lines = file.readlines()
        except (FileNotFoundError, UnicodeDecodeError):
            continue
        new = [line if "old spelling" in line else american(line) for line in lines]
        changed = [(n, old) for n, (old, now) in enumerate(zip(lines, new), 1) if old != now]
        found += len(changed)
        if fix and changed:
            with open(path, "w", encoding="utf-8", newline="") as file:
                file.writelines(new)
        elif not fix:
            for n, old in changed:
                print(f"{name}:{n}: {old.strip()[:150]}")
    print(f"{found} lines {'rewritten' if fix else 'with British spelling'}", file=sys.stderr)
    return 0 if fix or not found else 1


if __name__ == "__main__":
    sys.exit(main())

---
name: american-english
description: Use when writing or editing anything in this repository - UI labels, messages, command-line help, reports, docs, comments or identifiers - and before committing it.
---

# American English

Everything in this repository is written in American (US) English: color, meter, center, gray, license, neighbor,
recognize, analyze, traveled, labeled, toward, curb. This applies to what people read and to names in the code.

## Check before committing

```bash
python3 .claude/skills/american-english/us_english.py         # lists British spellings; exit 1 if any
python3 .claude/skills/american-english/us_english.py --fix   # rewrites them
```

Read the diff after `--fix`. The script knows common words only, so a word it passes can still be British.

## Old spellings that must stay

Files that users already have may hold British spellings, such as `metres` as a map's units. **Write the American
spelling and keep reading the old one**, with a test for the old file. Do the same for names that another library
defines, such as PROJ's unit `metre`. Put `old spelling` in a comment on that line, and the script leaves it alone.

`upstream/` is someone else's code and is not changed.

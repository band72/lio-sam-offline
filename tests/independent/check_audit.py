#!/usr/bin/env python3
"""Checks the audit trail of a map folder, without lio-sam-offline.

    python3 tests/independent/check_audit.py MAP

Says whether the chain of hashes is whole, and whether the files are those that were saved last.
Ends with 1 if not.
"""
import csv
import hashlib
import sys
from pathlib import Path


def main(folder):
    lines = (folder / "audit-trail.csv").read_bytes().split(b"\n")[1:-1]
    problems, previous, saved = [], "", None
    for number, line in enumerate(lines, 1):
        body, _, own = line.rpartition(b",")
        cells = next(csv.reader([line.decode()]))
        if hashlib.sha256(body).hexdigest() != own.decode():
            problems.append(f"step {number} was changed")
        elif cells[16] != previous or cells[0] != str(number):
            problems.append(f"step {number} does not follow the one before")
        previous = own.decode()
        if cells[2] == "save":
            saved = cells[15]
    for entry in (saved or "").split("; "):
        if entry:
            name, _, sha = entry.split("|")
            file = folder / name
            if not file.exists() or hashlib.sha256(file.read_bytes()).hexdigest() != sha:
                problems.append(f"{name} is not as it was saved")
    print(*problems or [f"{len(lines)} steps: the chain is whole, and the files are those saved last"], sep="\n")
    print("fingerprint:", previous)
    return 1 if problems else 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    sys.exit(main(Path(sys.argv[1])))

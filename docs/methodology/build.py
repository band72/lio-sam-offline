#!/usr/bin/env python3
"""Makes the pictures of the equations, and a PDF of docs/guide/methodology.md.

    python3 docs/methodology/build.py [PAPER.pdf]

Needs pdflatex, pdftocairo and Google Chrome. Run it after changing equations.txt or the paper.
"""
import html
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
PAPER, PICTURES = HERE.parent / "guide/methodology.md", HERE.parent / "images/methodology"
TEX = r"""\documentclass[border=3pt]{standalone}
\usepackage{amsmath,amssymb,lmodern}
\begin{document}$\displaystyle %s$\end{document}"""


def picture(name, latex, folder):
    (folder / f"{name}.tex").write_text(TEX % latex)
    subprocess.run(["pdflatex", "-interaction=batchmode", "-halt-on-error", f"{name}.tex"], cwd=folder, check=True,
                   stdout=subprocess.DEVNULL)
    pdf = str(folder / f"{name}.pdf")
    subprocess.run(["pdftocairo", "-png", "-singlefile", "-r", "115", pdf, str(PICTURES / name)], check=True)
    subprocess.run(["pdftocairo", "-svg", pdf, str(folder / f"{name}.svg")], check=True)


def inline(text):
    kept = []

    def keep(m):
        kept.append(m.group(0))
        return f"\0{len(kept) - 1}\0"

    text = re.sub(r"</?su[bp]>", keep, text)
    text = html.escape(text, quote=False)
    text = re.sub("\0(\\d+)\0", lambda m: kept[int(m.group(1))], text)
    text = re.sub(r"`([^`]+)`", r"<code>\1</code>", text)

    def link(m):
        to = m.group(2)
        return f'<a href="{to}">{m.group(1)}</a>' if to.startswith(("http", "#")) else m.group(1)

    text = re.sub(r"\[([^\]]+)\]\(([^)]+)\)", link, text)
    text = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", text)
    return re.sub(r"(?<![\w*])\*([^*]+)\*(?!\w)", r"<i>\1</i>", text)


def slug(text):
    return "".join("-" if c == " " else c for c in text.lower() if c.isalnum() or c in " -_")


def to_html(lines, folder):
    out, i = [], 0
    item = re.compile(r"^(-|\d+\.) +(.*)")
    while i < len(lines):
        line = lines[i]
        if not line.strip():
            i += 1
        elif line.startswith("```"):
            end = next(j for j in range(i + 1, len(lines)) if lines[j].startswith("```"))
            out.append("<pre>" + html.escape("\n".join(lines[i + 1:end])) + "</pre>")
            i = end + 1
        elif m := re.match(r"(#+) (.*)", line):
            n = len(m.group(1))
            out.append(f'<h{n} id="{slug(m.group(2))}">{inline(m.group(2))}</h{n}>')
            i += 1
        elif m := re.match(r"!\[(.*)\]\(.*/(\w+)\.png\)", line):
            svg = (folder / f"{m.group(2)}.svg").read_text()
            svg = re.sub(r"<\?xml.*?\?>", "", svg)
            svg = re.sub(r'(width|height)="([\d.]+)"', r'\1="\2pt"', svg, count=2)  # as large as in LaTeX
            for mark in ("glyph", "clip"):  # names must differ between the pictures in one page
                svg = svg.replace(f'"{mark}', f'"{m.group(2)}-{mark}').replace(f"#{mark}", f"#{m.group(2)}-{mark}")
            out.append(f'<div class=eq role=img aria-label="{html.escape(m.group(1))}">{svg}</div>')
            i += 1
        elif line.startswith("|"):
            rows = []
            while i < len(lines) and lines[i].startswith("|"):
                rows.append([inline(c.strip()) for c in lines[i].strip().strip("|").split("|")])
                i += 1
            head = "".join(f"<th>{c}</th>" for c in rows[0])
            body = "".join("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for r in rows[2:])
            out.append(f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>")
        elif line.startswith(">"):
            inner = []
            while i < len(lines) and lines[i].startswith(">"):
                inner.append(lines[i][1:].removeprefix(" "))
                i += 1
            out.append("<blockquote>" + to_html(inner, folder) + "</blockquote>")
        elif m := item.match(line):
            kind, items = "ul" if m.group(1) == "-" else "ol", []
            while i < len(lines) and lines[i].strip() and not lines[i].startswith("#"):
                if m := item.match(lines[i]):
                    items.append(m.group(2))
                else:
                    items[-1] += " " + lines[i].strip()
                i += 1
            out.append(f"<{kind}>" + "".join(f"<li>{inline(t)}</li>" for t in items) + f"</{kind}>")
        else:
            text = []
            while i < len(lines) and lines[i].strip() and not re.match(r"[|>#]|```|!\[|- |\d+\. ", lines[i]):
                text.append(lines[i].strip())
                i += 1
            out.append("<p>" + inline(" ".join(text)) + "</p>")
    return "\n".join(out)


STYLE = """
@page{size:letter;margin:22mm 20mm 20mm;@bottom-center{content:counter(page) " / " counter(pages);font:9pt 'Noto Serif',serif;color:#444}}
body{font:10.3pt/1.42 'Noto Serif','DejaVu Serif',serif;color:#111;margin:0}
h1{font-size:20pt;line-height:1.2;margin:0 0 6pt}h2{font-size:13.5pt;margin:20pt 0 6pt;border-bottom:.6pt solid #888;padding-bottom:2pt}
h3{font-size:11pt;margin:13pt 0 4pt}h2,h3{break-after:avoid}p{margin:5pt 0}li{margin:2pt 0}ul,ol{margin:5pt 0;padding-left:18pt}
table{border-collapse:collapse;width:100%;margin:8pt 0;font-size:9pt;line-height:1.32}th,td{border:.5pt solid #999;padding:3pt 5pt;text-align:left;vertical-align:top}
th{background:#eef1f4}thead{display:table-header-group}tr{break-inside:avoid}.eq{text-align:center;margin:8pt 0;break-inside:avoid}.eq svg{max-width:100%;height:auto}p:has(+.eq),.eq:has(+.eq),p:has(+table),p:has(+ul){break-after:avoid}
pre{font:8.6pt/1.25 'DejaVu Sans Mono',monospace;background:#f5f6f7;padding:7pt 10pt;break-inside:avoid}code{font:8.8pt 'DejaVu Sans Mono',monospace}
blockquote{margin:8pt 0;padding:3pt 11pt;border-left:3pt solid #2563a8;background:#f5f8fb}a{color:#174a82;text-decoration:none}
"""


def main():
    PICTURES.mkdir(parents=True, exist_ok=True)
    equations = [l.split(" | ", 1) for l in (HERE / "equations.txt").read_text().splitlines() if l and l[0] != "#"]
    with tempfile.TemporaryDirectory() as temporary:
        folder = Path(temporary)
        with ThreadPoolExecutor(4) as pool:
            list(pool.map(lambda e: picture(e[0].strip(), e[1], folder), equations))
        lines = [l for l in PAPER.read_text().splitlines() if not l.startswith("[Guide](")]
        page = f"<!DOCTYPE html><html lang=en><meta charset=utf-8><title>{lines[0][2:]}</title><style>{STYLE}</style>"
        (folder / "paper.html").write_text(page + to_html(lines, folder))
        if len(sys.argv) > 1:
            subprocess.run(["google-chrome", "--headless", "--disable-gpu", f"--user-data-dir={folder / 'chrome'}",
                            "--no-pdf-header-footer", f"--print-to-pdf={Path(sys.argv[1]).resolve()}", str(folder / "paper.html")], check=True, stderr=subprocess.DEVNULL)


if __name__ == "__main__":
    main()

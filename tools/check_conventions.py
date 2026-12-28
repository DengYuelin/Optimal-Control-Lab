"""Check course naming and mathematical markup from a clone, without MATLAB."""
from pathlib import Path
import re
import sys
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
errors = []


def check(condition, path, reason):
    if not condition:
        errors.append(f"{path.relative_to(ROOT)}: {reason}")


def read(path):
    return path.read_text(encoding="utf-8-sig")


def matlab_names():
    files = list(ROOT.glob("*.m"))
    for folder in ("+lab", "private", "tests"):
        files.extend((ROOT / folder).rglob("*.m"))
    for path in files:
        source = re.sub(r"\.\.\.[^\n]*\n[ \t]*", " ", read(path))
        if path.name == "runthis.m":  # Original script with no primary function
            continue
        match = re.match(r"(?:classdef\s+|function\s+(?:[^=\n]+=\s*)?)(\w+)", source)
        check(match and match[1] == path.stem, path, "primary name must match filename and case")
        if source.startswith("function "):
            heading = path.stem.upper() if path.stem.islower() else path.stem
            check(len(source.splitlines()) > 1 and
                  source.splitlines()[1].startswith(f"    % {heading}   "),
                  path, "expected an indented MATLAB help heading")
    return len(files)


def lessons():
    catalog = DOCS / "curriculum.md"
    rows = re.findall(r'<a id="s(\d+)-(\d+)"></a>\s*\*\*(.+?)\*\*(.*)', read(catalog))
    ids = [(int(c), int(n)) for c, n, *_ in rows]
    check(ids == [(c, n) for c, count in [(1, 23), (2, 20), (3, 26)] for n in range(1, count+1)],
          catalog, "expected 1.1–1.23, 2.1–2.20 and 3.1–3.26 in order")
    for chapter, number, title, _ in rows:
        check(title.startswith(f"{chapter}.{number}　"), catalog, f"title vs anchor: {title}")
    # Every published lesson now has both a runnable entry and an illustrated page.
    menu = read(ROOT / "run_lab.m")
    tables = {path: read(path).splitlines()
              for path in [ROOT / "README.md", DOCS / "experiment-index.md"]}
    chapter3 = [title.split("　", 1)[-1] for c, _, title, _ in rows if c == "3"]
    for chapter, number, title, row in rows:
        index = f"{chapter}.{number}"
        page = DOCS / f"lesson-{index}.md"
        entry = f"chapter{chapter}_{int(number):02d}"
        check(f"({page.name})" in row and f"(../{entry}.m)" in row, catalog, f"links for {index}")
        check(re.search(rf"@{entry}\b", menu), ROOT / "run_lab.m", f"missing {entry}")
        if not page.exists():
            continue  # The catalog link check reports the missing file.
        text = read(page)
        check(text.startswith(f"# {title}\n") and title.startswith(index + "　"), page, "title vs catalog")
        nav = text.splitlines()[2]
        for link in [f"curriculum.md#s{chapter}-{number}", "notation.md", f"../{entry}.m"]:
            check(f"({link})" in nav, page, f"expected navigation link to {link}")
        check(f"({page.stem}-results.png)" in text, page, "missing lesson result figure")
        if chapter == "3":
            for path, lines in tables.items():
                prefix = "docs/" if path == ROOT / "README.md" else ""
                link = f"[{title}]({prefix}{page.name})"
                matches = [line for line in lines if link in line and f"{entry}.m)" in line]
                check(len(matches) == 1, path, f"expected one matching title and entry for {index}")
            for step, label in [(-1, "上一节"), (1, "下一节")]:
                n = int(number) + step
                if 1 <= n <= len(chapter3):
                    other = f"[{label}　{chapter3[n-1]}](lesson-3.{n}.md)"
                    check(other in nav, page, f"check adjacent lesson title and link: {other}")
    # Check the original ID against the actual MATLAB mapping and both
    # navigation tables. One experiment may support multiple lessons.
    mapping = ROOT / "+lab/+racing/experiment_lesson.m"
    vector = re.search(r"syllabus\s*=\s*\[([\d\s]+)\]", read(mapping))
    ids = vector[1].split() if vector else []
    check(len(ids) == 16, mapping, "expected 16 primary racing lesson IDs")
    index = read(DOCS / "experiment-index.md").splitlines()
    for n, lesson in enumerate(ids, 1):
        page = DOCS / f"experiment-2.{n}.md"
        check(page.exists() and f"(../experiment2_{n:02d}.m)" in read(page),
              page, "original experiment must keep its own entry point")
        if page.exists():
            lines = [line for line in index if f'id="e2-{n}"' in line]
            anchor = f"(curriculum.md#s2-{lesson})"
            check(len(lines) == 1 and anchor in lines[0] and f"({page.name})" in lines[0],
                  page, "archived ID and lesson disagree with the experiment index")
            check(anchor in read(page) and "(notation.md)" in read(page),
                  page, "check lesson mapping in archive introduction")
    return len(rows)


def markdown(path):
    text = read(path)
    fences = re.findall(r"^```", text, re.M)
    check(len(fences) % 2 == 0, path, "unclosed code fence")
    text = re.sub(r"^```.*?^```[ \t]*$", "", text, flags=re.S | re.M)
    links = re.findall(r"\]\(([^)\n]+)\)", text)
    for link in links:
        url = urlsplit(link)
        if url.scheme or url.netloc:
            continue
        target = (path.parent / unquote(url.path)).resolve() if url.path else path
        if not target.exists() or not target.is_relative_to(ROOT):
            check(False, path, f"missing local link {link}")
        elif url.fragment and target.suffix == ".md":
            check(f'id="{url.fragment}"' in read(target), path, f"missing anchor {link}")
    text = re.sub(r"`[^`\n]*`", "", text)
    formulas = re.findall(r"\$\$(.*?)\$\$|\$([^\n$]+)\$", text, re.S)
    check(sum(4 if block else 2 for block, _ in formulas) == text.count("$"),
          path, "unmatched math delimiter")
    for block, inline in formulas:
        expr = block or inline
        check(not re.search(r"\\\\(?:times|mathbf|mathrm|alpha|theta|top)\b", expr),
              path, f"double escape in {expr[:70]}")
        braces = re.sub(r"\\[{}]", "", expr)
        check(braces.count("{") == braces.count("}"), path, f"unbalanced braces in {expr[:70]}")
        check(not re.search(r"\\rm\b|\\mathsf\s*\{?T\b|\^\{?T\b", expr),
              path, rf"use \mathrm and ^\top in {expr[:70]}")
        check(not re.search(r"\\sum_\{k=0\}|t_k=kT_s", expr),
              path, f"absolute course time starts at k=1, use i for a local offset in {expr[:70]}")
        if path.stem.startswith("lesson-3."):
            check(not re.search(r"[Ss]_\{\\mathrm\{lap\}\}", expr),
                  path, r"use L_{\mathrm{lap}} for lap length and L for wheelbase")
    for line in text.splitlines():
        if line.startswith("|"):
            for expr in re.findall(r"\$([^$]+)\$", line):
                check(not re.search(r"(?<!\\)\|", expr), path, rf"use \mid or \lvert in tables: {expr}")
    return len(links), len(formulas)


if __name__ == "__main__":
    count = matlab_names()
    entries = lessons()
    pages = [ROOT / "README.md", *sorted(DOCS.glob("*.md"))]
    links, formulas = map(sum, zip(*(markdown(page) for page in pages)))
    print(f"{entries} lessons, {count} MATLAB files, {len(pages)} Markdown files, "
          f"{links} link references, {formulas} formulas")
    if errors:
        sys.exit("\n".join(errors))
    print("Course conventions OK.")

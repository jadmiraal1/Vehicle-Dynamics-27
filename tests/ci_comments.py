#!/usr/bin/env python3
"""Flag every comment that a change adds, edits or deletes.

Run:  python3 tests/ci_comments.py [base-ref]

Comments are where a change can explain away a shortcut, and where a
[verify] or PROVISIONAL flag can quietly disappear. Neither moves a number,
so vd_golden cannot see it. This check lists every comment line that differs
between the working tree and where it branched off, so a person reads each one.

There is deliberately no override. A green run means no comment changed. A
red run means a person must read the listed lines and decide; the run stays
red. Any marker that could turn it green could also be written by whoever
made the change.

Covered: MATLAB comments (%, %{ %}, text after ...), lint pragmas (%#ok),
Python comments and docstrings. A change to this check or to the CI
workflow is also flagged, since that is the way to switch it off.
Moved but unchanged comments are not flagged.

Exit code 0 = no comment changed, 1 = comments changed, 2 = no base to
compare against.
"""

import ast
import io
import os
import re
import sys
import tokenize
from collections import Counter

from ci_git import ROOT, git, pick_base

GUARD_FILES = {"tests/ci_comments.py", "tests/ci_git.py"}
GUARD_DIRS = (".github/",)


def norm(text):
    return re.sub(r"\s+", " ", text).strip()


def m_split(line):
    """(code, comment) for one MATLAB line outside a block comment."""
    quote = None
    prev = ""
    i = 0
    while i < len(line):
        c = line[i]
        if quote:
            if c == quote:
                if line[i + 1:i + 2] == quote:
                    i += 2
                    continue
                quote = None
        elif c == "%":
            return line[:i], line[i:]
        elif line.startswith("...", i):
            return line[:i + 3], line[i + 3:]
        elif c == '"':
            quote = '"'
        elif c == "'" and not (prev and (prev.isalnum() or prev in "_)]}.'")):
            quote = "'"
        prev = c
        i += 1
    return line, ""


def m_comments(text):
    out = []
    in_block = 0
    for n, line in enumerate(text.split("\n"), 1):
        s = line.strip()
        if s == "%{":
            in_block += 1
            continue
        if s == "%}" and in_block:
            in_block -= 1
            continue
        if in_block:
            if s:
                out.append((n, norm(s)))
            continue
        _, com = m_split(line)
        t = norm(com.lstrip("%")) if com.startswith("%") else norm(com)
        if com.startswith("%#"):
            t = norm(com)
        if t:
            out.append((n, t))
    return out


def py_comments(text):
    out = []
    try:
        for tok in tokenize.generate_tokens(io.StringIO(text).readline):
            if tok.type == tokenize.COMMENT and not (tok.start[0] == 1 and tok.string.startswith("#!")):
                t = norm(tok.string.lstrip("#"))
                if t:
                    out.append((tok.start[0], t))
    except (tokenize.TokenError, IndentationError, SyntaxError):
        return None
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return None
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            doc = ast.get_docstring(node, clean=False)
            if doc:
                line = node.body[0].lineno
                for k, para in enumerate(doc.split("\n")):
                    if para.strip():
                        out.append((line + k, "docstring: " + norm(para)))
    return out


def comments(path, text):
    if text is None:
        return []
    text = text.replace("\r\n", "\n")
    if path.endswith(".m"):
        return m_comments(text)
    return py_comments(text)


def old_text(base, path):
    r = git("show", f"{base}:{path}")
    return r.stdout if r.returncode == 0 else None


def new_text(path):
    p = os.path.join(ROOT, path)
    if not os.path.isfile(p):
        return None
    with open(p, encoding="utf-8", errors="replace") as f:
        return f.read()


def changed_files(base):
    """(status, old_path, new_path) for every file that differs from base."""
    r = git("diff", "--name-status", "-M", base)
    if r.returncode != 0:
        return None
    out = []
    for line in r.stdout.splitlines():
        parts = line.split("\t")
        st = parts[0][0]
        if st == "R":
            out.append(("R", parts[1], parts[2]))
        else:
            out.append((st, parts[1], parts[1]))
    for p in git("ls-files", "--others", "--exclude-standard").stdout.splitlines():
        out.append(("A", p, p))
    return out


def main():
    base, how = pick_base(sys.argv)
    print("=" * 62)
    print("COMMENT CHANGES  (every added, edited or deleted comment)")
    print("=" * 62)
    if base is None:
        print("  FAIL  no base commit to compare against")
        return 2
    fork = git("merge-base", base, "HEAD")
    if fork.returncode != 0:
        print(f"  FAIL  no common commit with {base}")
        return 2
    base = fork.stdout.strip()
    files = changed_files(base)
    if files is None:
        print(f"  FAIL  git diff against {base} failed")
        return 2
    print(f"  base {base[:7]} ({how}); {len(files)} file(s) changed")

    findings = 0
    guard_hits = [n for _, o, n in files
                  if n in GUARD_FILES or o in GUARD_FILES or n.startswith(GUARD_DIRS) or o.startswith(GUARD_DIRS)]
    for p in sorted(set(guard_hits)):
        print(f"  FAIL  guardrail changed: {p}")
        findings += 1

    for st, old_p, new_p in sorted(files, key=lambda f: f[2]):
        if not new_p.endswith((".m", ".py")):
            continue
        if st == "D":
            n = len(comments(old_p, old_text(base, old_p)))
            print(f"  NOTE  {old_p} deleted ({n} comment lines went with it)")
            continue
        before = comments(old_p, old_text(base, old_p) if st != "A" else None)
        after = comments(new_p, new_text(new_p))
        if before is None or after is None:
            print(f"  FAIL  {new_p}: could not parse; read its diff by hand")
            findings += 1
            continue
        added = Counter(t for _, t in after) - Counter(t for _, t in before)
        removed = Counter(t for _, t in before) - Counter(t for _, t in after)
        if not added and not removed:
            continue
        label = new_p if old_p == new_p else f"{old_p} -> {new_p}"
        print(f"  FAIL  {label}: {sum(added.values())} added, {sum(removed.values())} removed")
        for n, t in before:
            if removed[t] > 0:
                removed[t] -= 1
                print(f"        - {n:>4}  {t}")
                findings += 1
        for n, t in after:
            if added[t] > 0:
                added[t] -= 1
                print(f"        + {n:>4}  {t}")
                findings += 1

    print()
    if findings == 0:
        print("  PASS  no comment changed")
        return 0
    print(f"  {findings} comment line(s) to read. This check has no override: read each")
    print("  line above against the code it sits on. A comment that explains away")
    print("  a shortcut, or a deleted [verify] / PROVISIONAL flag, is the thing to")
    print("  catch. Leave the run red once you are satisfied; the next change")
    print("  that touches no comment will be green.")
    return 1


if __name__ == "__main__":
    sys.exit(main())

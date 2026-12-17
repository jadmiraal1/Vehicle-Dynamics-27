"""Git helpers shared by the CI scripts that compare a change against its base."""

import os
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def git(*args):
    return subprocess.run(["git"] + list(args), cwd=ROOT,
                          capture_output=True, text=True)


def resolves(ref):
    return bool(ref) and git("rev-parse", "--verify", "--quiet", ref + "^{commit}").returncode == 0


def pick_base(argv):
    """The commit this change is compared against, and how it was chosen.

    Order: an explicit argument; the pull-request target branch (BASE_REF);
    the commit before a push (BEFORE_SHA, github.event.before); origin/main
    when it differs from HEAD; HEAD~1. On a direct push to main, origin/main
    IS the pushed commit, so it cannot be the base there."""
    if len(argv) > 1 and argv[1]:
        return argv[1], "argument"
    for env in ("BASE_REF", "GITHUB_BASE_REF"):
        v = os.environ.get(env)
        if v:
            return (v if resolves(v) else f"origin/{v}"), "pull-request target"
    before = os.environ.get("BEFORE_SHA", "")
    if before and set(before) != {"0"}:
        if resolves(before):
            return before, "commit before this push"
    head = git("rev-parse", "HEAD").stdout.strip()
    if resolves("origin/main") and git("rev-parse", "origin/main").stdout.strip() != head:
        return "origin/main", "origin/main"
    if resolves("HEAD~1"):
        return "HEAD~1", "previous commit (fallback)"
    return None, "none"

#!/usr/bin/env python3
"""Pre-push scan: look for things that must not reach the public repository.

The script holds PATTERNS only, never real values. Exact private strings (tokens, host
names, addresses, device serials, user names, local work-folder and private note file names) go one per line into the UNTRACKED file
``.git/info/prepush-denylist`` of your clone; they are matched literally, case-insensitive,
and never printed in full.

Usage (from the repository root):

    python tools/prepush_scan.py                      # scan the tracked tree (HEAD)
    python tools/prepush_scan.py --range origin/phoenix..HEAD
                                                      # scan new commits: messages AND diffs
    git log -p origin/phoenix..HEAD | python tools/prepush_scan.py --stdin

Exit status: 0 = no blocking hit, 1 = at least one blocking hit, 2 = usage error.
Kinds marked "warn" are reported but do not fail the scan.

Allow a reviewed hit by adding ``path:line kind`` (or ``path * kind``) to
``tools/prepush_allow.txt``.
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

# (kind, regex, blocking)
PATTERNS = [
    ("private-key", r"-----BEGIN [A-Z ]*PRIVATE KEY-----", True),
    ("github-token", r"\b(gh[pousr])_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,}", True),
    ("api-key", r"\bsk-(ant-)?[A-Za-z0-9_-]{20,}|\bAKIA[0-9A-Z]{16}\b|\bAIza[0-9A-Za-z_-]{35}\b|\bxox[abpr]-", True),
    ("bearer", r"(?i)\bbearer\s+[A-Za-z0-9._=-]{16,}", True),
    ("secret-assign", r"(?i)(token|secret|passw(or)?d|api[_-]?key|credential)\w*\s*[:=]\s*['\"][^'\"\s]{12,}['\"]", True),
    ("url-secret", r"(?i)[?&](token|key|sig|auth|password)=[^&\s]{8,}", True),
    ("url-userinfo", r"[a-z][a-z0-9+.-]*://[^/\s:@]+:[^/\s@]+@", True),
    ("lan-ip", r"\b192\.168\.\d{1,3}\.\d{1,3}\b|\b10\.\d{1,3}\.\d{1,3}\.\d{1,3}\b|\b172\.(1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3}\b", True),
    ("ssh-login", r"\b[a-z_][a-z0-9_-]*@\d{1,3}(\.\d{1,3}){3}\b", True),
    ("serial-by-id", r"/dev/serial/by-id/[A-Za-z0-9]", True),
    ("mac-serial", r"\b([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}\b", True),
    ("user-path", r"(?i)\b[A-Z]:[\\/]+Users[\\/]+[A-Za-z0-9._-]+|(?<![\w/])/home/[a-z][a-z0-9_-]+/|(?<![\w/])/Users/[A-Za-z][A-Za-z0-9._-]+/", True),
    ("cloud-drive", r"(?i)My Drive[\\/]|Google ?Drive[\\/]|OneDrive[\\/]", True),
    ("video-host", r"(?i):8095\b|vid_push", True),
    ("owner-narration", r"(?i)\bowner('s)? (said|says|wrote|asked|decided|chose|answered|wants|confirmed|msg|message)\b", False),
    ("question-number", r"\b[QA](2\d|[3-9]\d|1\d\d)\b(?![-.]\d)", False),
    ("vendor-manual-text", r"(?i)\.parameter-research|pdf\.txt\b", True),
]

# Fake device identifiers allowed in tests.
MAC_FAKES = re.compile(r"(?i)^(00:00:00:00:00:[0-9a-f]{2}|02:00:00:00:00:[0-9a-f]{2}|aa:bb:cc:dd:ee:ff|ff:ff:ff:ff:ff:ff|de:ad:be:ef:00:[0-9a-f]{2})$")
# Documentation addresses (RFC 5737) and loopback are fine; the IP regex never matches them anyway.

BAD_EXT = {".exe", ".dll", ".bin", ".elf", ".etl", ".acraw", ".ibt", ".lfscap", ".avi", ".mp4", ".pdf"}
BAD_PATH = re.compile(r"(^|/)\.parameter-research/|(^|/)token$|\.env$|(^|/)engine_settings\.json$")
MAX_BLOB = 1024 * 1024
SKIP_SELF = {"tools/prepush_scan.py", "tools/prepush_allow.txt"}

COMPILED = [(k, re.compile(rx), b) for k, rx, b in PATTERNS]


def git(*args: str) -> str:
    return subprocess.run(["git", *args], check=True, capture_output=True, text=True,
                          encoding="utf-8", errors="replace").stdout


def load_denylist(root: Path) -> list[str]:
    try:
        gitdir = Path(git("rev-parse", "--git-common-dir").strip())
        if not gitdir.is_absolute():
            gitdir = root / gitdir
        p = gitdir / "info" / "prepush-denylist"
        return [l.strip() for l in p.read_text(encoding="utf-8").splitlines()
                if l.strip() and not l.lstrip().startswith("#")]
    except (OSError, subprocess.CalledProcessError):
        return []


def load_allow(root: Path) -> set[tuple[str, str, str]]:
    out = set()
    p = root / "tools" / "prepush_allow.txt"
    if p.exists():
        for l in p.read_text(encoding="utf-8").splitlines():
            l = l.split("#", 1)[0].strip()
            if not l:
                continue
            parts = l.split()
            if len(parts) == 2 and ":" in parts[0]:
                path, line = parts[0].rsplit(":", 1)
                out.add((path, line, parts[1]))
            elif len(parts) == 3:
                out.add((parts[0], parts[1], parts[2]))
    return out


def mask(s: str) -> str:
    return s[:2] + "*" * max(0, len(s) - 2) if len(s) > 2 else "**"


def scan_line(text: str, deny: list[str]):
    for kind, rx, blocking in COMPILED:
        for m in rx.finditer(text):
            if kind == "mac-serial" and MAC_FAKES.match(m.group(0)):
                continue
            yield kind, m.group(0), blocking
    low = text.lower()
    for d in deny:
        if d.lower() in low:
            yield "denylist", mask(d), True


def report(hits, allow):
    blocking = 0
    for path, line, kind, what, is_block in hits:
        if (path, str(line), kind) in allow or (path, "*", kind) in allow:
            continue
        tag = "BLOCK" if is_block else "warn "
        blocking += is_block
        print(f"{tag} {kind:18s} {path}:{line}: {what[:80]}")
    return blocking


def scan_tree(root: Path, deny, allow) -> int:
    files = git("ls-files", "-z").split("\0")
    hits = []
    for f in files:
        if not f or f in SKIP_SELF:
            continue
        if Path(f).suffix.lower() in BAD_EXT or BAD_PATH.search(f):
            hits.append((f, 0, "file-rule", f, True))
        p = root / f
        try:
            if p.stat().st_size > MAX_BLOB:
                hits.append((f, 0, "large-file", f"{p.stat().st_size} bytes", True))
            data = p.read_bytes()
        except OSError:
            continue
        if b"\0" in data[:8192]:
            continue
        for i, l in enumerate(data.decode("utf-8", "replace").splitlines(), 1):
            for kind, what, b in scan_line(l, deny):
                hits.append((f, i, kind, what, b))
    return report(hits, allow)


def scan_stream(lines, deny, allow, label) -> int:
    hits = []
    cur = label
    for i, l in enumerate(lines, 1):
        if l.startswith("+++ b/"):
            cur = l[6:].strip()
            continue
        if l.startswith("diff --git") or l.startswith("--- ") or l.startswith("index "):
            continue
        if l.startswith("-"):
            continue          # removed lines do not publish anything new
        if cur in SKIP_SELF:
            continue
        for kind, what, b in scan_line(l, deny):
            hits.append((cur, i, kind, what, b))
    return report(hits, allow)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--range", help="commit range: scan messages and added lines (git log -p)")
    ap.add_argument("--stdin", action="store_true", help="scan text from standard input (e.g. git log -p)")
    a = ap.parse_args()
    root = Path(git("rev-parse", "--show-toplevel").strip())
    os.chdir(root)
    deny, allow = load_denylist(root), load_allow(root)
    print(f"prepush_scan: {len(COMPILED)} patterns, {len(deny)} denylist strings", file=sys.stderr)
    if a.stdin:
        n = scan_stream(sys.stdin.read().splitlines(), deny, allow, "<stdin>")
    elif a.range:
        log = git("log", "-p", "--format=commit %H%nAuthor: %an <%ae>%n%n%B", a.range)
        n = scan_stream(log.splitlines(), deny, allow, f"<log {a.range}>")
    else:
        n = scan_tree(root, deny, allow)
    print(f"prepush_scan: {n} blocking hit(s)", file=sys.stderr)
    return 1 if n else 0


if __name__ == "__main__":
    sys.exit(main())

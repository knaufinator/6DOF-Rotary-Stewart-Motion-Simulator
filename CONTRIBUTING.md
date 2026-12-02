# Contributing

This repository is public. Before you push a branch, check that it publishes nothing private.

## Pre-push scan

`tools/prepush_scan.py` looks for private keys and token formats, credentials in URLs, private network addresses and
`user@host` strings, `/dev/serial/by-id/` paths and USB serial numbers, personal folders (Windows user folders, cloud-drive
folders), vendor manual extractions, large or binary build outputs, and owner/question-number narration (warnings).
It contains patterns only, never real values.

```
python tools/prepush_scan.py                          # the tracked tree
python tools/prepush_scan.py --range origin/phoenix..HEAD   # the new commits: messages and added lines
```

Exit status 0 means no blocking hit. Put the exact private strings you never want published (your tokens, host names,
addresses, device serials, user name) one per line in the **untracked** file `.git/info/prepush-denylist`; they are
matched literally and never printed in full. A reviewed, acceptable hit can be allowed in `tools/prepush_allow.txt` as
`path:line kind` or `path * kind`.

## Local settings, never committed

Bench tools and tests read machine-specific values from the environment: `STEWART_BOARD_SERIAL` (the R14 board's USB
serial), `STEWART_SPARE_PORT` (a spare board's `/dev/serial/by-id/...` path), `STEWART_BENCH_DIR` (bench runners and
records), `STEWART_TEST_DATA` (recorded laps for the lap tests; they skip without it), `STEWART_RIG_BUSY` (a file that
marks a live rig session; scripts refuse to run while it exists). Build outputs, firmware images, captures, logs and
local settings files are listed in `.gitignore`.

Never push with `--all`, `--mirror` or `--tags`; push the one branch you mean to publish.

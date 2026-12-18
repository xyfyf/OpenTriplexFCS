# Local publication preflight

[简体中文](README.zh-CN.md) · [Contribution terms](../../CONTRIBUTING.md) · [Private reporting](../../SECURITY.md)

Run from the repository root with Git and Python 3.10+. Use `--staged` before committing and `--tree HEAD` before pushing or in CI. The last command exercises synthetic fixtures in temporary Git repositories.

```sh
python3 -B tools/publication/check.py --staged
python3 -B tools/publication/check.py --tree HEAD
python3 -B tools/publication/test_check.py
```

The checker reads local Git objects without uploading data or modifying files. It checks the **full indexed contents** of added, changed or renamed entries, even when the working copy differs. Deletions are excluded. `--tree REV` checks every entry at a selected revision. Both modes skip commit messages, author fields, earlier history and untracked files.

Reports show only item number, line and rule. Line 0 marks a path or Git entry. To locate an item privately, count from 1 in the output of `git diff --cached --name-only --no-renames --diff-filter=d` or `git ls-tree -r --name-only HEAD` respectively. Keep these local listings out of CI and public reports. Exit 0 means no matches, 1 requests review and 2 means the check did not complete.

Rules flag common home paths, email addresses, likely keys, credentials in URLs, restricted filenames and raw simulation outputs including `trace.csv`, `trace.jsonl`, `receipt.json` and `stderr.txt`. Three frozen synthetic logs are recognized by path and hash. Two requirement registers use their known paths and column prefixes. Their text is still checked. Preserve [GPL notices and attribution](../../NOTICE.md) when investigating findings. No author identity changes are required.

Content checks can still flag renamed local outputs. They recognize distributed summary, timing, observability and sensitivity comparison headers, the first distributed JSONL record, simulation receipts, ARM receiver, loss, rate backup and IRQ readback receipts, static reserve and yaw certificates, offline feedback studies, the descent and recovery tables, rendered viewer pages, timing, descent and recovery panels, synchronized comparisons and the marked local lab index. A generic `summary.csv` or `comparison.csv` filename alone is allowed. Keep original run artifacts outside the checkout. Reformatting, truncation or embedding can defeat these checks.

This is a basic screen. Inspect rights, attachments, edited history and metadata separately. The checker reads UTF-8 and BOM-marked UTF-16/32. It counts skipped binary bodies, checks their names and flags Git links and LFS pointers for review. Encoded, split or unfamiliar secrets may escape detection. A clean result cannot guarantee privacy.

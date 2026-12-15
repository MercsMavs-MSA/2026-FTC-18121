---
name: readme
description: Update README.md to match the current robot code. "/readme push" also commits it and syncs it to all 4 branches and pushes; "/readme nopush" only edits the file.
argument-hint: push | nopush
disable-model-invocation: true
---

# /readme

Argument: `$ARGUMENTS` (must be `push` or `nopush`; anything else or empty: ask which one and stop).

Repo: FTC Team 18121, branches `MAV-Testing` (working branch), `MAV-Working`, `master`, `Classwork`.

## 1. Update README.md (both modes)

1. Make sure the current branch is `MAV-Testing` (`git branch --show-current`). If not, stop and ask.
2. Find what changed since the README was last updated:
   - `git log --oneline -1 -- README.md` for the last README commit, then `git log --oneline <that>..HEAD` and `git diff <that> -- TeamCode` for committed changes.
   - `git status --short` and `git diff -- TeamCode` for uncommitted changes. Include those too.
3. Read README.md and edit it so it matches the code: controls (one-driver and two-driver), features, tunable settings, OpModes. Keep the README's existing style and sections. Don't invent features; only document what the code does.
4. Show a short summary of what was changed in the README.

## 2a. `nopush`

Stop after step 1. Do not commit, do not push, do not touch other branches.

## 2b. `push`

The user's own uncommitted code changes must NOT be committed or carried to other branches. Only README.md is committed.

1. Commit README.md alone on `MAV-Testing`:
   `git commit -m "README: <short summary>" -- README.md` (the `-- README.md` pathspec commits only that file, even if other files are staged).
2. Copy it to the other 3 branches without switching this checkout (so uncommitted work stays untouched), using a temporary worktree per branch:
   ```bash
   for b in MAV-Working master Classwork; do
     d="$(mktemp -d)/wt-$b"
     git worktree add -q "$d" "$b" &&
     git -C "$d" pull -q --ff-only &&
     git -C "$d" checkout MAV-Testing -- README.md &&
     { git -C "$d" diff --cached --quiet || git -C "$d" commit -q -m "Sync README with MAV-Testing"; }
     git worktree remove --force "$d"
   done
   ```
   If a pull is not fast-forward or anything fails, stop and report; never force-push.
3. Push all 4: `git push origin MAV-Testing MAV-Working master Classwork`.
4. Report the commit hashes for each branch and confirm the push succeeded (`git branch -vv`).

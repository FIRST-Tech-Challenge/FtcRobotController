# Refresh the Cobalt Chaos field guide

Run `/refresh-ftc-docs` from this repository in Claude Code or Cursor. This is a manual workflow. Do not run it automatically on checkout or commit.

- `audit` (default): read the current checkout and report differences only. No edits, build, fetch, commit or PR.
- `update`: compare and edit documentation locally on the requested feature branch, then validate. Do not push.
- `pr`: make the same updates, validate, push a feature branch and open a pull request. Never merge, publish Pages, edit robot code, change settings or bypass reviews.

## Choose the source

1. Check `git status -sb`, `git remote -v` and `git rev-parse HEAD`. Report the source revision. For writing modes, stop on unrelated or uncommitted work. Never stash, reset or overwrite it.
2. For `pr`, verify `origin` is `Aedificatores8581/FtcRobotController24481`. Fetch `origin master` and create a unique `docs/weekly-YYYY-MM-DD` branch from `origin/master` unless explicitly asked to work on a named feature branch. If the source revision lacks this guide, stop and identify the missing prerequisite. Never target FIRST's upstream repo.
3. For `update`, use the named feature branch or create a new docs branch from the current checkout. Do not write directly on `master`, `main` or `gh-pages`.

## Compare Java to the guide

Start at `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Search all Java sources, including `opmodes/tests/`, for `@TeleOp`, `@Autonomous`, `@Disabled`, `extends` and `implements`. Read the enclosing classes to exclude comments and disabled examples. Inventory registered names and groups. Flag duplicate names, new candidates and uncertain competition status rather than guessing from directory names.

- Trace each active auto's `runRoutine()` through `AutoBase`, including scan limits, failure branches, shot timing, signs, heading units, pauses and parking. Check `RobotConstants` and `LauncherConfig` at their actual call sites.
- Trace both TeleOp alliance overrides and the shared loop in execution order. Check button edges, thresholds, release behavior, last writers, lost-target paths, pipeline data, ball counting, indicators and cleanup. Distinguish Dashboard defaults from measured values.
- Compare the results with `docs/opmodes.md`, `docs/blue-auto.md`, `docs/blue-teleop.md`, `docs/red.md` and their referenced SVGs. Check every quoted Java excerpt against its source. Separate proposed examples in `docs/todos/` from current behavior.
- Cross-check `Robot`, `Subsystem`, concrete subsystems, configuration and base classes against the architecture and API pages. Only revise those pages when their contracts or examples changed.

For every mismatch record **Java path and method, docs path and heading, old claim, current evidence, proposed correction**. Flag unconfirmed hardware claims separately. For `audit`, report and stop here. If nothing changed, report no drift and stop without a date-only commit.

## Update and verify

Edit affected pages and diagrams only. Keep the weekly checklist, review dates, code-only versus hardware-tested distinction, source links, cobalt theme and concise language. Preserve historical test evidence with its build ID. Never infer hardware verification from a compile. Update `mkdocs.yml` and incoming links for page changes. Do not mark student work complete without confirmation.

Run from the repository root:

```sh
uvx --with mkdocs-material==9.7.1 mkdocs==1.6.1 build --strict
python3 doc/check-pages.py
./gradlew -I doc/check-examples.gradle :TeamCode:checkGuideExamples
git diff --check
```

Inspect the diff and untracked files. Report checks, unresolved drift and changed pages. Stop before pushing if a check fails or a material ambiguity remains.

## PR mode only

Stage only the reviewed docs, diagrams and navigation changes by exact path. Run `git diff --cached --check`, inspect `git diff --cached`, commit and `git push -u origin HEAD`. Use `gh pr list --repo Aedificatores8581/FtcRobotController24481 --head <branch>` to avoid duplicates. If none exists, run `gh pr create --repo Aedificatores8581/FtcRobotController24481 --base master --head <branch> --title <summary> --body <details>` with actual values. Include source SHA, changes, remaining questions, checks and hardware evidence. Return the PR URL for teammate review.

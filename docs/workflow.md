# Submit a change

Work on a feature branch. Another one of our programmers reviews the pull request before it reaches `master`. The team's repository is a fork: target **Aedificatores8581/FtcRobotController24481**, not FIRST's SDK repository.

## Set up Git once

Install [Git](https://git-scm.com/downloads) and [GitHub CLI](https://cli.github.com/). In the Android Studio terminal, set your Git identity, then sign in to GitHub. Use your GitHub no-reply address if you prefer to keep your email private.

```sh
git config --global user.name "Your Name"
git config --global user.email "YOUR_GITHUB_EMAIL"
gh auth login
gh auth setup-git
```

[Clone and build the project](index.md) if you haven't already. Run `git remote -v`. `origin` must point to the team's repository. If it points to FIRST, stop and ask a mentor to check your clone.

## Start a feature

If you already created `practice-teleop` in the getting started guide, continue on that branch. Otherwise, start with `git status`. If it shows unexpected changes, save your work before switching.

```sh
git switch master
git pull --ff-only origin master
git switch -c practice-teleop
```

Choose a short name describing the change. Coordinate with our programmers so everyone knows who will edit each subsystem. To bring newer changes into your existing branch, run `git fetch origin` followed by `git merge origin/master` on the feature branch. Resolve conflicts with the teammate who owns the other change.

## Build and review the diff

From the repository root, run the [build check](build.md#build-without-installing). Stage only your files. For example:

```sh
git status --short
git add TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/PracticeDriveIntake.java
git diff --cached --check
git diff --cached
git commit -m "Use Robot for practice drive and intake controls"
git push -u origin practice-teleop
```

Check for accidental changes to SDK files, generated files and local settings. To unstage a file without discarding edits, use `git restore --staged -- path/to/file`.

## Open the pull request

```sh
gh pr create --repo Aedificatores8581/FtcRobotController24481 --base master --head practice-teleop
```

Describe the behavior change, button mappings, hardware requirements, tests and anything still unverified. Ask one of our programmers to review it. Push follow-up commits to the same branch. After approval, use **Squash and merge** in the team's repository.

After the merge, switch back to `master` and run `git pull --ff-only origin master`. If Git reports a conflict or refuses to switch, don't force it. Share `git status` with a mentor.

## Mentor tasks

- **Device checks:** `adb devices` lists connected devices. Confirm the intended Control Hub before installing. Use `adb -s SERIAL logcat` to inspect a specific device.
- **SDK updates:** Verify `upstream` points to `FIRST-Tech-Challenge/FtcRobotController`. Fetch upstream, inspect `git log origin/master..upstream/master --oneline`, merge on a dedicated SDK update branch, and verify the build and robot before requesting review. Never push team code to `upstream`.

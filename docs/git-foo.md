# Git Basics for BIOBUZZ

Imagine you want to try a new intake button without changing the code our programmers are testing. A **branch** gives you a place to experiment. A **commit** is a checkpoint you can come back to. A **push** sends your checkpoints to GitHub.

Open the [team project](index.md) in Android Studio. Choose **View → Tool Windows → Terminal**. Run one command at a time. If this is your first time, [set up Git](workflow.md#set-up-git-once) first.

## Start a new branch

```sh
git status
```

Check your branch name. If you see changes from another task, save them on the right branch before switching. If you're unsure whose edits they are, ask.

```sh
git switch master
git pull --ff-only origin master
git switch -c intake-button
```

1. `switch master` checks out the starting point our programmers share on your computer.
2. `pull` gets the latest accepted changes from `origin`, the GitHub repository our programmers use. `--ff-only` stops if Git can't update your copy in a straight line.
3. `switch -c` creates a new branch and puts you on it. Choose your own name instead of `intake-button`.

**Why start from updated `master`?** A new branch starts wherever you're standing. If you're on a friend's unfinished auto branch, your intake change could accidentally include their auto work too.

Already created the branch? Use `git switch intake-button` without `-c`.

## Save and push your work

For a first practice run, imagine you fixed a typo in `docs/teleop.md` about the intake button. Save the file first. Use your actual file and message when doing your own work.

```sh
git status
git add docs/teleop.md
git diff --staged
git commit -m "Clarify which button toggles the intake"
git push -u origin intake-button
```

- **Add:** Pick the changes for your next checkpoint. If you edit the file again, add it again.
- **Diff:** Read what you picked. Press `q` if the preview fills the terminal.
- **Commit:** Save that checkpoint on your computer with a message explaining what changed.
- **Push:** Send your branch to GitHub. `-u` remembers its destination. After your next commit on this branch, just run `git push`.

Your push does **not** change `master`. [Submit a change](workflow.md#open-the-pull-request) when you're ready for one of our programmers to review it.

## Fix common mistakes

### I added the wrong file

```sh
git restore --staged docs/teleop.md
```

This takes one file out of the next commit but keeps your edits. To unstage **everything** without losing your edits, use `git reset` with no extra arguments.

### I committed too soon

If the last commit is yours, on your own branch, and **not pushed**, run:

```sh
git reset --soft HEAD~1
```

This moves your branch back one checkpoint and leaves the changes staged. Fix the file, add it again, check `git diff --staged` and commit. If you already pushed, make a new fix commit instead.

### Master changed while I was working

A **rebase** replays your commits on top of a newer starting point. Use it only on your own unpublished branch with a clean `git status`. It gives those commits new IDs.

```sh
git fetch origin
git rebase origin/master
```

If Git stops at a conflict, ask one of our programmers to help choose which lines to keep. Save the resolved file, `git add` it, then run `git rebase --continue`. To cancel an unfinished rebase and go back to where you started, run `git rebase --abort`.

If you already pushed or someone else uses your branch, follow the [shared branch workflow](workflow.md#start-a-feature) instead.

### Git rejected my push

Run `git status` and check your branch name. If you committed on `master` by mistake and haven't pushed, `git switch -c intake-fix` creates a branch at your current commit. Push that branch and ask a mentor to help straighten out local `master`. If someone else pushed to your branch, compare changes together. Don't force-push.

### I want to throw away an experiment

!!! danger "Hard reset can erase work"
    `git reset --hard HEAD` discards staged and unstaged changes to tracked files and restores the current commit. Git may not be able to recover uncommitted edits. It does not download anything from GitHub.

Use a hard reset only on your own practice branch when you deliberately want to discard **all** those edits. Review `git status`, `git diff` and `git diff --staged` with a mentor first. Copy anything you want to keep outside the project. If you only added the wrong file, use **unstage** instead.

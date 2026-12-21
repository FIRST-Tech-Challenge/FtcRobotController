# 10 Commandments for Programmers and DevOps

1. **Start every new branch from an up-to-date `master`.** You get the latest fixes from our programmers without picking up someone else's unfinished experiment.

2. **Commit small changes often.** One checkpoint per idea makes it easier to undo a mistake without losing a whole afternoon.

3. **Write for the newest teammate.** A name like `ballCount` tells them much more than `b`.

4. **Test before you push.** Building the app and checking what you changed helps catch surprises before practice.

5. **Keep broken code out of `master`.** Your teammates need a working starting point when they turn on the robot.

6. **Explain why, not just what.** A note about why the intake runs backward can save someone from “fixing” it.

7. **Ask before a big rewrite.** Someone else might be working on the same subsystem.

8. **Keep your workspace clean.** A quick `git status` helps you spot stray files before they sneak into a commit.

9. **Read your own changes before asking for review.** Checking the diff gives you a chance to catch a leftover debug line or an accidental deletion.

10. **Leave the repo better than you found it.** Even fixing one confusing instruction helps the next programmer get started.

## Cobalt Chaos Best Practices

1. **Talk to your programming partner early and often.** A quick check-in before you start and whenever plans change keeps you from doing the same work twice.

2. **Write, test and merge competition code into `master` by the day before the event (Friday for a Saturday meet).** Drivers need code they can count on, so we never run proof-of-concept (POC) code at competitions.

3. **Start a feature or dev branch on Sunday after a meet and merge tested changes into `master` throughout the week.** Small updates give our programmers time to review them before Friday.

4. **Practice Gracious Professionalism with each other.** Asking “Can we try this together?” makes it easier for everyone to learn from a mistake.

5. **Check with the hardware crew and drivers before building a feature.** Agreeing on what the robot needs to do and how the drivers want to control it helps you build the right thing.

6. **Build one small improvement at a time and test it right away.** Getting the intake button working before adding a ball counter makes bugs easier to track down.

7. **Move fast, test often and watch telemetry.** Comparing the flywheel’s target speed with its actual speed tells you more than guessing by sound.

8. **Pick a goal for practice, check it often and finish it before adding more.** Time with the robot is short, so one working feature beats three half-finished ones.

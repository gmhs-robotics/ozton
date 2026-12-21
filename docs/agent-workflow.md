# Cross-machine agent workflow

This runbook describes how T3 Code, Git, and Basic Memory coordinate work across build and test environments.

For repository rules see [AGENTS.md](../AGENTS.md). For build/test commands see [docs/src/development.md](src/development.md), [hub/ozton-hub/AGENTS.md](../hub/ozton-hub/AGENTS.md), [docs/src/sdk-hub.md](src/sdk-hub.md), and [ios/README.md](../ios/README.md).

## Source of truth

| System | Owns | Does not own |
| --- | --- | --- |
| **T3 Code** | Cross-host delegation, active thread routing, and approvals across linked environments ([remote access](https://t3.codes/docs/remote-access), [subagents](https://t3.codes/docs/subagents)). | Synchronizing chat databases, provider tokens, or replacing Git commits. |
| **Git (`gmhs-robotics/ozton`)** | Code, docs, lockfiles, integration history, and the single verified `main` SHA built on each platform. | Local Xcode signing (`DEVELOPMENT_TEAM`), private photos, or robot logs. |
| **Basic Memory (`ozton`, `fleet`)** | Concise, reusable findings with evidence: conclusion, revision, test run, and what to recheck. | Rules, secrets, raw chats, student records, transcript dumps, or live task status. |

Open or resume a thread on the host that owns it. Keep instructions as a concise map and put durable guardrails in code, tests, lints, and CI rather than bloating `AGENTS.md` ([Harness Engineering](https://openai.com/index/harness-engineering/), [Claude Code best practices](https://claude.dev/blog/rethinking-claude-code-best-practices/)).

## Build and test roles

- **iOS build and test** uses macOS with Xcode, the Metal Toolchain and an iPhone simulator.
- **Linux build and test** covers Hub, CLI, simulation, and the framework and V5 toolchain checks.
- **Physical validation** uses a computer that can run Hub, an iPhone for camera and pairing checks, and a V5 Brain for robot USB checks.

Check peers with `ssh -o BatchMode=yes -o ConnectTimeout=5 <alias> ...` (strict host keys, no agent forwarding). Use a T3 worker (`delegate_task`) only when there is a genuinely separate job (different host, independent review, or parallel scoped edit); avoid spawning workers for trivial lookups.

## Branches, worktrees, and integration

- **Single writer**: work directly on a clean `main`.
- **Parallel writers**: create one task-scoped [`git worktree`](https://git-scm.com/docs/git-worktree) per writer from the same base SHA with explicit, non-overlapping file ownership. Never check out the same branch in two worktrees or leave deliverable commits on detached `HEAD`.
  ```sh
  git worktree add -b feat/<task> <worktree-path> <base-sha>
  ```
- **Worker handoff**: report (1) a fetchable branch/commit SHA, (2) exact commands/tests run with outcomes, and (3) what remains unverified. Pass diffs and failing outputs, not full transcripts.
- **Lead integration**: only the lead integrates into `main`, landing an additive conventional commit without force-pushing. Remove merged worktrees cleanly with `git worktree remove <path>` and prune stale metadata with `git worktree prune` (use `git worktree lock` if a worktree lives on removable/offline media).
- **Final builds** use the exact integrated `main` commit in each checkout. Preserve local Xcode signing in `project.pbxproj`.

## Example handoff for iPhone-to-Hub pairing

1. Record the base `main` commit and confirm the [Hub listener and companion contract](../hub/ozton-hub/AGENTS.md).
2. Build the iPhone app in Debug and Release and report the commit and simulator test results.
3. Verify the Hub and CLI on Linux, integrate into `main` and record the resulting commit.
4. Build both apps from the integrated commit. Use a physical iPhone to verify Wi-Fi and USB tethering. Check USB telemetry separately with a V5 Brain. Follow the [pairing guide](src/sdk-hub.md#pair-an-iphone).
5. Record the commit, commands, test results, and any outstanding physical checks in Basic Memory.

## Blockers and approvals

When any of the following occurs, **preserve existing work** (commit on a task branch or keep local edits intact), stop that step, and report the exact blocker and next user action:

- A peer host is offline or its T3 server is unavailable. Avoid starting a second server against the same T3 home.
- macOS/iOS asks for Trust, pairing, or Xcode signing (`DEVELOPMENT_TEAM` stays local and uncommitted).
- A step requires installing packages, changing credentials or access, restarting an active runner, or deploying firmware or apps to a phone or robot.

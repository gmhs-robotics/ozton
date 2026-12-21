# Cross-machine agent workflow

This runbook defines how T3 Code, Git, and Basic Memory coordinate work across the three Ozton machines. Keep it lightweight: no custom orchestrator, background service, or wrapper scripts.

For repository rules see [AGENTS.md](../AGENTS.md). For build/test commands see [docs/src/development.md](src/development.md), [sdk/ozton-hub/AGENTS.md](../sdk/ozton-hub/AGENTS.md), [docs/src/sdk-hub.md](src/sdk-hub.md), and [sdk/ozton-hub-ios/README.md](../sdk/ozton-hub-ios/README.md).

## Source of truth

| System | Owns | Does not own |
| --- | --- | --- |
| **T3 Code** | Cross-host delegation, active thread routing, and approvals across linked environments ([remote access](https://t3.codes/docs/remote-access), [subagents](https://t3.codes/docs/subagents)). | Synchronizing chat databases, provider tokens, or replacing Git commits. |
| **Git (`gmhs-robotics/ozton`)** | Code, docs, lockfiles, integration history, and the single verified `main` SHA built on each platform. | Local Xcode signing (`DEVELOPMENT_TEAM`), private photos, or robot logs. |
| **Basic Memory (`ozton`, `fleet`)** | Concise, reusable findings with evidence: conclusion, revision, test run, and what to recheck. | Rules, secrets, raw chats, student records, transcript dumps, or live task status. |

Open or resume a thread on the host that owns it. Keep instructions as a concise map and put durable guardrails in code, tests, lints, and CI rather than bloating `AGENTS.md` ([Harness Engineering](https://openai.com/index/harness-engineering/), [Claude Code best practices](https://claude.dev/blog/rethinking-claude-code-best-practices/)).

## Machine roles

| Host | SSH alias | Checkout | Primary role |
| --- | --- | --- | --- |
| **`homelab` (Mac)** | `mesh-mac` | `~/Developer/ozton` | iOS, SwiftUI, and Metal builds/tests via `"$HOME/.codex/bin/codex-xcodebuild"`; hosts authoritative Basic Memory store and Xcode MCP. |
| **`nixos` (Desktop)** | `mesh-desktop` | `~/Documents/rust/vexide/2026-2027/ozton` | Linux Hub/CLI/simulator builds, framework & V5 checks, and `main` integration. Do not self-SSH. |
| **`nixos-laptop` (Laptop)** | `mesh-laptop` | `~/Documents/rust/vexide/2026-2027/ozton` | Runs the finished Hub package and handles lightweight real-device/USB checks. Default SSH shell is Nushell; pass POSIX commands to `/run/current-system/sw/bin/bash`. |

Check peers with `ssh -o BatchMode=yes -o ConnectTimeout=5 <alias> ...` (strict host keys, no agent forwarding). Use a T3 worker (`delegate_task`) only when there is a genuinely separate job (different host, independent review, or parallel scoped edit); avoid spawning workers for trivial lookups.

## Branches, worktrees, and integration

- **Single writer**: work directly on a clean `main`.
- **Parallel writers**: create one task-scoped [`git worktree`](https://git-scm.com/docs/git-worktree) per writer from the same base SHA with explicit, non-overlapping file ownership. Never check out the same branch in two worktrees or leave deliverable commits on detached `HEAD`.
  ```sh
  git worktree add -b feat/<task> ~/.t3/worktrees/ozton/<task> <base-sha>
  ```
- **Worker handoff**: report (1) a fetchable branch/commit SHA, (2) exact commands/tests run with outcomes, and (3) what remains unverified. Pass diffs and failing outputs, not full transcripts.
- **Lead integration**: only the lead integrates into `main`, landing an additive conventional commit without force-pushing. Remove merged worktrees cleanly with `git worktree remove <path>` and prune stale metadata with `git worktree prune` (use `git worktree lock` if a worktree lives on removable/offline media).
- **Final builds**: sync `~/Developer/ozton` on the Mac (preserving local Xcode signing in `project.pbxproj`) and the laptop checkout to the **exact same integrated `main` SHA** before running final platform checks or publishing results.

## Example handoff: iPhone-to-Hub USB

1. **Base**: record `main` SHA (for example `7f2d7a7`) and confirm Hub listener/companion contract in [sdk/ozton-hub/AGENTS.md](../sdk/ozton-hub/AGENTS.md).
2. **Mac worker (`homelab`)**: build and test `sdk/ozton-hub-ios` from `~/Developer/ozton` (or a task-scoped worktree off `7f2d7a7`). Return commit SHA, `codex-xcodebuild` Debug/Release and Simulator test counts, and explicitly mark physical iPhone capture/USB as unverified.
3. **Desktop lead (`nixos`)**: verify Linux Hub/CLI checks on that commit, integrate onto `main`, push to GitHub, and record the final SHA.
4. **Laptop check (`nixos-laptop`)**: fast-forward to that exact integrated SHA, run the finished Hub package, and perform the lightweight real-device USB/Tailscale smoke check against the iPhone and V5 Brain.
5. **Evidence**: a Simulator pass is **not** a hardware pass. Record durable verified results (SHA, command, pass/fail, remaining physical checks) in Basic Memory `ozton`.

## Blockers and approvals

When any of the following occurs, **preserve existing work** (commit on a task branch or keep local edits intact), stop that step, and report the exact blocker and next user action:

- A peer host is offline or its T3 server is not running (`nixos-laptop` must be started manually; never start a second headless server against the same T3 home).
- macOS/iOS asks for Trust, pairing, or Xcode signing (`DEVELOPMENT_TEAM` stays local and uncommitted).
- A step requires installing packages, changing credentials/T3 links/permissions, restarting an active runner (such as `~/.chimera` on `homelab`), or deploying firmware/apps to a phone or robot.

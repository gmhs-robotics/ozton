# Cross-machine agent workflow

This runbook describes how T3 Code, Git, and Basic Memory coordinate work across build and test environments.

For repository rules see [AGENTS.md](../AGENTS.md). For build/test commands see [docs/src/content/docs/contributing.mdx](src/content/docs/contributing.mdx), [hub/ozton-hub/AGENTS.md](../hub/ozton-hub/AGENTS.md), [docs/src/content/docs/hub.mdx](src/content/docs/hub.mdx), and [ios/README.md](../ios/README.md).

## Source of truth

| System | Owns | Does not own |
| --- | --- | --- |
| **T3 Code** | Cross-host delegation, active thread routing, and approvals across linked environments ([remote access](https://t3.codes/docs/remote-access), [subagents](https://t3.codes/docs/subagents)). | Synchronizing chat databases, provider tokens, or replacing Git commits. |
| **Git (`gmhs-robotics/ozton`)** | Code, docs, lockfiles, integration history, and the single verified `main` SHA built on each platform. | Local Xcode signing (`DEVELOPMENT_TEAM`), private photos, or robot logs. |
| **Basic Memory (`ozton`, `fleet`)** | Concise, reusable findings with evidence: conclusion, revision, test run, and what to recheck. | Rules, secrets, raw chats, student records, transcript dumps, or live task status. |

Open or resume a thread on the host that owns it. Keep instructions as a concise map and put durable guardrails in code, tests, lints, and CI rather than bloating `AGENTS.md` ([Harness Engineering](https://openai.com/index/harness-engineering/), [Claude Code best practices](https://claude.dev/blog/rethinking-claude-code-best-practices/)).

## Reuse prior findings

1. **Find and read the evidence.** Search with a component, symptom, error string, or known commit. Use `bm_search(project="ozton", query="recording write recovery")` for a project issue or `bm_search(project="fleet", query="fleet operating notes")` for host setup. Read the relevant result with `bm_read` using the returned path. For a long note, read the relevant section or search within it using `identifier`. If results are too broad, narrow the query before searching again.
2. **Verify what still applies.** Check the cited commit and affected files against the current checkout. For host findings, verify the relevant live state. Carry forward confirmed findings and test evidence with their scope. Investigate changes since the cited revision and checks still open. If memory is unavailable or has no relevant result, use Git history and the applicable runbook, and mention the lookup gap in the handoff if it affects the work.
3. **Carry the context forward.** Before delegating, give the worker the relevant note paths, verified base SHA and findings, and the specific diagnostics or validation still needed. When resuming a task or changing tracks during a long goal, use the same lookup for unfamiliar parts of the work and reuse notes already read when their assumptions still hold.
4. **Save reusable results.** Update an existing focused note when the same finding changes. For a separate finding, use a short note titled for the component and symptom or behavior. Record the conclusion, verified revision, commands and outcomes, and what would trigger a recheck. Link related notes so agents can retrieve the finding without reading an entire integration history.

## Build and test roles

- **iOS build and test** uses macOS with Xcode, the Metal Toolchain and an iPhone simulator.
- **Linux build and test** covers Hub, MCP, simulation, and the framework and V5 toolchain checks.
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
2. Build the iPhone app in Debug and Release and report the commit and simulator build results.
3. Verify the Hub and MCP on Linux, integrate into `main` and record the resulting commit.
4. Build both apps from the integrated commit. Use a physical iPhone to verify Wi-Fi and USB tethering. Check USB telemetry separately with a V5 Brain. Follow the [pairing guide](src/content/docs/hub.mdx#pair-an-iphone).
5. Record the commit, commands, test results, and any outstanding physical checks in Basic Memory.

## Blockers and approvals

When any of the following occurs, **preserve existing work** (commit on a task branch or keep local edits intact), stop that step, and report the exact blocker and next user action:

- A peer host is offline or its T3 server is unavailable. Avoid starting a second server against the same T3 home.
- macOS/iOS asks for Trust, pairing, or Xcode signing (`DEVELOPMENT_TEAM` stays local and uncommitted).
- A step requires installing packages, changing credentials or access, restarting an active runner, or deploying firmware or apps to a phone or robot.

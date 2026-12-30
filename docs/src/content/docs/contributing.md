---
title: "Develop and contribute"
description: "Check a change against the right workspace and give reviewers a way to reproduce the result."
---

## Start from the checkout

Follow [desktop setup](/docs/hub/) for native dependencies. Run commands from the repository root unless a command changes directory. On NixOS enter `nix develop` first. The root and firmware workspaces share the checkout’s `target/` directory.

Use a branch for one change. For a bug, record the smallest reproduction first. Include the build revision, project type, chosen route, start pose and seed when they affect the result. Remove credentials, private CAD references and unrelated recordings from anything you share.

## Check a focused change

For a simulator change, start with the owning package.

```sh
cargo test --locked -p ozton-simulator --lib
cargo check --locked -p ozton-hub --all-targets
```

For firmware, check the default example on V5 and the host workspace with logging enabled.

```sh
(cd robot && cargo check --locked -p ozton --examples --target thumbv7a-vex-v5)
cargo check --locked --manifest-path robot/Cargo.toml \
  --workspace --all-targets --features ozton/logging
```

Run the applicable workspace tests and Clippy checks from [CONTRIBUTING.md](https://github.com/gmhs-robotics/ozton/blob/main/CONTRIBUTING.md) before opening a pull request. Mention which physical robot, camera and field checks you ran and which remain untested.

## Refresh generated files

| Edited source | Regenerate from the root |
| --- | --- |
| OZLOG schema | `cargo xtask bindings` |
| Hub palette TOML | `cargo xtask themes` |
| Field vision geometry | Update the catalog revision, then run `cargo run --locked -p ozton-scene --no-default-features --example field_swift -- --write` |

Verify with `cargo xtask bindings --check`, `cargo xtask themes --check` or the field command with `--check` in place of `--write`. For Swift changes, build the companion in Xcode as described in the [iPhone guide](/docs/ios/).

## Preview a guide

Use Node 24 and Bun, as in the documentation workflow.

```sh
cd docs
bun install --frozen-lockfile
bun run dev
```

Edit a guide in `src/content/docs/`. For a new page, add a matching slug to `SIDEBAR` in `src/config.ts`. Give it a title and description in frontmatter. The layout supplies the page heading. Start sections at level two.

Run `bun run build`. Check the HTML, **View as Markdown**, search and adjacent page links. Custom MDX components need an equivalent in `src/markdown.ts` so the offline edition includes the same information.

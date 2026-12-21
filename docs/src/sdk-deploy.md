# Building and deploying (`ozton-v5`)

`hub/ozton-v5` is Ozton's native host deployment crate. It handles building `thumbv7a-vex-v5` release binaries, ELF-to-BIN conversion, differential patching, radio channel switching, slot control, and CDC2 uploads over USB or a paired V5 Controller.

## Project configuration

Configure deployment metadata directly in your robot project's `Cargo.toml`:

```toml
[package.metadata.v5]
upload-strategy = "differential"   # or "monolith"
slot = 1                           # 1..=8
icon = "robot"
compress = true
```

When a `logging` feature exists in your `Cargo.toml`, Ozton Hub exposes an **Enable logging** toggle in the **Deploy** tab.

## Staged builds

Every build performed through Ozton Hub is staged under `.ozton/builds/<id>/` inside your robot project:

- `firmware.bin` — the exact compiled binary to upload.
- `artifact.json` — SHA-256 checksum, byte size, profile (`Competition` or `Logging`), and source/Ozton git revisions.

Build and upload are deliberately independent: uploading transfers the exact staged artifact you select and verifies its checksum first.

### Managing builds

In the **Deploy** tab:

- Click **Refresh** to rescan `.ozton/builds`.
- Click **Delete selected** to remove one staged build.
- Click **Clean all** (with inline confirmation) to wipe all staged builds and reclaim disk space.

## CLI deployment

You can also inspect, build, and verify artifacts from the command line:

```sh
ozton-cli project-info /path/to/my-robot
ozton-cli build /path/to/my-robot competition nix
ozton-cli build /path/to/my-robot logging nix
ozton-cli builds /path/to/my-robot
ozton-cli verify-build /path/to/my-robot <artifact-id>
```

Uploading from the CLI requires explicit confirmation with the exact artifact ID and slot:

```sh
ozton-cli upload /path/to/my-robot <artifact-id> 1 --confirm
```

## Differential uploads and cold refreshes

With `upload-strategy = "differential"`, `ozton-v5` sends only a compressed binary patch relative to the base binary already cached for that slot. Check **Refresh differential base** in the **Deploy** tab (or pass `--cold`) whenever you want to replace the base image completely.

## Controlling slots

From the **Deploy** tab (when Live USB is disconnected), **Run slot** and **Stop slot** start or stop the program installed in the selected Brain slot over native CDC2.

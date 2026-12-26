"""Checks for the pre-build version and pre-publish asset gates."""

import tarfile
import tempfile
import unittest
from pathlib import Path

from release_assets import checksums, expected_assets, verify_macos_payloads
from release_version import release_version, validate_version


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_tag(self):
        for version in ["1.0.0", "1.0.1", "1.1.0-rc.10"]:
            validate_version(version, f"v{version}")
        for version in [
            "01.0.0",
            "1.0",
            "1.0.01",
            "1.0.1-rc.0",
            "1.0.1-rc.01",
            "1.0.1+meta",
        ]:
            with self.assertRaises(ValueError):
                validate_version(version)
        with self.assertRaises(ValueError):
            validate_version("1.0.1", "v1.0.0")

    def test_locked_versions(self):
        (self.root / "Cargo.toml").write_text('[workspace.package]\nversion = "1.0.1"')
        for cli in ("1.0.0", "1.0.1"):
            (self.root / "Cargo.lock").write_text(
                '[[package]]\nname = "ozton-hub"\nversion = "1.0.1"\n'
                f'[[package]]\nname = "ozton-cli"\nversion = "{cli}"\n'
            )
            if cli == "1.0.0":
                with self.assertRaises(ValueError):
                    release_version(self.root)
            else:
                self.assertEqual(release_version(self.root), cli)

    def test_mac_downloads_include_the_same_sdk_as_linux(self):
        def archive(target, sdk):
            root = f"ozton-1.0.0-{target}"
            with tarfile.open(self.root / f"{root}.tar.gz", "w:gz") as package:
                for name, content in [("themes/ozton.toml", "theme"), ("sdk/Cargo.toml", sdk)]:
                    source = self.root / "source"
                    source.write_text(content)
                    package.add(source, f"{root}/share/ozton-hub/{name}")

        for target in ("x86_64-unknown-linux-gnu", "aarch64-apple-darwin", "x86_64-apple-darwin"):
            archive(target, "sdk")
        verify_macos_payloads(self.root, "1.0.0")
        archive("x86_64-apple-darwin", "stale")
        with self.assertRaisesRegex(SystemExit, "sdk/Cargo.toml"):
            verify_macos_payloads(self.root, "1.0.0")

    def test_release_files(self):
        version = "1.0.1-rc.2"
        files = expected_assets(version)
        self.assertEqual(len(files), 10)
        for name in files:
            (self.root / name).write_bytes(b"abc")
        checksums(self.root, version)
        manifest = self.root / "SHA256SUMS"
        self.assertEqual(
            manifest.read_text().splitlines(),
            [
                "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad  "
                + name
                for name in sorted(files)
            ],
        )
        windows = self.root / f"ozton-{version}-x86_64-pc-windows-msvc-setup.exe"
        windows.write_bytes(b"")
        with self.assertRaises(SystemExit):
            checksums(self.root, version)
        windows.rename(self.root / "wrong-version.exe")
        with self.assertRaises(SystemExit):
            checksums(self.root, version)


if __name__ == "__main__":
    unittest.main()

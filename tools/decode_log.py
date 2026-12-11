#!/usr/bin/env python3
"""Compatibility entry point; Robot Hub owns all decoding and analysis."""
import argparse
import os
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("log")
parser.add_argument("--legacy", action="store_true")
args = parser.parse_args()
log = str(Path(args.log).resolve())
crate = Path(__file__).resolve().parent / "log-replay"
format_name = "legacy" if args.legacy else "jsonl"
binary = os.environ.get("OZTON_HUB")
if binary:
    os.execvp(binary, [binary, "export", log, format_name])
os.chdir(crate)
os.execvp("cargo", ["cargo", "run", "--quiet", "--release", "--bin", "ozton-hub", "--", "export", log, format_name])

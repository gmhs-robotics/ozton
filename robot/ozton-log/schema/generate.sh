#!/usr/bin/env bash
set -euo pipefail

schema_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd -- "$schema_dir/../../.." && pwd)
flatc=${FLATC:-flatc}

case "${1:-}" in
    ""|--check) ;;
    *) echo "Usage: $0 [--check]" >&2; exit 2 ;;
esac
if [[ $("$flatc" --version) != "flatc version 25.12.19" ]]; then
    echo "OZLOG bindings require flatc 25.12.19" >&2
    exit 1
fi

generated=$(mktemp -d)
trap 'rm -rf -- "$generated"' EXIT
"$flatc" --rust --swift -o "$generated" "$schema_dir/ozlog.fbs"

install_binding() {
    local name=$1 target=$2
    awk '
        { sub(/[[:blank:]]+$/, "") }
        NF {
            for (; blank > 0; blank--) print ""
            print
            next
        }
        { blank++ }
    ' "$generated/$name" > "$generated/normalized"
    if [[ ${verify_only:-} ]]; then
        diff -u "$target/$name" "$generated/normalized"
    else
        cp -- "$generated/normalized" "$target/$name"
    fi
}

if [[ ${1:-} == --check ]]; then
    verify_only=1
fi
install_binding ozlog_generated.rs "$schema_dir/../src"
install_binding ozlog_generated.swift "$root/ios/OztonHub/Protocol"

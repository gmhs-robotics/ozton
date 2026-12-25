#!/usr/bin/env bash
# Inspect the resolved dependency graph, including transitive production dependencies.
set -euo pipefail
cd "$(dirname "$0")/.."

check_dependencies() {
    local package=$1 forbidden=$2 tree
    tree=$(cargo tree --locked --package "$package" --edges normal --prefix none)
    if grep -E "^($forbidden) " <<< "$tree"; then
        echo "$package depends on a forbidden frontend or GUI package listed above" >&2
        exit 1
    fi
}

check_dependencies ozton-workspace 'ozton-cli|ozton-hub|gpui'
check_dependencies ozton-cli 'ozton-hub|gpui'
check_dependencies ozton-hub 'ozton-cli'

#!/usr/bin/env bash
set -euo pipefail
m6_repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
exec "${m6_repo_dir}/docs/M06-Localization-Navigation-and-Path-Planning/modules/run_navigation.sh" mode:=mapping "$@"

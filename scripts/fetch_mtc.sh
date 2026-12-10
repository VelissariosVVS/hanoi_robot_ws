#!/usr/bin/env bash
set -euo pipefail

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source_dir="$workspace/src/moveit_task_constructor"
revision=37e2236f7fb541ce731c9a2dcfbcb70f2b56be8b

if [[ ! -e "$source_dir" ]]; then
    git clone --single-branch --branch galactic https://github.com/moveit/moveit_task_constructor.git "$source_dir"
    git -C "$source_dir" checkout --detach "$revision"
fi

if [[ "$(git -C "$source_dir" rev-parse --show-toplevel)" != "$source_dir" ||
      "$(git -C "$source_dir" rev-parse HEAD)" != "$revision" ]]; then
    printf 'Expected MTC revision %s in %s\n' "$revision" "$source_dir" >&2
    exit 1
fi

patch_file="$workspace/scripts/mtc-galactic-ogre.patch"
if ! git -C "$source_dir" apply --reverse --check "$patch_file" 2>/dev/null; then
    git -C "$source_dir" apply "$patch_file"
fi

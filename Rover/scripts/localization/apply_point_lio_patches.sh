#!/usr/bin/env bash
# Apply only the reviewed patch stack to the pinned, actual vendor Git checkout.
set -euo pipefail
rover_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
checkout=$(realpath -e -- "${1:-$rover_root/src/external/point_lio}")
expected=a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7
actual_root=$(git -C "$checkout" rev-parse --show-toplevel)
[[ $(realpath -- "$actual_root") == "$checkout" ]] || {
    echo 'Refusing a source archive inside another repository; use vcs import.' >&2
    exit 1
}
[[ $(git -C "$checkout" rev-parse HEAD) == "$expected" ]] || {
    echo "Point-LIO must be at the reviewed revision $expected." >&2
    exit 1
}
patches=(
    "$rover_root/patches/point_lio/0001-fix-rover-sensor-ingestion.patch"
    "$rover_root/patches/point_lio/0002-reject-regressing-lidar-timestamps.patch"
    "$rover_root/patches/point_lio/0003-export-rover-imu-odometry.patch"
    "$rover_root/patches/point_lio/0004-add-opt-in-wheel-velocity-measurement.patch"
    "$rover_root/patches/point_lio/0005-bound-validation-lidar-failure-buffer.patch"
    "$rover_root/patches/point_lio/0006-qualify-startup-and-sparse-scan-support.patch"
    "$rover_root/patches/point_lio/0007-record-validation-processing-phases.patch"
    "$rover_root/patches/point_lio/0008-keep-validation-executor-association-stable.patch"
)
# Upstream writes these tracked diagnostic files during normal execution.
# Preserve them and exclude only these outputs from source comparisons.
source_paths=(. ':!Log/pos_log.txt' ':!Log/mat_out.txt' ':!Log/imu_pbp.txt')
# A temporary index describes exactly the reviewed result. It also lets a
# repeated invocation distinguish this stack from partial or unrelated edits.
patch_index=$(mktemp)
rm -- "$patch_index"
trap 'rm -f -- "$patch_index"' EXIT
GIT_INDEX_FILE="$patch_index" git -C "$checkout" read-tree HEAD
for patch in "${patches[@]}"; do
    GIT_INDEX_FILE="$patch_index" git -C "$checkout" apply --cached --check --whitespace=error "$patch"
    GIT_INDEX_FILE="$patch_index" git -C "$checkout" apply --cached --whitespace=error "$patch"
done
git -C "$checkout" diff --cached --quiet || {
    echo 'Refusing staged vendor changes.' >&2
    exit 1
}
# Accept only an exact prefix of the reviewed stack, including upgrades from
# the previous two-patch checkpoint. Never reset or overwrite unrelated edits.
matched=-1
for ((count=0; count<=${#patches[@]}; count++)); do
    GIT_INDEX_FILE="$patch_index" git -C "$checkout" read-tree HEAD
    if (( count > 0 )); then
        for patch in "${patches[@]:0:count}"; do
            GIT_INDEX_FILE="$patch_index" git -C "$checkout" apply --cached "$patch"
        done
    fi
    if GIT_INDEX_FILE="$patch_index" git -C "$checkout" diff --quiet -- "${source_paths[@]}"; then
        matched=$count
        break
    fi
done
(( matched >= 0 )) || {
    echo 'Refusing partial patches or other vendor edits; inspect the checkout.' >&2
    exit 1
}
if (( matched == ${#patches[@]} )); then
    echo "Point-LIO $expected: all ${#patches[@]} reviewed patches already applied."
    exit 0
fi
for patch in "${patches[@]:matched}"; do
    git -C "$checkout" apply --check --whitespace=error "$patch"
    git -C "$checkout" apply --whitespace=error "$patch"
done
GIT_INDEX_FILE="$patch_index" git -C "$checkout" read-tree HEAD
for patch in "${patches[@]}"; do
    GIT_INDEX_FILE="$patch_index" git -C "$checkout" apply --cached "$patch"
done
GIT_INDEX_FILE="$patch_index" git -C "$checkout" diff --exit-code -- "${source_paths[@]}"
git -C "$checkout" diff --check -- "${source_paths[@]}"
echo "Point-LIO $expected: applied and verified ${#patches[@]} reviewed patches."

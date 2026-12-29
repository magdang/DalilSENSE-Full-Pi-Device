#!/bin/sh
# Package the committed Pi source and both pinned Prophesee revisions.
set -eu

if [ "$#" -ne 1 ]; then
    echo "Usage: sh tools/deploy/build_bundle.sh EXISTING_OUTPUT_DIRECTORY" >&2
    exit 2
fi

here=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
repo=$(git -C "$here" rev-parse --show-toplevel)
output=$(CDPATH='' cd -- "$1" && pwd)
revision=$(git -C "$repo" rev-parse HEAD)
pin=$(git -C "$repo" rev-parse "$revision:third_party/rpi-sensor-drivers")
name=dalilsense-pi-$(git -C "$repo" rev-parse --short=12 "$revision")
archive=$output/$name.tar.gz
if [ -e "$archive" ]; then
    echo "Release already exists: $archive" >&2
    exit 1
fi

work=$(mktemp -d "$output/.dalilsense-bundle.XXXXXX")
trap 'rm -r -- "$work"' EXIT
trap 'exit 1' HUP INT TERM
bundle=$work/$name
mkdir "$bundle"

export_commit() {
    url=$1
    commit=$2
    destination=$3
    mkdir -p "$destination"
    git init -q "$work/upstream"
    git -C "$work/upstream" fetch --no-tags --depth=1 "$url" "$commit"
    test "$(git -C "$work/upstream" rev-parse FETCH_HEAD)" = "$commit"
    git -C "$work/upstream" archive --output="$work/source.tar" "$commit"
    tar -xf "$work/source.tar" -C "$destination"
}

git -C "$repo" archive --output="$work/source.tar" "$revision" \
    tools README.md docs/pi-deployment.md docs/release-readiness-review.md docs/specifications.md
tar -xf "$work/source.tar" -C "$bundle"
driver=$bundle/third_party/rpi-sensor-drivers
export_commit https://github.com/prophesee-ai/rpi-sensor-drivers.git "$pin" "$driver"
# Follow the upstream prepare target's kernel-source pin without cloning a moving branch on the Pi.
kernel_pin=$(awk '$1 == "git" && $2 == "-C" && $3 == "drivers" && $4 == "checkout" {print $5}' "$driver/Makefile")
if [ "${#kernel_pin}" -ne 40 ]; then
    echo "Could not identify the pinned kernel driver in the Prophesee Makefile" >&2
    exit 1
fi
case "$kernel_pin" in *[!0-9a-f]*) exit 1 ;; esac
export_commit https://github.com/prophesee-ai/linux-sensor-drivers.git "$kernel_pin" "$driver/drivers"

(
    cd "$bundle"
    printf 'DalilSENSE: %s\nProphesee Pi wrapper: %s\nProphesee kernel driver: %s\n' \
        "$revision" "$pin" "$kernel_pin" > RELEASE.txt
    find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS
)
tar -czf "$work/$name.tar.gz" -C "$work" "$name"
ln "$work/$name.tar.gz" "$archive"
printf '%s\n' "$archive"

#!/usr/bin/env bash
# Build the AFS flight software's replay simulator (navsim) from any AFSElec commit.
#
#   scripts/build_navsim.sh <commit>        -> build/navsim-<commit>/navsim
#
# navsim compiles the firmware's own NavEKF, flight state machine and nav loop (pad hold included),
# so it behaves like the board did at that commit. The source is exported with `git archive`, so the
# AFSElec checkout itself is never touched.
#
# The AFSElec repo is $AFSELEC, else the afselec/ submodule, else ~/AFSElec.
set -euo pipefail

commit="${1:?usage: build_navsim.sh <commit>   (e.g. 4af4ae6 = Flight 1, master = current)}"
root="$(cd "$(dirname "$0")/.." && pwd)"
if [ -n "${AFSELEC:-}" ]; then afselec="$AFSELEC"
elif [ -d "$root/afselec/Code" ]; then afselec="$root/afselec"
else afselec="$HOME/AFSElec"; fi

sha="$(git -C "$afselec" rev-parse --short "$commit^{commit}")"
src="$root/build/src-$sha"
out="$root/build/navsim-$commit"

if [ ! -d "$src" ]; then
    mkdir -p "$src"
    git -C "$afselec" archive "$sha" Code/MainSoftware/Main | tar -x -C "$src"
fi

cmake -S "$src/Code/MainSoftware/Main/sim" -B "$out" -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "$out" -j 8 >/dev/null
echo "$out/navsim  (AFSElec $sha)"

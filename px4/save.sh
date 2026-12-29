#!/usr/bin/env bash
# ~/PX4-1.17.0에서 고친 코드를 이 저장소의 패치 두 개로 저장한다. 정식 v1.17.0과의 차이 전부가 들어간다. PX4 폴더는 바꾸지 않는다.
set -eo pipefail; cd "$(dirname "$(readlink -f "$0")")"; OUT=$PWD
PX4=${PX4_DIR:-$HOME/PX4-1.17.0}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
save() {  # 폴더 기준커밋 패치 제외경로...
  local d=$1 base=$2 o=$3; shift 3; export GIT_INDEX_FILE=$T/$o
  git -C "$d" read-tree "$base"; git -C "$d" add -A -- . "$@"
  git -C "$d" diff --cached --binary --full-index --no-ext-diff "$base" -- . "$@" > "$T/$o.new"; unset GIT_INDEX_FILE; }
save "$PX4" 'v1.17.0^{commit}' px4_v1.17.0.patch ':!Tools/simulation/gz' ':!.amsr_*'
save "$PX4/Tools/simulation/gz" "$(git -C "$PX4" rev-parse v1.17.0:Tools/simulation/gz)" gz_models.patch ':!models/amsr_vtol'
for o in px4_v1.17.0.patch gz_models.patch; do cp "$T/$o.new" "$OUT/$o"; done
[ ! -e "$PX4/.amsr_patched" ] || cat "$OUT"/*.patch | sha256sum > "$PX4/.amsr_patched"
git -C "$OUT" status --short -- .

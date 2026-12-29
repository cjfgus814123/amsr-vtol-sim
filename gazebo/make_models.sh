#!/usr/bin/env bash
# model.sdf.in의 @FUEL@을 이 폴더의 절대 경로로 채워 model.sdf를 만든다. 모델은 .in 파일을 고친다.
set -e; cd "$(dirname "$(readlink -f "$0")")"
for f in fuel_models/*/model.sdf.in models/box/model.sdf.in; do sed "s#@FUEL@#$PWD/fuel_models#" "$f" > "${f%.in}"; done

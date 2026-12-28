#!/bin/bash
set -euo pipefail
export LC_ALL=C
name=espfc-gz11-host-only-v1
dir=out/gz11
src=tests/gz11/isolation.cpp
reject() { echo "Forbidden GZ11 configuration: $1" >&2; exit 64; }
[[ $# == 1 && $1 == "$name" ]] || reject target
for key in $(compgen -e); do
  case "$key" in
    CC|CXX|LD|*FLAGS|*PATH_OVERRIDE|CPATH|CPLUS_INCLUDE_PATH|LIBRARY_PATH|PLATFORMIO*|ESP*|ARDUINO*|ARCH_RP*|GZ11*|UNIT_TEST) reject "$key";;
  esac
done
mkdir -p "$dir"
build=$(mktemp -d "$dir/run.XXXXXX")
echo "Target $name in $build"
compiler=(env -i PATH=/usr/bin:/bin /usr/bin/g++ -std=c++17 -O1 -fno-inline -nostdlib -fno-pie
          -fno-stack-protector -fno-exceptions -fno-rtti -Wall -Wextra -Werror)
for flag in absent ARDUINO ESP_PLATFORM ESP32 ESP32S2 ESP32S3 ESP32C3 ARCH_RP2040 ARCH_RP2350 PLATFORMIO UNIT_TEST ESPFC_PRODUCTION; do
  args=()
  if [[ $flag != absent ]]; then args=(-DGZ11_HOST_ONLY=1 "-D$flag"); fi
  if "${compiler[@]}" "${args[@]}" -fsyntax-only "$src" 2>"$build/$flag.err"; then exit 1; fi
  grep -q 'error: #error "GZ11 requires' "$build/$flag.err"
  echo "Rejected $flag"
done
"${compiler[@]}" -DGZ11_HOST_ONLY=1 -MMD -MF "$build/inputs.d" -c "$src" -o "$build/probe.o"
cd "$build"
cat inputs.d
python3 - <<'PY'
from os.path import normpath
deps = open('inputs.d').read().split(':',1)[1].replace(chr(92),'').split()
if list(map(normpath, deps)) != ['tests/gz11/isolation.cpp','lib/Espfc/src/Utils/Math.hpp']:
    raise SystemExit('Unexpected project dependencies')
PY
env -i PATH=/usr/bin:/bin /usr/bin/ld -static -e _start -Map=link.map -t -o "$name" probe.o >linked
cat linked
[[ $(cat linked) == probe.o ]]
[[ -z $(nm -u "$name") ]]
readelf -lWd "$name" >headers
cat headers
if grep -Eq 'INTERP|DYNAMIC|NEEDED' headers; then exit 1; fi
nm -C --defined-only "$name" | tee symbols
grep -Fx ESPFC-GZ11-HOST-ONLY-v1 <(strings "$name")
objdump -dC "$name" | tee assembly
[[ $(grep -cw syscall assembly) == 1 ]]
if objdump -d --no-show-raw-insn "$name" | grep -E '^[[:space:]]*[0-9a-f]+:[[:space:]]+(sysenter|int|in|out)\b'; then exit 1; fi
awk '$2 ~ /^[TtWw]$/ {print substr($0,20)}' symbols >code
grep -Fx _start code
grep -Fx 'int Espfc::Utils::deadband<int>(int, int)' code
if grep -Ev '^(_start|int Espfc::Utils::deadband<int>\(int, int\)|\(anonymous namespace\)::(check|FakeBench::(reset|requestOutput))\(\)( \[clone \.isra\.[0-9]+\])?)$' code; then exit 1; fi
sha256sum "$name" | tee digest
timeout 3 "./$name"
echo "GZ11 probe passed"

#!/bin/bash
set -euo pipefail
export LC_ALL=C
name=espfc-gz12-host-only-v1
dir=out/gz12
src=tests/gz12/replay.cpp
reject() { echo "Forbidden GZ12 configuration: $1" >&2; exit 64; }
[[ $# == 1 && $1 == "$name" ]] || reject target
for key in $(compgen -e); do
  case "$key" in
    CC|CXX|LD|*FLAGS|*PATH_OVERRIDE|CPATH|CPLUS_INCLUDE_PATH|LIBRARY_PATH|PLATFORMIO*|ESP*|ARDUINO*|ARCH_RP*|GZ12*|UNIT_TEST) reject "$key";;
  esac
done
mkdir -p "$dir"
build=$(mktemp -d "$dir/run.XXXXXX")
echo "Target $name in $build"
compiler=(env -i PATH=/usr/bin:/bin /usr/bin/g++ -std=c++17 -Ilib/Espfc/src -Ilib/Hal/include -ffunction-sections -O1 -fno-inline -nostdlib -fno-pie
          -fno-stack-protector -fno-exceptions -fno-rtti -Wall -Wextra -Werror)
for flag in absent ARDUINO ESP_PLATFORM ESP32 ESP32S2 ESP32S3 ESP32C3 ARCH_RP2040 ARCH_RP2350 PLATFORMIO UNIT_TEST ESPFC_PRODUCTION; do
  args=()
  if [[ $flag != absent ]]; then args=(-DGZ12_HOST_ONLY=1 "-D$flag"); fi
  if "${compiler[@]}" "${args[@]}" -fsyntax-only "$src" 2>"$build/$flag.err"; then exit 1; fi
  grep -q 'error: #error "GZ12 requires' "$build/$flag.err"
  echo "Rejected $flag"
done
"${compiler[@]}" -DGZ12_HOST_ONLY=1 -MMD -MF "$build/inputs.d" -c "$src" -o "$build/replay.o"
cd "$build"
cat inputs.d
python3 - <<'PY'
from os.path import normpath
deps = open('inputs.d').read().split(':',1)[1].replace(chr(92),'').split()
expected = ['tests/gz12/replay.cpp'] + ['lib/Espfc/src/Utils/' + f for f in
    ('Sma.ipp','Sma.hpp','Timer.cpp','Timer.hpp')] + ['lib/Hal/include/Hal/' + f for f in
    ('Board.hpp','FastCode.hpp','Time.hpp')]
if sorted(map(normpath, deps)) != sorted(expected):
    raise SystemExit('Unexpected project dependencies')
PY
env -i PATH=/usr/bin:/bin /usr/bin/ld --gc-sections --undefined=gz12_identity -static -e _start -Map=link.map -t -o "$name" replay.o >linked
cat linked
[[ $(cat linked) == replay.o ]]
[[ -z $(nm -u "$name") ]]
readelf -lWd "$name" >headers
cat headers
if grep -Eq 'INTERP|DYNAMIC|NEEDED' headers; then exit 1; fi
nm -C --defined-only "$name" | tee symbols
grep -Fx ESPFC-GZ12-HOST-ONLY-v1 <(strings "$name")
objdump -dC "$name" | tee assembly
[[ $(grep -cw syscall assembly) == 1 ]]
if objdump -d --no-show-raw-insn "$name" | grep -E '^[[:space:]]*[0-9a-f]+:[[:space:]]+(sysenter|int|in|out)\b'; then exit 1; fi
awk '$2 ~ /^[TtWw]$/ {print substr($0,20)}' symbols >code
grep -Fx _start code
grep -Fx micros code
grep -Fx 'Espfc::Utils::Timer::check()' code
grep -F '::update(float const&)' code
cat >expected <<'EOF'
(anonymous namespace)::check()
(anonymous namespace)::replay((anonymous namespace)::Sample const (&) [4])
Hal::abort(char const*)
Espfc::Utils::Sma<float, 2ul>::begin(unsigned long)
Espfc::Utils::Sma<float, 2ul>::update(float const&)
Espfc::Utils::Sma<float, 2ul>::Sma()
Espfc::Utils::Sma<float, 2ul>::Sma()
Espfc::Utils::Timer::setInterval(unsigned int)
Espfc::Utils::Timer::check(unsigned int)
Espfc::Utils::Timer::check()
Espfc::Utils::Timer::update(unsigned int)
Espfc::Utils::Timer::Timer()
Espfc::Utils::Timer::Timer()
unsigned long const& std::max<unsigned long>(unsigned long const&, unsigned long const&)
unsigned long const& std::min<unsigned long>(unsigned long const&, unsigned long const&)
unsigned long const& std::clamp<unsigned long>(unsigned long const&, unsigned long const&, unsigned long const&)
_start
micros
EOF
diff -u <(sort expected) <(sort code)
sha256sum "$name" | tee digest
timeout 3 "./$name"
echo "GZ12 replay passed"

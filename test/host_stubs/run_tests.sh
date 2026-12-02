#!/usr/bin/env bash
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$REPO"
python - <<'PY'
from pathlib import Path
p = Path('src/ModbusCommandHandler.h').read_text()
p = p.replace('#include "RS485Modbus.h"', '#include "RS485ModbusStub.h"')
Path('test/host_stubs/ModbusCommandHandlerHost.h').write_text(p)
PY
cd test/host_stubs
mkdir -p build
"${ZIG:-/c/Users/mason/AppData/Local/Programs/Python/Python313/Lib/site-packages/ziglang/zig.exe}" c++ -I. -o build/test_main.exe test_main.cpp
./build/test_main.exe

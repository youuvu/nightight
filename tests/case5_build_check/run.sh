#!/bin/sh
# case5: 固件构建 + 产物检查(需要已 source esp-idf/export.sh)
set -e
cd "$(dirname "$0")/../.."
if ! command -v idf.py >/dev/null 2>&1; then
    echo "[SKIP] 未找到 idf.py: 请先 source \$IDF_PATH/export.sh"
    exit 2
fi
if [ ! -f build/project_description.json ]; then
    idf.py set-target esp32c3
fi
idf.py build
python "$(dirname "$0")/check_build.py"

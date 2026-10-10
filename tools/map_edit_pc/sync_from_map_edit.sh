#!/usr/bin/env bash
# 将 src/navigation/map_edit/map_edit 的界面与功能同步到 map_edit_pc。
# 用法：./tools/map_edit_pc/sync_from_map_edit.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
SRC="$REPO_ROOT/src/navigation/map_edit/map_edit"
DST="$REPO_ROOT/tools/map_edit_pc/map_edit_pc"

if [[ ! -f "$SRC/map_editor.py" ]]; then
  echo "error: missing $SRC/map_editor.py" >&2
  exit 1
fi

echo "Sync map_edit -> map_edit_pc"
echo "  from: $SRC"
echo "  to:   $DST"

cp "$SRC/map_label.py" "$SRC/point_with_tag.py" "$DST/"
cp "$SRC/map_editor.py" "$DST/map_editor.py"

sed -i \
  -e '1s/.*/# PC 版 MapEditor — 无需本地 ROS2，通过 HTTP + rosbridge 连接机器人/' \
  -e 's/from map_edit\.map_label/from map_edit_pc.map_label/' \
  -e 's/from map_edit\.point_with_tag/from map_edit_pc.point_with_tag/' \
  -e 's/from map_edit import config as map_config/from map_edit_pc import config as pc_config/' \
  -e 's/from map_edit import __version__ as MAP_EDIT_VERSION/from map_edit_pc import __version__ as MAP_EDIT_PC_VERSION/' \
  -e 's/map_config/pc_config/g' \
  -e 's/MAP_EDIT_VERSION/MAP_EDIT_PC_VERSION/g' \
  -e 's/\[map_edit\]/[map_edit_pc]/g' \
  "$DST/map_editor.py"

python3 - "$DST/map_editor.py" <<'PY'
import sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text(encoding='utf-8')
old = '''        pc_mode = pc_config.is_pc_mode()
        title_suffix = " PC 版" if pc_mode else ""
        self.setWindowTitle(f"地图编辑器{title_suffix}（V{MAP_EDIT_PC_VERSION}）")'''
new = '''        self.setWindowTitle(f"地图编辑器 PC 版（V{MAP_EDIT_PC_VERSION}）")'''
if old not in text:
    raise SystemExit('error: title block not found in map_editor.py after sed')
path.write_text(text.replace(old, new), encoding='utf-8')
print('  map_editor.py: OK')
PY

# 对齐版本号（与 map_edit 一致）
SRC_VER=$(python3 -c "import importlib.util; spec=importlib.util.spec_from_file_location('m', '$SRC/__init__.py'); m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m); print(m.__version__)")
python3 - "$DST/__init__.py" "$SRC_VER" <<'PY'
import re
import sys
from pathlib import Path

path = Path(sys.argv[1])
version = sys.argv[2]
text = path.read_text(encoding='utf-8')
text, n = re.subn(r'__version__\s*=\s*["\'][^"\']+["\']', f'__version__ = "{version}"', text, count=1)
if n != 1:
    raise SystemExit('error: __version__ not updated')
path.write_text(text, encoding='utf-8')
print(f'  __version__ = {version}')
PY

echo "Done."

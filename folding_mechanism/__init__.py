from pathlib import Path
from types import ModuleType
import sys

_package_dir = Path(__file__).resolve().parent
_project_root = _package_dir.parent
if str(_project_root) not in sys.path:
    sys.path.insert(0, str(_project_root))

_legacy_can_box_dir = _package_dir / "can-box"
_can_box_module_name = f"{__name__}.can_box"

if _can_box_module_name not in sys.modules:
    _can_box_module = ModuleType(_can_box_module_name)
    _can_box_module.__path__ = [str(_legacy_can_box_dir)]
    sys.modules[_can_box_module_name] = _can_box_module

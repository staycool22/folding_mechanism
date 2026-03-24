from pathlib import Path
from types import ModuleType
import sys

_legacy_can_box_dir = Path(__file__).resolve().parent / "can-box"
_can_box_module_name = f"{__name__}.can_box"

if _can_box_module_name not in sys.modules:
    _can_box_module = ModuleType(_can_box_module_name)
    _can_box_module.__path__ = [str(_legacy_can_box_dir)]
    sys.modules[_can_box_module_name] = _can_box_module

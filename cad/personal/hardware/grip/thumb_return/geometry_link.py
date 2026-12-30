"""Loads ../glove/geometry.py as `skin`. Both files are called geometry.py, so a plain import would find the wrong one."""

import importlib.util
import sys
from pathlib import Path

GLOVE = Path(__file__).resolve().parents[1] / "glove"
sys.path.append(str(GLOVE))  # it imports twocores
spec = importlib.util.spec_from_file_location("glove_geometry", GLOVE / "geometry.py")
skin = importlib.util.module_from_spec(spec)
sys.modules["glove_geometry"] = skin
spec.loader.exec_module(skin)

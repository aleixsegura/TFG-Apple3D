import sys
from pathlib import Path

PYTHON_DIR = Path(__file__).resolve().parent.parent
for directory in (PYTHON_DIR, PYTHON_DIR / 'src'):  # apple3d (stage 2) and the thesis scripts (stage 1)
    if str(directory) not in sys.path:
        sys.path.insert(0, str(directory))

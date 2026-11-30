"""Make the project root importable, so tests can `import stl_robustness`."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

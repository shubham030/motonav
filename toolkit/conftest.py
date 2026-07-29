"""Ensure the toolkit root is importable so `import motonav` works when pytest
is run from any directory."""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))

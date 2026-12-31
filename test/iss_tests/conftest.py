"""pytest config for ISS unit tests. Run from project root:
    .venv/bin/python -m pytest test/iss_tests -q
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
sys.path.insert(0, HERE)

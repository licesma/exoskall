import os
import sys
import tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT))
tempfile.tempdir = str(ROOT / '_review/tmp')
os.environ['TMPDIR'] = tempfile.tempdir

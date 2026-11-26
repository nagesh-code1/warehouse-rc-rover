import os
import sys

# make the pure-python modules importable when pytest runs straight from the source tree
HERE = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
for path in (os.path.join(ROOT, "src", "warehouse_common"), os.path.join(ROOT, "src", "warehouse_bringup"),
             os.path.join(ROOT, "scripts")):
    sys.path.insert(0, path)

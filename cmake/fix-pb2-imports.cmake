# Copies a protoc-generated Python module from IN to OUT, turning its imports of
# sibling modules ("import Pose_pb2 as ...") into package-relative ones
# ("from . import Pose_pb2 as ..."), so the generated modules work from within
# a Python package without touching sys.path.
#
# Usage: cmake -DIN=<x_pb2.py> -DOUT=<x_pb2.py> -P fix-pb2-imports.cmake

file(READ "${IN}" CONTENT)
string(REGEX REPLACE
  "\nimport ([A-Za-z0-9_]+_pb2) as "
  "\nfrom . import \\1 as "
  CONTENT "${CONTENT}")
file(WRITE "${OUT}" "${CONTENT}")

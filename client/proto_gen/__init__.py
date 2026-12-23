"""The generated protobuf and gRPC modules. Do not edit the `*_pb2*` files; README.md says how to regenerate them.

protoc writes them to import each other as top-level modules (`import lidar_pb2`), so importing this package puts its
folder on `sys.path`. Import them as `from proto_gen import slam_pb2`.
"""

import sys
from pathlib import Path

_FOLDER = str(Path(__file__).resolve().parent)
if _FOLDER not in sys.path:
    sys.path.insert(0, _FOLDER)

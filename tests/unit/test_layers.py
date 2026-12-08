"""Constitution I and III: the core never imports ROS, and layers only reach down."""

import ast
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[2] / "src" / "defender"
ROS = ("rclpy", "rosbag2_py", "geometry_msgs", "std_msgs", "rosidl_runtime_py")
ALLOWED = {
    "entities": {"entities"},
    "services": {"entities", "services", "core"},
    "gateways": {"entities", "gateways", "core"},
    "usecase": {"entities", "services", "gateways", "usecase", "core"},
    "handler": {"entities", "usecase", "gateways", "handler", "core"},
}


def imports(path: Path) -> list[str]:
    names = []
    for node in ast.walk(ast.parse(path.read_text("utf-8"))):
        if isinstance(node, ast.Import):
            names.extend(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.append(node.module)
    return names


@pytest.mark.parametrize("layer", sorted(ALLOWED))
def test_layer_imports(layer: str) -> None:
    for path in (SRC / layer).glob("*.py"):
        for name in imports(path):
            if layer in ("entities", "services", "usecase"):
                assert not name.startswith(ROS), f"{path.name} imports {name}"
            if name.startswith("defender."):
                target = name.split(".")[1]
                assert target in ALLOWED[layer], f"{path.name} reaches {name}"

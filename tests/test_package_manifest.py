"""package.xml declares every ROS package in use, and ROS can start the installed scripts."""

import ast
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

PACKAGE = Path(__file__).parents[1] / 'tiago_exam'
LOOKUPS = {'get_package_share_directory', 'get_package_prefix', 'include_launch_py_description'}
# Modules whose package has another name.
PACKAGE_OF = {'PyKDL': 'python_orocos_kdl', 'numpy': 'python3-numpy', 'yaml': 'python3-yaml'}


def packages_used(tree):
    """Names in package lookups, Node(package=...), 'ros2 run', lists of packages and imports."""
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            if getattr(node.func, 'id', None) in LOOKUPS:
                yield getattr(node.args[0], 'value', None)
            for keyword in node.keywords:
                if keyword.arg == 'package':
                    yield keyword.value.value
        elif isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', None) == 'packages':
            yield from ast.literal_eval(node.value)
        elif isinstance(node, ast.List):
            words = [getattr(item, 'value', None) for item in node.elts[:3]]
            if words[:2] in (['ros2', 'run'], ['ros2', 'launch']):
                yield words[2]
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            names = [node.module] if isinstance(node, ast.ImportFrom) else [
                alias.name for alias in node.names]
            for module in (name.split('.')[0] for name in names):
                if module not in sys.stdlib_module_names:
                    yield PACKAGE_OF.get(module, module)


def test_the_manifest_declares_every_package_in_use():
    manifest = ET.parse(PACKAGE / 'package.xml').getroot()
    declared = {element.text for element in manifest.iter('exec_depend')}
    declared.add(manifest.findtext('name'))
    undeclared = {}
    for path in sorted(PACKAGE.glob('*/*.py')):
        used = set(packages_used(ast.parse(path.read_text(encoding='utf-8')))) - {None}
        if used - declared:
            undeclared[path.name] = sorted(used - declared)
    assert undeclared == {}


def test_the_scripts_are_executable():
    # 'colcon build --symlink-install' links to these files, and ROS only starts a node whose
    # file is executable. Git knows the mode on every system, Windows does not.
    listing = subprocess.run(['git', 'ls-files', '--stage', 'scripts'], cwd=PACKAGE,
                             capture_output=True, text=True, check=True).stdout.splitlines()
    assert listing
    assert [line for line in listing if not line.startswith('100755')] == []

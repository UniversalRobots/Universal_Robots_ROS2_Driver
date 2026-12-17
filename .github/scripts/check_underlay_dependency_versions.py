#!/usr/bin/env python3

import operator
import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from catkin_pkg.package import parse_package
from packaging.version import Version

VERSION_CHECKS = (
    ("version_lt", operator.lt, "<"),
    ("version_lte", operator.le, "<="),
    ("version_eq", operator.eq, "=="),
    ("version_gte", operator.ge, ">="),
    ("version_gt", operator.gt, ">"),
)
DEPENDENCY_TYPES = (
    "build_depends",
    "buildtool_depends",
    "build_export_depends",
    "buildtool_export_depends",
    "exec_depends",
    "test_depends",
    "doc_depends",
)


def main(workspace):
    # Let colcon honor discovery rules such as COLCON_IGNORE.
    paths = subprocess.check_output(
        ["colcon", "list", "--base-paths", "src", "--paths-only"],
        cwd=workspace,
        text=True,
    ).splitlines()
    packages = [
        parse_package(str(manifest))
        for path in paths
        if (manifest := workspace / path / "package.xml").is_file()
    ]
    source_names = {package.name for package in packages}
    installed = {}
    mismatches = set()

    for package in packages:
        package.evaluate_conditions(os.environ)
        for dependency_type in DEPENDENCY_TYPES:
            for dependency in getattr(package, dependency_type):
                if not dependency.evaluated_condition or dependency.name in source_names:
                    continue
                constraints = [
                    (compare, symbol, requirement)
                    for attr, compare, symbol in VERSION_CHECKS
                    if (requirement := getattr(dependency, attr)) is not None
                ]
                if not constraints:
                    continue

                if dependency.name not in installed:
                    try:
                        share = get_package_share_directory(dependency.name)
                    except PackageNotFoundError:
                        # rosdep keys for system libraries need not be ROS packages.
                        installed[dependency.name] = None
                    else:
                        manifest = Path(share) / "package.xml"
                        installed[dependency.name] = (
                            parse_package(str(manifest)).version,
                            manifest,
                        )
                if installed[dependency.name] is None:
                    continue

                version, manifest = installed[dependency.name]
                for compare, symbol, requirement in constraints:
                    if not compare(Version(version), Version(requirement)):
                        mismatches.add(
                            f"{package.name}: {dependency.name} {symbol} {requirement} required, "
                            f"found {version} in {manifest}"
                        )

    for mismatch in sorted(mismatches):
        print(f"Unsatisfied ROS dependency version: {mismatch}", file=sys.stderr)
    return int(bool(mismatches))


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1]).resolve()))

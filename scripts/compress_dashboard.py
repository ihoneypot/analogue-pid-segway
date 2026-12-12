import atexit
import gzip
import shutil
import tempfile
from pathlib import Path

from SCons.Script import COMMAND_LINE_TARGETS, Import

Import("env")

if {"buildfs", "uploadfs", "uploadfsota"}.intersection(COMMAND_LINE_TARGETS):
    source = Path(env.subst("$PROJECT_DATA_DIR"))
    build_dir = Path(env.subst("$BUILD_DIR"))
    build_dir.mkdir(parents=True, exist_ok=True)
    staging = tempfile.TemporaryDirectory(prefix="dashboard-", dir=build_dir)
    atexit.register(staging.cleanup)
    dashboard = Path(staging.name)
    shutil.copytree(source, dashboard, dirs_exist_ok=True)

    for name in ("index.html", "style.css", "scope.js", "dashboard.js", "app.js"):
        asset = dashboard / name
        compressed = gzip.compress(asset.read_bytes(), mtime=0)
        asset.with_name(name + ".gz").write_bytes(compressed)
    env.Replace(PROJECT_DATA_DIR=str(dashboard))

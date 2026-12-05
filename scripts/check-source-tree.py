#!/usr/bin/env python3
"""Reject generated/local files in the Git index or a selected revision's history."""

import argparse
import os
from pathlib import PurePosixPath
import subprocess
import sys

MAX_BYTES = 10 * 1024 * 1024
WRAPPER = "smart-drive-client/gradle/wrapper/gradle-wrapper.jar"
LOCAL_DIRS = {
    ".agents", ".codex", ".codex_tmp", ".tooling", ".git-history-backup",
    ".vscode", ".idea", ".devcontainer", ".cache", ".trae", ".gradle",
    ".kotlin", ".pio", ".espressif", ".clangd", ".ccls-cache",
    ".venv", "venv", "node_modules", "__pycache__", "cmakefiles",
    "build", "debug", "release", "out", "dist", "artifacts", "managed_components",
}
GENERATED_NAMES = {
    "sdkconfig", "sdkconfig.old", "local.properties", "cmakecache.txt",
    "cmake_install.cmake", "compile_commands.json", "flasher_args.json",
    "install_manifest.txt", "ctesttestfile.cmake", ".env",
}
GENERATED_EXTENSIONS = {
    ".o", ".obj", ".a", ".lib", ".so", ".dll", ".exe", ".out", ".elf",
    ".map", ".bin", ".hex", ".uf2", ".zip", ".7z", ".rar", ".tar", ".gz",
    ".apk", ".aab", ".msi", ".class", ".jar", ".pyc", ".pyo", ".pyd",
    ".log", ".tmp", ".bak", ".swp", ".swo", ".jks", ".keystore", ".p12", ".pfx",
}


def forbidden(path):
    if path == WRAPPER:
        return False
    item = PurePosixPath(path)
    return (
        any(part.lower() in LOCAL_DIRS for part in item.parts[:-1])
        or item.parts[0] == "tmp"
        or item.name.lower() in GENERATED_NAMES
        or (item.name.startswith(".env.") and item.name != ".env.example")
        or item.suffix.lower() in GENERATED_EXTENSIONS
    )


def git(*args, data=None):
    return subprocess.run(
        ["git", *args], input=data, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, check=True,
    ).stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--history", metavar="REV", help="audit all snapshots reachable from REV")
    args = parser.parse_args()
    # Hooks may run from a subdirectory; paths must remain repository-relative.
    root = git("rev-parse", "--show-toplevel").decode().strip()
    os.chdir(root)
    entries = {}
    revisions = git("rev-list", args.history).splitlines() if args.history else [None]
    for revision in revisions:
        if revision is None:
            records = git("ls-files", "--stage", "-z").split(b"\0")
        else:
            records = git("ls-tree", "-rz", "--full-tree", revision.decode()).split(b"\0")
        for record in filter(None, records):
            metadata, path = record.split(b"\t", 1)
            fields = metadata.split()
            oid = fields[1] if revision is None else fields[2]
            entries[(oid, path)] = None
    failures = []
    for oid, raw_path in entries:
        path = raw_path.decode("utf-8", errors="replace")
        if forbidden(path):
            failures.append(f"generated/local file: {path}")
    objects = sorted({oid for oid, _ in entries})
    sizes = {}
    if objects:
        output = git("cat-file", "--batch-check=%(objectname) %(objecttype) %(objectsize)",
                     data=b"\n".join(objects) + b"\n")
        for line in output.splitlines():
            oid, kind, size = line.split()
            if kind == b"blob":
                sizes[oid] = int(size)
    for oid, path in entries:
        size = sizes.get(oid, 0)
        if size > MAX_BYTES:
            failures.append(f"file exceeds 10 MiB ({size} bytes): {path.decode('utf-8', errors='replace')}")
    if failures:
        print("Source audit FAILED:", file=sys.stderr)
        for failure in sorted(set(failures)):
            print(f"  {failure}", file=sys.stderr)
        return 1
    scope = f"{len(revisions)} commits" if args.history else "Git index"
    print(f"Source audit OK: {scope}, {len(entries)} file versions, no generated/local files or oversized blobs.")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except subprocess.CalledProcessError as error:
        print(error.stderr.decode(errors="replace"), file=sys.stderr)
        sys.exit(error.returncode)

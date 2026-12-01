"""Offline app/config/partition release; no bootloader, flash arguments or serial access."""
import argparse
import json
from pathlib import Path
import re
import sys
import tempfile

import ota_trial as guard


def read_build_info(build_dir):
    build_dir = Path(build_dir)
    description = json.loads((build_dir / "project_description.json").read_text(encoding="utf-8"))
    compilers = list((build_dir / "CMakeFiles").glob("*/CMakeCCompiler.cmake"))
    guard.require(len(compilers) == 1, "Unambiguous CMake compiler metadata required")
    text = compilers[0].read_text(encoding="utf-8")
    values = {}
    for key in ("ID", "VERSION"):
        match = re.search(r'set\(CMAKE_C_COMPILER_' + key + r' "([^"]+)"\)', text)
        guard.require(match is not None, "Compiler identity/version metadata missing")
        values[key.lower()] = match.group(1)
    return {"esp_idf": description["git_revision"], "project": description["project_name"],
            "project_version": description["project_version"], "compiler": values,
            "cmake": compilers[0].parent.name}


def package(stock, artifacts, output_root):
    guard.check_tool_version()
    output_root = Path(output_root).resolve()
    guard.require(output_root.is_dir(), "Release output root must already exist")
    guard.require(guard.validate_artifacts(artifacts.files, stock) == artifacts.payload,
                  "Release artifacts changed after check")
    directory = Path(tempfile.mkdtemp(prefix="daikin-guarded-release-", dir=output_root))
    for key, name in guard.ARTIFACT_NAMES.items():
        guard.save(directory / name, artifacts.files[key])
    manifest_path = directory / "manifest.json"
    guard.save_json(manifest_path, artifacts.release_manifest())
    # Reread the packaged files through the same checker used by guarded trial.
    checked = guard.load_artifacts(stock, manifest_path=manifest_path)
    guard.require(checked.image == artifacts.image and checked.payload == artifacts.payload,
                  "Packaged release reread mismatch")
    return manifest_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("check", "package"))
    guard.add_artifact_arguments(parser)
    guard.add_stock_arguments(parser)
    parser.add_argument("--output-root", type=Path, help="Existing directory for a unique, never-overwritten release")
    args = parser.parse_args(argv)
    try:
        guard.configure_session(args)
        guard.require(args.action == "package" or args.output_root is None,
                      "--output-root is only valid with package")
        if args.action == "package":
            guard.require(args.output_root is not None, "package requires --output-root")
            guard.require(args.build_dir is not None or args.manifest is not None,
                          "package requires an explicit --build-dir or --manifest")
        stock = guard.stock_data()
        artifacts = guard.load_artifacts(stock, args.build_dir, args.image, args.manifest)
        guard.print_check(artifacts)
        if args.action == "package":
            if args.build_dir is not None:
                artifacts.build_info = read_build_info(args.build_dir)
            manifest = package(stock, artifacts, args.output_root)
            script = Path(guard.__file__).resolve()
            print(f"Guarded release manifest: {manifest}")
            print(f'Offline checker: "{sys.executable}" "{script}" check --manifest "{manifest}"')
            print("Only app/config/partition/manifest exported. No bootloader or standard flash arguments.")
        return 0
    except guard.HANDLED as error:
        print(f"Offline release rejected: {error}", file=sys.stderr)
        return 130 if isinstance(error, KeyboardInterrupt) else 2


if __name__ == "__main__":
    sys.exit(main())

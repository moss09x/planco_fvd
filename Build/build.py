#!/usr/bin/env python3
"""Build and optionally deploy Mod_ForceEdit for Planet Coaster 2."""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

from ui_package import PPUIPkgFile

MOD_NAME = "Mod_PlanCoFVD"
DEFAULT_OVLDATA = Path(
    "/home/moss/.steam/debian-installation/steamapps/common/Planet Coaster 2/Win64/ovldata"
)


def build_ui_packages(project_root: Path, ovl_rel: str) -> None:
    ovl_dir = project_root / ovl_rel.lstrip("./")
    uipackages_file = ovl_dir / ".uipackages"
    if not uipackages_file.exists():
        return

    for raw in uipackages_file.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        ui_folder = ovl_dir / line.lstrip("./")
        if not ui_folder.exists():
            print(f"  [UI] Skipping missing folder: {ui_folder}")
            continue
        out_pkg = ui_folder.parent / f"{ui_folder.name}.ppuipkg"
        basic_path = f"{MOD_NAME}/{ovl_rel.lstrip('./')}"
        print(f"  [UI] Packing {ui_folder.name} -> {out_pkg.name} (basic_path={basic_path})")
        with PPUIPkgFile(basic_path, str(out_pkg)) as pkg:
            pkg.importall(str(ui_folder))


def build_ovls(project_root: Path) -> list[Path]:
    cobra_dir = project_root / ".tools" / "cobra-tools"
    cobra_py = cobra_dir / ".venv" / "bin" / "python"
    ovl_cmd = cobra_dir / "ovl_tool_cmd.py"

    if not cobra_py.exists() or not ovl_cmd.exists():
        raise FileNotFoundError(
            f"Cobra Tools not found at {cobra_dir}. Expected {cobra_py} and {ovl_cmd}."
        )

    ovlpaths = project_root / ".ovlpaths"
    built: list[Path] = []

    for raw in ovlpaths.read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue

        rel = line.lstrip("./")
        input_dir = project_root / rel
        output_ovl = project_root / f"{rel}.ovl"

        print(f"[Build] {rel} -> {output_ovl.name}")
        build_ui_packages(project_root, line)

        # Stage flattened Lua files + top-level OVL assets so cobra-tools packs every module
        stage_dir = project_root / "Build" / ".stage" / rel
        if stage_dir.exists():
            shutil.rmtree(stage_dir)
        stage_dir.mkdir(parents=True, exist_ok=True)

        lua_count = 0
        for src in sorted(input_dir.rglob("*.lua")):
            rel_parts = src.relative_to(input_dir).parts
            flat_name = ".".join(rel_parts).lower()
            shutil.copy2(src, stage_dir / flat_name)
            lua_count += 1

        for pkg_file in sorted(input_dir.glob("*.ppuipkg")):
            shutil.copy2(pkg_file, stage_dir / pkg_file.name)

        print(f"  [Stage] Prepared {lua_count} Lua modules + UI packages")

        env = dict(os.environ)
        shim_dir = str(project_root / "Build" / "bin")
        env["PATH"] = f"{shim_dir}:{env.get('PATH', '')}"

        cmd = [
            str(cobra_py),
            str(ovl_cmd),
            "new",
            "-i",
            str(stage_dir),
            "-g",
            "Planet Coaster 2",
            "-o",
            str(output_ovl),
            "--force",
        ]
        res = subprocess.run(cmd, cwd=str(project_root), env=env, capture_output=True, text=True)
        if res.returncode != 0 or "ERROR |" in res.stdout or "ERROR |" in res.stderr:
            print(res.stdout)
            print(res.stderr, file=sys.stderr)
            raise RuntimeError(f"ovl_tool_cmd failed for {rel} (exit {res.returncode})")
        print(f"  [OVL] Built {output_ovl.name} ({output_ovl.stat().st_size:,} bytes)")
        built.append(output_ovl)

    return built


def deploy(project_root: Path, built_ovls: list[Path], ovldata_dir: Path) -> None:
    target = ovldata_dir / MOD_NAME
    target.mkdir(parents=True, exist_ok=True)

    shutil.copy2(project_root / "Manifest.xml", target / "Manifest.xml")
    for ovl in built_ovls:
        shutil.copy2(ovl, target / ovl.name)

    print(f"[Deploy] Installed {MOD_NAME} -> {target}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Build and deploy Mod_ForceEdit")
    parser.add_argument(
        "--deploy",
        action="store_true",
        help="Copy Manifest.xml and built .ovl files to Planet Coaster 2 ovldata",
    )
    parser.add_argument(
        "--ovldata",
        type=Path,
        default=DEFAULT_OVLDATA,
        help="Path to Planet Coaster 2 Win64/ovldata directory",
    )
    args = parser.parse_args()

    project_root = Path(__file__).resolve().parent.parent
    built = build_ovls(project_root)
    if args.deploy:
        deploy(project_root, built, args.ovldata)


if __name__ == "__main__":
    main()

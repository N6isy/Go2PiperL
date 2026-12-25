"""One-time conversion of local trash source models into runtime USD assets.

Run this script with the same Python environment used by Isaac Lab. Source
exports are intentionally git-ignored; only the generated ``usd/`` directory
is needed by the simulator and should be committed.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from pathlib import Path

from isaaclab.app import AppLauncher


ASSETS_DIR = Path(__file__).resolve().parent
TRASH_CLASSES = ("bowl", "yellow_cube", "zucchini")
IMAGE_SUFFIXES = {".png", ".jpg", ".jpeg", ".tif", ".tiff", ".exr"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--force",
        action="store_true",
        help="Replace the existing generated directory for each asset.",
    )
    AppLauncher.add_app_launcher_args(parser)
    return parser.parse_args()


args_cli = parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app


import isaaclab.sim as sim_utils  # noqa: E402
from isaaclab.sim.converters import MeshConverter, MeshConverterCfg  # noqa: E402
from pxr import Sdf, Usd  # noqa: E402


def _source_obj(class_name: str) -> Path:
    return ASSETS_DIR / class_name / f"{class_name}-obj" / f"{class_name}.obj"


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _resolve_texture(asset_path: str, usd_file: Path, source_dir: Path) -> Path | None:
    candidate = Path(asset_path)
    candidates = [candidate] if candidate.is_absolute() else [
        usd_file.parent / candidate,
        source_dir / candidate,
        source_dir / candidate.name,
    ]
    for item in candidates:
        resolved = item.resolve()
        if resolved.is_file():
            return resolved
    return None


def _vendor_texture_dependencies(output_dir: Path, source_dir: Path) -> list[str]:
    """Copy referenced images beside the USD and rewrite paths relatively."""
    texture_dir = output_dir / "textures"
    copied: set[str] = set()

    for usd_file in sorted(output_dir.glob("*.usd")):
        stage = Usd.Stage.Open(str(usd_file))
        if stage is None:
            raise RuntimeError(f"Could not open generated USD: {usd_file}")

        changed = False
        for prim in stage.TraverseAll():
            for attribute in prim.GetAttributes():
                value = attribute.Get()
                if not isinstance(value, Sdf.AssetPath) or not value.path:
                    continue
                if Path(value.path).suffix.lower() not in IMAGE_SUFFIXES:
                    continue

                source_texture = _resolve_texture(value.path, usd_file, source_dir)
                if source_texture is None:
                    raise FileNotFoundError(
                        f"Texture referenced by {usd_file.name} could not be resolved: {value.path}"
                    )
                texture_dir.mkdir(parents=True, exist_ok=True)
                target = texture_dir / source_texture.name
                if source_texture.resolve() != target.resolve():
                    shutil.copy2(source_texture, target)
                attribute.Set(Sdf.AssetPath(f"textures/{target.name}"))
                copied.add(target.name)
                changed = True

        if changed:
            stage.GetRootLayer().Save()

    return sorted(copied)


def convert_one(class_name: str) -> dict[str, object]:
    source_obj = _source_obj(class_name)
    if not source_obj.is_file():
        raise FileNotFoundError(
            f"Missing source OBJ: {source_obj}\n"
            "Keep the source export locally for conversion; it is intentionally not committed."
        )

    output_dir = ASSETS_DIR / "usd" / class_name
    if args_cli.force and output_dir.is_dir():
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    converter = MeshConverter(
        MeshConverterCfg(
            asset_path=str(source_obj),
            usd_dir=str(output_dir),
            usd_file_name=f"{class_name}.usd",
            force_usd_conversion=args_cli.force,
            make_instanceable=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                rigid_body_enabled=True,
                kinematic_enabled=False,
                linear_damping=1.0,
                angular_damping=2.0,
                max_depenetration_velocity=0.5,
            ),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.1),
            collision_props=sim_utils.CollisionPropertiesCfg(
                collision_enabled=True,
                contact_offset=0.005,
                rest_offset=0.0,
            ),
            mesh_collision_props=sim_utils.ConvexHullPropertiesCfg(),
        )
    )

    main_usd = Path(converter.usd_path).resolve()
    textures = _vendor_texture_dependencies(output_dir, source_obj.parent)
    usd_files = sorted(path.name for path in output_dir.glob("*.usd"))
    return {
        "class_name": class_name,
        "source": str(source_obj),
        "source_sha256": _sha256(source_obj),
        "main_usd": str(main_usd.relative_to(ASSETS_DIR)),
        "usd_files": usd_files,
        "textures": textures,
        "output_bytes": sum(path.stat().st_size for path in output_dir.rglob("*") if path.is_file()),
    }


def main() -> None:
    results = [convert_one(class_name) for class_name in TRASH_CLASSES]
    manifest_path = ASSETS_DIR / "usd" / "manifest.json"
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    with manifest_path.open("w", encoding="utf-8") as stream:
        json.dump({"assets": results}, stream, ensure_ascii=False, indent=2)

    print(f"[INFO] Converted {len(results)} trash assets into: {manifest_path.parent}")
    print("[INFO] Commit assets/usd/; source exports can remain ignored or be archived elsewhere.")


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()


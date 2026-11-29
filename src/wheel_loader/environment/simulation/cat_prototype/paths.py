"""Explicit local asset and output locations; no workstation-specific paths."""
import os
from pathlib import Path

ASSET_ROOT = Path(os.environ.get("WHEEL_LOADER_CAT_ASSETS", ".local/vehicles/cat_cad_v1")).resolve()
AUDIT_ROOT = Path(os.environ.get("WHEEL_LOADER_CAT_AUDIT", str(ASSET_ROOT.parent / "cat_cad_audit"))).resolve()
RUN_ROOT = Path(os.environ.get("WHEEL_LOADER_CAT_RUNS", "outputs/cat_prototype")).resolve()


def require_assets():
    needed = [AUDIT_ROOT / "assembly_refs.json", ASSET_ROOT / "cavity_reference.npz"]
    missing = [str(path) for path in needed if not path.is_file()]
    if not any((ASSET_ROOT / "bucket_collision_v2").glob("part_*.npz")):
        missing.append(str(ASSET_ROOT / "bucket_collision_v2"))
    if missing:
        raise FileNotFoundError("CAT prototype assets are local-only and are not distributed. "
                                "Set WHEEL_LOADER_CAT_ASSETS and WHEEL_LOADER_CAT_AUDIT; missing: " + ", ".join(missing))

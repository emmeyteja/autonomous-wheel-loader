"""Explicit model selection without optional archive dependencies."""

from dataclasses import dataclass
from pathlib import Path

from .parameters import load_parameters


@dataclass(frozen=True)
class WA320Loader:
    parameters: dict

    @classmethod
    def load(cls, root: Path):
        return cls(load_parameters(root / "configs/vehicle/wa320.yaml"))


VEHICLE_MODELS = {"wa320": WA320Loader}


def select_vehicle(name="wa320", *, root=Path(".")):
    if name not in VEHICLE_MODELS:
        raise ValueError(f"Unknown vehicle: {name}")
    return WA320Loader.load(Path(root))

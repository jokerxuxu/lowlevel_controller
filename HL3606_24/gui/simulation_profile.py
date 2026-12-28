"""Select the offline model without changing hardware profiles."""
import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROFILES = {
    "legacy": HERE / "routed_profile.json",
    "v49": HERE.parents[1] / "model/v49_hl3606/compatible_profile.json",
    "v49-wrist": HERE.parents[1] / "model/v49_hl3606/routed_profile.json",
}


def simulation_profile():
    name = os.environ.get("LOWLEVEL_SIM_MODEL", "legacy")
    if name not in PROFILES:
        raise ValueError(f"Unknown simulation model: {name}")
    return PROFILES[name]

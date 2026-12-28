"""Select the offline model without changing hardware profiles."""
import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROFILES = {
    "V1": HERE / "routed_profile.json",
    "V2": HERE.parents[1] / "model/v49_hl3606/compatible_profile.json",
    "V2-wrist": HERE.parents[1] / "model/v49_hl3606/routed_profile.json",
}


def simulation_version():
    name = os.environ.get("LOWLEVEL_SIM_MODEL", "V1").lower()
    aliases = {"legacy": "V1", "v49": "V2", "v49-wrist": "V2-wrist"}
    aliases.update({key.lower(): key for key in PROFILES})
    if name not in aliases:
        raise ValueError(f"Unknown simulation model: {name}")
    return aliases[name]


def simulation_profile():
    return PROFILES[simulation_version()]

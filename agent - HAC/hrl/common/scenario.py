"""The signal set-up, read from configs/set_parameters.py exactly as the MPC reads it.

ped_phasing = "Exclusive"
    9 phases: the 8 vehicle phases and the all-walk phase 8, which serves every crossing
    and every bike lane. Leaving a vehicle phase: yellow_time of yellow (all_red_time = 0).
    Leaving phase 8: 20 s of all-red, the pedestrian clearance (mpc_agent.py sets
    all_red_clearance = 20).
ped_phasing = "Concurrent", ped_subsetting in permitted_right / protected_right / LPI / delayed_turn
    8 phases (the GAMS models fix the all-walk phase p('9') to 0). Leaving a phase that
    serves a crossing: ped_FDW s of flashing don't-walk (vehicles keep their green, crossings
    red), then yellow and all-red. Leaving any other phase: yellow and all-red. With
    ped_LPI > 0 (LPI, delayed_turn), a newly started phase that serves a crossing begins with
    ped_LPI s of pedestrian and bike head start.

These are the timings environment/single_intersection.py (apply_control_commands) plays in
SUMO for the MPC, so the HAC and the MPC run the same signal program. "Hybrid" is not
supported: the repo's environment cannot start it either.
"""
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass

from .paths import NETWORK_DIR

EXCLUSIVE_CLEARANCE = 20.0   # all-red after the all-walk phase (mpc_agent.py, all_red_clearance)


@dataclass(frozen=True)
class Scenario:
    phasing: str            # "Exclusive" or "Concurrent"
    subsetting: str         # Concurrent sub-setting ("" for Exclusive)
    yellow_time: float
    all_red_time: float
    fdw_time: float         # flashing don't-walk before the yellow (Concurrent)
    lpi_time: float         # pedestrian / bike head start of a new phase (LPI, delayed_turn)
    exclusive_clearance: float

    @classmethod
    def from_paras(cls, paras):
        phasing = paras["ped_phasing"]
        if phasing not in ("Exclusive", "Concurrent"):
            raise ValueError(f"ped_phasing = {phasing!r} in configs/set_parameters.py: the HAC supports "
                             "'Exclusive' and 'Concurrent' (the repo's environment cannot start 'Hybrid' either)")
        return cls(phasing=phasing,
                   subsetting=paras["ped_subsetting"] if phasing == "Concurrent" else "",
                   yellow_time=float(paras["yellow_time"]), all_red_time=float(paras["all_red_time"]),
                   fdw_time=float(paras["ped_FDW"]), lpi_time=float(paras["ped_LPI"]),
                   exclusive_clearance=EXCLUSIVE_CLEARANCE)

    @property
    def name(self):
        """Exclusive, or Concurrent_(<sub-setting>): the suffix of the repo's .sumocfg names."""
        return "Exclusive" if self.phasing == "Exclusive" else f"Concurrent_({self.subsetting})"

    @property
    def n_phases(self):
        """Upper actions: SUMO indices 0..n_phases-1 (8 is the all-walk phase, Exclusive only)."""
        return 9 if self.phasing == "Exclusive" else 8

    @property
    def exclusive_phase(self):
        return 8 if self.phasing == "Exclusive" else None

    def sumocfg(self, program):
        """The repo's .sumocfg for a program: "hrl" (the static my_program the HAC drives),
        "cyclic" (the same file) or "actuated"."""
        kind = "actuated" if program in ("actuated", "actuated_pb") else "multi_scale"
        return os.path.join(NETWORK_DIR, f"single_intersection_{kind}_{self.name}.sumocfg")

    def has_program(self, program):
        return os.path.exists(self.sumocfg(program))

    def config_file(self, program, key):
        """A file named in the .sumocfg (key: net-file, additional-files), as an absolute path."""
        root = ET.parse(self.sumocfg(program)).getroot()
        node = root.find(f".//{key}")
        return os.path.join(NETWORK_DIR, node.get("value"))

    @property
    def net_file(self):
        return self.config_file("hrl", "net-file")

    @property
    def add_file(self):
        return self.config_file("hrl", "additional-files")

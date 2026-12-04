"""CP-R3: electrical power of small servo and wheel actuators from output torque and speed (D-013).

Model per actuator (brushed DC motor + gearbox seen at the output shaft, ideal PWM driver, no regeneration):
    R    = V / I_stall                      winding resistance seen from the rail
    Kt   = tau_stall / (I_stall - I_0)      effective torque constant incl. gear losses (N*m/A)
    Ke   = (V - I_0 R) / w_noload           back-EMF constant at the output (V*s/rad)
    I_m  = |tau| / Kt + I_0 * min(1, |w| / w_eps)     friction current only while turning
    P    = V * I_q + I_m * (I_m R + Ke |w|)          rail power, W (motor voltage capped at V)

Holding a crouch (w = 0) costs I_q V + (tau/Kt)^2 R: copper loss only. Real hobby servos also dither around the
set point, so bench holding power is likely higher; CP-R8 refits from CP-4 data with the same interface.
Evidence label of outputs: Simulated (datasheet electrical model, Assumption).
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PARAMS = ROOT / "sim" / "elec_params_datasheet.json"
W_EPS = 0.05  # rad/s: below this the actuator counts as stationary


@dataclass(frozen=True)
class Actuator:
    rail_v: float
    stall_torque_nm: float
    stall_current_a: float
    no_load_speed_rad_s: float
    no_load_current_a: float
    quiescent_current_a: float = 0.0

    @property
    def r_ohm(self) -> float:
        return self.rail_v / self.stall_current_a

    @property
    def kt(self) -> float:
        return self.stall_torque_nm / (self.stall_current_a - self.no_load_current_a)

    @property
    def ke(self) -> float:
        return (self.rail_v - self.no_load_current_a * self.r_ohm) / self.no_load_speed_rad_s

    def current(self, tau: float, w: float) -> float:
        """Motor current (A) needed for output torque tau (N*m) at speed w (rad/s)."""
        return abs(tau) / self.kt + self.no_load_current_a * min(1.0, abs(w) / W_EPS)

    def power(self, tau: float, w: float) -> float:
        """Rail power (W). Motor voltage is capped at the rail voltage (the sim torque limit keeps it feasible)."""
        i = self.current(tau, w)
        v_m = min(self.rail_v, i * self.r_ohm + self.ke * abs(w))
        return self.rail_v * self.quiescent_current_a + i * v_m


def _clean(d: dict) -> dict:
    return {k: v for k, v in d.items() if not k.startswith("_")}


def load(path: Path | str = DEFAULT_PARAMS) -> tuple[Actuator, Actuator, str]:
    """Returns (servo, wheel motor, evidence label)."""
    p = json.loads(Path(path).read_text(encoding="utf-8"))
    return Actuator(**_clean(p["servo_MG946R"])), Actuator(**_clean(p["motor_N20_85rpm"])), p["evidence_label"]


if __name__ == "__main__":
    servo, wheel, label = load()
    print(f"[{label}] servo R={servo.r_ohm:.2f} ohm Kt={servo.kt:.3f} Ke={servo.ke:.3f}; "
          f"wheel R={wheel.r_ohm:.2f} ohm Kt={wheel.kt:.3f} Ke={wheel.ke:.3f}")
    for tau in (0.0, 0.1, 0.2, 0.4):
        print(f"servo hold {tau:.1f} N*m -> {servo.power(tau, 0.0):.3f} W")

"""CP-R3: datasheet electrical model sanity checks (D-013)."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
import elec_model as em  # noqa: E402

SERVO, WHEEL, LABEL = em.load()


def test_label_is_assumption():
    assert LABEL == "Assumption"


@pytest.mark.parametrize("act", [SERVO, WHEEL])
def test_stall_draws_stall_current_and_full_rail_power(act):
    assert act.current(act.stall_torque_nm, 0.0) == pytest.approx(act.stall_current_a - act.no_load_current_a)
    p = act.power(act.stall_torque_nm, 0.0) - act.rail_v * act.quiescent_current_a
    i = act.stall_current_a - act.no_load_current_a
    assert p == pytest.approx(i * i * act.r_ohm)
    assert p <= act.rail_v * act.stall_current_a


@pytest.mark.parametrize("act", [SERVO, WHEEL])
def test_no_load_uses_rail_voltage_at_no_load_speed(act):
    p = act.power(0.0, act.no_load_speed_rad_s) - act.rail_v * act.quiescent_current_a
    assert p == pytest.approx(act.no_load_current_a * act.rail_v, rel=1e-6)


def test_idle_servo_costs_only_quiescent():
    assert SERVO.power(0.0, 0.0) == pytest.approx(SERVO.rail_v * SERVO.quiescent_current_a)


def test_holding_power_rises_with_torque_squared():
    p1 = SERVO.power(0.2, 0.0) - SERVO.power(0.0, 0.0)
    p2 = SERVO.power(0.4, 0.0) - SERVO.power(0.0, 0.0)
    assert p2 == pytest.approx(4 * p1)


def test_power_symmetric_in_sign_and_monotonic():
    assert SERVO.power(-0.3, -1.0) == pytest.approx(SERVO.power(0.3, 1.0))
    assert WHEEL.power(0.1, 5.0) > WHEEL.power(0.05, 5.0)
    assert WHEEL.power(0.1, 5.0) > WHEEL.power(0.1, 2.0)

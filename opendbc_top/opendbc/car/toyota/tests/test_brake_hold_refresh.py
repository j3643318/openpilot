"""自動煞停維持的定期放開: 用假的煞車電腦測試 (10 秒沒看到放開就鬆掉煞車)"""
import random

import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.can import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.toyota.brake_hold_refresh import CUT, PERIOD, BrakeHoldRefresh
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, ToyotaFlags

HOLD, DIP = 2720.0, 2280.0
LIMIT = 10.0


def hold(secs, miss=lambda i: False, force=True, lights=lambda t: True):
  """回傳 (最久多久沒看到放開, 放開的訊息數)。miss(i): 煞車電腦漏收第 i 個訊息"""
  r = BrakeHoldRefresh()
  last = gap = 0.0
  dip = -1.0
  cuts = 0
  for i in range(int(secs * 50)):
    t = i * 0.02
    f = DIP if dip <= t < dip + 0.12 else HOLD
    pressed = r.update(f if force else None, f if force else float('inf'), lights(t))
    cuts += not pressed
    gap = max(gap, t - last)
    if not pressed and not miss(i):
      last, dip = t, t + 0.06
  return gap, cuts


@pytest.mark.parametrize("force", [True, False])
def test_releases_every_five_seconds(force):
  gap, cuts = hold(300, force=force)
  assert 4.5 < gap < 5.2
  assert cuts == pytest.approx(300 / 5.04 * CUT * (1 if force else 1.8), abs=8)


@pytest.mark.parametrize("force", [True, False])
@pytest.mark.parametrize("p", [0.02, 0.05, 0.1])
def test_lost_messages(p, force):
  rng = random.Random(3)
  for _ in range(60):
    assert hold(180, miss=lambda i: rng.random() < p, force=force)[0] < LIMIT


def test_missed_release_is_repeated_quickly():
  seen = []
  gap, _ = hold(30, miss=lambda i: 240 < i < 265 and (seen.append(i) or True))
  assert seen and gap < 6.0


def test_brakes_that_never_answer_do_not_flutter():
  """力道一直不變的車: 最多連續重送 5 次，就回到 5 秒一次"""
  r = BrakeHoldRefresh()
  cuts = sum(not r.update(HOLD, HOLD, True) for _ in range(50 * 120))
  assert cuts < 120 * 50 * 0.03


def test_ecu_that_let_go_is_caught():
  r = BrakeHoldRefresh()
  first = next(i for i in range(2000) if not r.update(HOLD, HOLD, i < 100))
  assert first == 100 and r.update(HOLD, HOLD, False) is False and r.update(HOLD, HOLD, False) is True


def test_starts_over_for_every_hold():
  r = BrakeHoldRefresh()
  for _ in range(PERIOD - 5):
    r.update(HOLD, HOLD, True)
  r.reset()
  assert all(r.update(HOLD, HOLD, True) for _ in range(PERIOD - 1)) and not r.update(HOLD, HOLD, True)


@pytest.mark.parametrize("send_force", [True, False])
def test_in_the_car(send_force):
  """整個 Toyota 介面: 停住 1 秒後開始保持，之後按時放開；沒有 BRAKE 訊息也不會算 CAN 錯誤"""
  CP = CarInterface.get_params(CAR.TOYOTA_PRIUS_TSS2, gen_empty_fingerprint(), [], True, False, 0, False)
  CP.flags |= ToyotaFlags.AUTO_BRAKE_HOLD.value | ToyotaFlags.HYBRID.value
  CP.openpilotLongitudinalControl = True
  CI = CarInterface(CP)
  packer = CANPacker("toyota_nodsu_pt_generated")
  gear = CI.CS.shifter_values
  drive = next(k for k, v in gear.items() if v == "D")
  CC = structs.CarControl()
  released, held = [], []
  for i in range(3000):
    t = 1.0 + i * 0.01
    v = 20.0 if i < 200 else 0.0
    msgs = [("WHEEL_SPEEDS", dict.fromkeys(("WHEEL_SPEED_FR", "WHEEL_SPEED_FL", "WHEEL_SPEED_RR", "WHEEL_SPEED_RL"), v)), ("PCM_CRUISE_2", {"MAIN_ON": 1}),
            ("PCM_CRUISE", {"GAS_RELEASED": 1}), ("GEAR_PACKET_HYBRID", {"GEAR": drive}), ("ESP_CONTROL", {"BRAKE_LIGHTS_ACC": 1})]
    if send_force:
      msgs.append(("BRAKE", {"BRAKE_FORCE": HOLD}))
    CS = CI.update([(int(t * 1e9), [CanData(*packer.make_can_msg(n, 0, d)) for n, d in msgs])])
    _, sends = CI.apply(CC.as_reader() if hasattr(CC, "as_reader") else CC, int(t * 1e9))
    for addr, dat, _bus in sends:
      if addr == 0x344 and CS.brakeholdGovernor:
        (held if dat[4] & 1 else released).append(t)
  assert (CI.CS.brake_force == HOLD) if send_force else CI.CS.brake_force is None
  assert held and held[0] == pytest.approx(4.0, abs=0.1)
  assert released and released[0] - held[0] == pytest.approx(5.04, abs=0.1)
  brake = CI.can_parsers["pt"].message_states[0xA6]
  assert brake.ignore_alive and brake.valid(int(100e9), False)

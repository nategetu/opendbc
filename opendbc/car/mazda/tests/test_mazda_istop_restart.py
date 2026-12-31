"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The i-stop restart under the radar race: with the engine off the body ignores RESUME_UNLATCHING, so
RES restarts the engine before openpilot's own hold is released (longitudinal.IStopRestart).
"""
import pytest

from opendbc.car import DT_CTRL
from opendbc.car.mazda.longitudinal import ENGINE_RUNNING_FRAMES, ISTOP_PRESS_FRAMES, RELEASE_DEBOUNCE_FRAMES, EngineRunning
from opendbc.car.mazda.tests.conftest import (CRZ_BTNS, CRZ_INFO, LongCtrlState, car_control, car_control_sp, frame, frames,
                                              parse_frame, step_long)

STOPPED = dict(standstill=True, cruise_engaged=True)
GO = 0.1  # m/s2, the gentle plan of a launch behind a lead that has just moved


def seconds(t):
  return int(t / DT_CTRL)


def run(cc, cs, t, **kwargs):
  sent = []
  for _ in range(seconds(t)):
    sent.extend(step_long(cc, cs, **STOPPED, **kwargs))
  return sent


def hold(cc, cs, t, **kwargs):
  return run(cc, cs, t, **dict(dict(accel=-1.0, long_state=LongCtrlState.stopping), **kwargs))


def istop(cc, cs):
  """openpilot's own stop, latched by the body, and then the engine goes off."""
  hold(cc, cs, 3.0)
  hold(cc, cs, 1.0, body_hold=True)
  sent = hold(cc, cs, 1.0, body_hold=True, engine_running=False)
  assert not frames(sent, CRZ_BTNS)


def bits(sent, name):
  return [int(parse_frame(CRZ_INFO, dat)[name]) for dat in frames(sent, CRZ_INFO)]


def test_res_restarts_the_engine_and_then_the_hold_is_released(cc, cs):
  """Two stops of a 2025 CX-5 on 2026-12-30: the engine ran 0.4 s after the first RES, the body held throughout."""
  istop(cc, cs)
  waiting = run(cc, cs, RELEASE_DEBOUNCE_FRAMES * DT_CTRL - DT_CTRL, accel=GO, body_hold=True, engine_running=False)
  assert not frames(waiting, CRZ_BTNS)
  pressing = run(cc, cs, 0.5, accel=GO, body_hold=True, engine_running=False)
  presses = frames(pressing, CRZ_BTNS)
  assert 9 <= len(presses) <= 11  # 20 Hz
  assert all(parse_frame(CRZ_BTNS, dat)["RES"] == 1 for dat in presses)
  assert not any(bits(waiting + pressing, "RESUME_UNLATCHING"))  # not spent on a body that ignores it

  released = run(cc, cs, 1.0, accel=GO, body_hold=True)
  assert not frames(released, CRZ_BTNS)
  assert 8 <= sum(bits(released, "RESUME_UNLATCHING")) <= 10


def test_a_running_engine_is_never_sent_res(cc, cs):
  hold(cc, cs, 3.0)
  hold(cc, cs, 1.0, body_hold=True)
  sent = run(cc, cs, 1.0, accel=GO, body_hold=True)
  assert not frames(sent, CRZ_BTNS)
  assert any(bits(sent, "RESUME_UNLATCHING"))


def test_an_engine_that_does_not_start_keeps_the_hold(cc, cs):
  istop(cc, cs)
  sent = run(cc, cs, 6.0, accel=GO, body_hold=True, engine_running=False)
  assert len(frames(sent, CRZ_BTNS)) <= ISTOP_PRESS_FRAMES // 5 + 1
  assert not any(bits(sent, "RESUME_UNLATCHING"))
  # one more try once the plan has stopped and asked again
  hold(cc, cs, 0.5, body_hold=True, engine_running=False)
  assert frames(run(cc, cs, 0.5, accel=GO, body_hold=True, engine_running=False), CRZ_BTNS)


def test_a_plan_that_stops_again_ends_the_press(cc, cs):
  istop(cc, cs)
  assert frames(run(cc, cs, 0.4, accel=GO, body_hold=True, engine_running=False), CRZ_BTNS)
  sent = hold(cc, cs, 1.0, body_hold=True, engine_running=False)
  # and the engine it had already started does not release the brakes
  sent += hold(cc, cs, 1.0, body_hold=True)
  assert not frames(sent, CRZ_BTNS) and not any(bits(sent, "RESUME_UNLATCHING"))


def test_a_body_that_lets_go_on_res_gets_the_stop_back(cc, cs):
  istop(cc, cs)
  run(cc, cs, 0.4, accel=GO, body_hold=True, engine_running=False)
  sent = run(cc, cs, 0.4, accel=GO, engine_running=False)
  assert all(bits(sent, "STOPPING")[1:]) and not any(bits(sent, "RESUME_UNLATCHING"))


@pytest.mark.parametrize("kwargs", [
  dict(gas=True), dict(radar_hold=True), dict(long_active=False, enabled=False, long_state=LongCtrlState.off),
], ids=["gas", "radar_hold", "disengaged"])
def test_not_openpilots_to_restart(cc, cs, kwargs):
  istop(cc, cs)
  assert not frames(run(cc, cs, 1.0, **dict(dict(accel=GO, body_hold=True, engine_running=False), **kwargs)), CRZ_BTNS)


def test_res_waits_for_another_button_frame(cc, cs):
  istop(cc, cs)
  run(cc, cs, 0.4, accel=GO, body_hold=True, engine_running=False)
  assert cc.istop_restart.pressing
  for busy in (True, False):
    sent = []
    for _ in range(10):
      sent += cc.update_longitudinal(car_control(accel=GO), car_control_sp(), cs, crz_btns_busy=busy)
      cc.frame += 1
    assert (frame(sent, CRZ_BTNS) is None) == busy


def test_only_under_the_radar_race(cc, stock_cc, teardown_cc):
  assert cc.istop_restart is not None
  assert stock_cc.istop_restart is None and teardown_cc.istop_restart is None


def test_engine_running_is_debounced():
  engine = EngineRunning()
  assert not any(engine.update(700.) for _ in range(ENGINE_RUNNING_FRAMES - 1))
  assert engine.update(700.)
  assert all(engine.update(0.) for _ in range(ENGINE_RUNNING_FRAMES - 1))
  assert not engine.update(0.)

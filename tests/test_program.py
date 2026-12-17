"""Tests for the teach-in programming backend (robotrol.program)."""
import pytest

from robotrol.config.constants import AXES
from robotrol.program import RobotProgram, Step, TeachPoint, compile_program

LIMITS = {ax: (-90.0, 90.0) for ax in AXES}


def _pt(name, **joints):
    return TeachPoint(name=name, joints={ax: joints.get(ax, 0.0) for ax in AXES})


def _prog():
    prog = RobotProgram()
    prog.default_feed = 2000.0
    prog.add_point(_pt("home"))
    prog.add_point(_pt("pick", X=10.0, Y=-20.0, Z=30.0))
    return prog


def test_move_and_feed():
    prog = _prog()
    prog.sequences["main"] = [
        Step("move", {"point": "pick", "speed_pct": 50}),
        Step("move", {"point": "home", "mode": "G0"}),
    ]
    res = compile_program(prog, LIMITS)
    assert res.ok, res.errors
    assert res.lines[0] == "G90"
    assert res.lines[1] == "G1 X10.000 Y-20.000 Z30.000 A0.000 B0.000 C0.000 F1000"
    assert res.lines[2].startswith("G0 X0.000") and "F" not in res.lines[2]


def test_offset_applied():
    prog = _prog()
    prog.sequences["main"] = [Step("move", {"point": "pick", "offset": {"Z": -5}})]
    res = compile_program(prog, LIMITS)
    assert "Z25.000" in res.lines[1]


def test_limits_block_compile():
    prog = _prog()
    prog.add_point(_pt("far", X=120.0))
    prog.sequences["main"] = [Step("move", {"point": "far"})]
    res = compile_program(prog, LIMITS)
    assert not res.ok
    assert "outside limits" in res.errors[0]
    # offset pushing a valid point out of range is caught as well
    prog.sequences["main"] = [Step("move", {"point": "pick", "offset": {"X": 85}})]
    assert not compile_program(prog, LIMITS).ok


def test_unknown_point():
    prog = _prog()
    prog.sequences["main"] = [Step("move", {"point": "nope"})]
    assert not compile_program(prog, LIMITS).ok


def test_call_repeat_and_origins():
    prog = _prog()
    prog.add_sequence("cycle")
    prog.sequences["cycle"] = [
        Step("move", {"point": "pick"}),
        Step("gripper", {"value": 1000}),
        Step("move", {"point": "home"}),
    ]
    prog.sequences["main"] = [
        Step("comment", {"text": "start"}),
        Step("call", {"sequence": "cycle", "repeat": 3}),
        Step("sync"),
    ]
    res = compile_program(prog, LIMITS)
    assert res.ok
    assert len(res.lines) == 1 + 9 + 1
    assert res.lines.count("M3 S1000") == 3
    assert res.lines[-1] == "G4 P0"
    assert all(o == ("main", 1) for o in res.origins[1:10])
    assert res.origins[-1] == ("main", 2)


def test_recursion_detected():
    prog = _prog()
    prog.add_sequence("a")
    prog.add_sequence("b")
    prog.sequences["a"] = [Step("call", {"sequence": "b"})]
    prog.sequences["b"] = [Step("call", {"sequence": "a"})]
    prog.sequences["main"] = [Step("call", {"sequence": "a"})]
    res = compile_program(prog, LIMITS)
    assert not res.ok and "recursive" in res.errors[0]


def test_disabled_and_start_and_single_step():
    prog = _prog()
    prog.sequences["main"] = [
        Step("wait", {"seconds": 0.5}),
        Step("gripper", {"value": 200}, enabled=False),
        Step("move", {"point": "pick"}),
    ]
    assert compile_program(prog, LIMITS).lines == [
        "G90", "G4 P0.500", compile_program(prog, LIMITS).lines[2]]
    assert compile_program(prog, LIMITS, start_index=2).lines[1].startswith("G1")
    single = compile_program(prog, LIMITS, only_index=0)
    assert single.lines == ["G90", "G4 P0.500"]


def test_homing_and_g92_forbidden():
    prog = _prog()
    for code in ("$H", "G92 X0", "$HX"):
        prog.sequences["main"] = [Step("gcode", {"code": code})]
        assert not compile_program(prog, LIMITS).ok
    prog.sequences["main"] = [Step("gcode", {"code": "; c\nM5\n\nG4 P1"})]
    assert compile_program(prog, LIMITS).lines == ["G90", "M5", "G4 P1"]


def test_gripper_clamped():
    prog = _prog()
    prog.sequences["main"] = [Step("gripper", {"value": 5000})]
    assert compile_program(prog, LIMITS).lines[1] == "M3 S1000"


def test_rename_updates_references():
    prog = _prog()
    prog.add_sequence("sub")
    prog.sequences["main"] = [Step("move", {"point": "pick"}),
                              Step("call", {"sequence": "sub"})]
    assert prog.rename_point("pick", "grab") == 1
    assert prog.sequences["main"][0].params["point"] == "grab"
    prog.rename_sequence("sub", "routine")
    assert prog.sequences["main"][1].params["sequence"] == "routine"
    with pytest.raises(ValueError):
        prog.rename_point("grab", "home")
    with pytest.raises(ValueError):
        prog.delete_sequence("main")


def test_roundtrip(tmp_path):
    prog = _prog()
    prog.add_sequence("cycle")
    prog.sequences["main"] = [Step("call", {"sequence": "cycle", "repeat": 2})]
    prog.sequences["cycle"] = [Step("move", {"point": "pick", "speed_pct": 30})]
    path = tmp_path / "p.rprog.json"
    prog.save(str(path))
    loaded = RobotProgram.load(str(path))
    assert loaded.to_dict() == prog.to_dict()
    assert compile_program(loaded, LIMITS).lines == compile_program(prog, LIMITS).lines


def test_unknown_step_kind():
    with pytest.raises(ValueError):
        Step("teleport")

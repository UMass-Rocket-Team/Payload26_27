from pathlib import Path
from typing import cast

import pytest

from rover_control.inputs import KeyboardInput, MotionCommand, ScriptedInput, TimedCommand


def test_keyboard_combinations_release_opposites_focus() -> None:
    keys = KeyboardInput((-.3, .3), (-.75, .75))
    keys.key("w", True)
    keys.key("d", True)
    assert keys.target() == MotionCommand(.3, -.75)
    keys.key("s", True)
    keys.key("a", True)
    assert keys.target() == MotionCommand()
    keys.key("w", False)
    keys.key("d", False)
    assert keys.target() == MotionCommand(-.3, .75)
    keys.clear()
    assert keys.target() == MotionCommand()


def test_script_progression_delay_and_final_zero() -> None:
    script = ScriptedInput([TimedCommand(MotionCommand(.3, 0), 1),
                            TimedCommand(MotionCommand(-.3, .75), 2)])
    assert script.target(10) == MotionCommand(.3, 0)
    assert script.target(11) == MotionCommand(-.3, .75)
    assert script.target(13) == MotionCommand()
    assert script.target(100) == MotionCommand()
    with pytest.raises(ValueError):
        script.target(99)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), True, "1"])
def test_invalid_script(value: object) -> None:
    with pytest.raises(ValueError):
        ScriptedInput([TimedCommand(MotionCommand(cast(float, value), 0), 1)])


@pytest.mark.parametrize("duration", [0, -1, float("nan")])
def test_invalid_duration(duration: float) -> None:
    with pytest.raises(ValueError):
        ScriptedInput([TimedCommand(MotionCommand(), duration)])


def test_script_file(tmp_path: Path) -> None:
    path = tmp_path / "script.yaml"
    path.write_text("steps:\n  - {linear_mps: 0.3, angular_radps: 0.0, duration_sec: 1.0}\n")
    assert ScriptedInput.from_file(path).target(0).linear_mps == .3
    path.write_text("steps:\n  - {linear_mps: 0.3, duration_sec: 1.0}\n")
    with pytest.raises(ValueError):
        ScriptedInput.from_file(path)


def test_shipped_configuration() -> None:
    import yaml
    root = Path(__file__).resolve().parents[2]
    config = yaml.safe_load((root / "config/rover_control/cnc.yaml").read_text())
    assert config["command_source"]["ros__parameters"]["publish_rate_hz"] == 20.0
    assert config["command_gateway"]["ros__parameters"]["source_timeout_sec"] == .25
    assert ScriptedInput.from_file(root / "config/rover_control/example_script.yaml").target(0) == MotionCommand()


def test_pygame_events_release_focus_and_close(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("SDL_VIDEODRIVER", "dummy")
    import pygame
    from rover_control.keyboard_window import KeyboardWindow
    from collections import defaultdict
    keys = KeyboardInput((-.3, .3), (-.75, .75))
    window = KeyboardWindow(keys)
    pressed: defaultdict[int, bool] = defaultdict(bool)
    monkeypatch.setattr(pygame.key, "get_focused", lambda: True)
    monkeypatch.setattr(pygame.key, "get_pressed", lambda: pressed)
    try:
        pygame.event.post(pygame.event.Event(pygame.WINDOWFOCUSGAINED))
        for code in (pygame.K_w, pygame.K_d):
            pressed[code] = True
            pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=code))
        assert window.target() == MotionCommand(.3, -.75)
        pressed[pygame.K_w] = False
        pygame.event.post(pygame.event.Event(pygame.KEYUP, key=pygame.K_w))
        assert window.target() == MotionCommand(0, -.75)
        pygame.event.post(pygame.event.Event(pygame.WINDOWFOCUSLOST))
        assert window.target() == MotionCommand()
        pygame.event.post(pygame.event.Event(pygame.WINDOWFOCUSGAINED))
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=pygame.K_d, repeat=True))
        assert window.target() == MotionCommand()
        pygame.event.post(pygame.event.Event(pygame.QUIT))
        assert window.target() == MotionCommand()
        assert window.closed
    finally:
        window.close()

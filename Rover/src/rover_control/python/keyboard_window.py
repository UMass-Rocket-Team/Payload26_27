"""Pygame is imported only for keyboard mode; scripted mode is headless."""

from .inputs import KeyboardInput, MotionCommand


# Handles window/key events; KeyboardInput owns the mapping from keys to speeds.
class KeyboardWindow:
    def __init__(self, strategy: KeyboardInput) -> None:
        import pygame
        self.pg = pygame
        self.strategy = strategy
        pygame.display.init()
        pygame.font.init()
        self.screen = pygame.display.set_mode((560, 170))
        pygame.display.set_caption("Rover C&C — hold W/A/S/D")
        self.font = pygame.font.Font(None, 26)
        pygame.key.set_repeat()  # OS key repeat must never create held state.
        self.keys = {pygame.K_w: "w", pygame.K_s: "s", pygame.K_a: "a", pygame.K_d: "d"}
        self.focused = False
        self.closed = False

    def target(self) -> MotionCommand:
        pg = self.pg
        # Drain events collected since the last update. Requiring a new key-down
        # after focus returns prevents an old held key from restarting motion.
        for event in pg.event.get():
            if event.type == pg.QUIT:
                self.closed = True
                self.strategy.clear()
            elif event.type == pg.WINDOWFOCUSLOST:
                self.focused = False
                self.strategy.clear()
            elif event.type == pg.WINDOWFOCUSGAINED:
                self.focused = True
                self.strategy.clear()
            elif event.type in (pg.KEYDOWN, pg.KEYUP) and event.key in self.keys:
                if self.focused and not getattr(event, "repeat", False):
                    self.strategy.key(self.keys[event.key], event.type == pg.KEYDOWN)
        if not pg.key.get_focused() or self.closed:
            self.strategy.clear()
        # Reconcile releases even if an event was lost; never infer a new press.
        pressed = pg.key.get_pressed()
        for code, name in self.keys.items():
            if not pressed[code]:
                self.strategy.key(name, False)
        command = MotionCommand() if self.closed else self.strategy.target()
        # Display the requested speeds; actual output is limited by the gateway.
        self.screen.fill((25, 30, 35))
        lines = ["Hold W/S: forward/reverse; A/D: left/right",
                 "Opposite keys cancel. Focus loss requests stop.",
                 f"Target: {command.linear_mps:+.2f} m/s  {command.angular_radps:+.2f} rad/s"]
        for index, line in enumerate(lines):
            self.screen.blit(self.font.render(line, True, (235, 235, 235)), (15, 20 + index * 42))
        pg.display.flip()
        return command

    def close(self) -> None:
        self.strategy.clear()
        self.pg.quit()

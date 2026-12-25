"""Non-blocking terminal keyboard input with reliable terminal restoration."""

from __future__ import annotations

import os
import select
import sys
import termios
import tty


class Keyboard:
    def __init__(self) -> None:
        self._fd = sys.stdin.fileno()
        self._old = None

    def __enter__(self) -> "Keyboard":
        if not sys.stdin.isatty():
            raise RuntimeError("方向控制需要在交互式终端中运行")
        self._old = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        return self

    def read(self) -> list[str]:
        keys: list[str] = []
        while select.select([sys.stdin], [], [], 0.0)[0]:
            data = os.read(self._fd, 1)
            if not data:
                break
            keys.append(data.decode("utf-8", errors="ignore"))
        return keys

    def __exit__(self, exc_type, exc, traceback) -> None:
        if self._old is not None:
            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)

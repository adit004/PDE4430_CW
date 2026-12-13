"""Read single key presses (including arrow keys) from a terminal without waiting for Enter."""

import os
import select
import sys
import termios
import tty

ESC = '\x1b'
ESC_WAIT = 0.05  # s; the rest of an escape sequence arrives almost at once, a lone Esc does not

# Last character of an arrow-key escape sequence -> key name
ARROWS = {'A': 'up', 'B': 'down', 'C': 'right', 'D': 'left'}


class KeyReader:
    """Context manager that reads single key presses from the terminal.

    Normal keys come back as their character ('w', '1', ' ').
    Arrow keys come back as 'up', 'down', 'left' or 'right'.
    Any other special key (Esc, F1, Home...) comes back as '' so it is ignored.
    """

    def __init__(self, stream=sys.stdin):
        self._fd = stream.fileno()
        self._saved_settings = None

    def __enter__(self):
        """Switch the terminal to cbreak mode, remembering the old settings."""
        if not os.isatty(self._fd):
            raise RuntimeError(
                'teleop_keyboard needs a terminal: start it with `ros2 run` in its own '
                'terminal, not from a launch file')
        self._saved_settings = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        """Put the terminal back exactly as it was."""
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._saved_settings)
        return False  # never hide an exception

    def _read_char(self, timeout):
        """Return one character, or '' if none arrives within timeout seconds."""
        ready, _, _ = select.select([self._fd], [], [], timeout)
        if not ready:
            return ''
        return os.read(self._fd, 1).decode(errors='ignore')

    def _read_escape_sequence(self):
        """Read the rest of a key that started with Esc and return its name (or '').

        Arrow keys send 3 characters, e.g. Up = Esc [ A (or Esc O A). Reading them one
        by one as normal keys would turn Up into 'A' -> 'a' (turn left) by accident.
        """
        second = self._read_char(ESC_WAIT)
        if second not in ('[', 'O'):
            return ''  # a lone Esc (or Alt+key): ignore it
        # The sequence ends with a letter or '~' (e.g. Esc [ 1 ; 5 A for Ctrl+Up)
        for _ in range(8):
            char = self._read_char(ESC_WAIT)
            if not char:
                return ''
            if char.isalpha() or char == '~':
                return ARROWS.get(char, '')
        return ''

    def read_key(self, timeout):
        """Return one key press as a string, or '' if none arrives within timeout seconds."""
        char = self._read_char(timeout)
        if char == ESC:
            return self._read_escape_sequence()
        return char

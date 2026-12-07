"""The GELLO's status in the terminal, rewritten in place.

ros2 launch prints every log line one under the other, so a status logged
every half second scrolls the screen and buries the warnings. On a
terminal the status is a small block (a header and one line per item)
written straight to /dev/tty, not through launch, and redrawn over
itself. The cursor stays on the block's first line, which is left blank,
so a log line that launch prints meanwhile lands there and the next redraw
puts the block back below it: nothing is lost, nothing is garbled. The
node clears the block before it logs something itself.

Without a terminal (tests, output to a file) the status is logged as one
line, and only when it changes.
"""

import os

CLEAR_BELOW = "\r\033[J"   # from the cursor to the end of the screen
DEFAULT_WIDTH = 80
COLORS = {None: "", "green": "\033[32m", "yellow": "\033[33m"}
RESET = "\033[0m"


def block_lines(header, items, color=None, item_color=None):
    """The lines of the block as (text, color): a blank one, the header,
    each item indented."""
    return ([("", None), (header, color)]
            + [(f"  {item}", item_color) for item in items])


def render(lines, width):
    """Escape sequence that draws the block and parks the cursor on top.

    Lines are cut to the terminal's width: a wrapped line would add a row
    the cursor-up count doesn't know about. Colors go around the cut text.
    """
    text = CLEAR_BELOW
    for line, color in lines:
        line = line[:max(width - 1, 1)]
        if color:
            line = COLORS[color] + line + RESET
        text += line + "\n"
    if lines:
        text += f"\033[{len(lines)}A"
    return text


class StatusLine:
    """The calibrator's status block: on /dev/tty when asked, else logged.

    `use_tty` (GELLO_STATUS_TTY=1, set by scripts/start_gello.sh on a
    terminal) opens /dev/tty; when it can't be opened the status is logged
    instead. The node calls `clear` before logging anything else and
    `close` at shutdown, so the terminal is left clean.
    """

    def __init__(self, logger, use_tty):
        self.logger = logger
        self.tty = None
        self.shown = False
        self.last_logged = None

        if use_tty:
            try:
                self.tty = open("/dev/tty", "w")
            except OSError:
                pass  # no terminal: log instead

    def show(self, header, items=(), color=None, item_color=None):
        """Replace the block. Colors ("green", "yellow") only on a terminal.

        Without one, header and items become a single line, logged only
        when it differs from the last one logged.
        """
        if self.tty is None:
            text = header if not items else f"{header} {' | '.join(items)}"
            if text != self.last_logged:
                self.logger.info(text)
                self.last_logged = text
            return

        try:
            width = os.get_terminal_size(self.tty.fileno()).columns
        except OSError:
            width = DEFAULT_WIDTH

        self.tty.write(render(
            block_lines(header, list(items), color, item_color), width))
        self.tty.flush()
        self.shown = True

    def clear(self):
        """Erase the block, so the next log line starts on a clean line."""
        if self.tty is None or not self.shown:
            return

        self.tty.write(CLEAR_BELOW)
        self.tty.flush()
        self.shown = False

    def close(self):
        self.clear()
        if self.tty is not None:
            self.tty.close()
            self.tty = None

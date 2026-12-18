"""Tests of status_line: the block's lines and the escape sequence that redraws it."""

from gello_teleop import status_line


def test_block_starts_blank_and_indents_the_items_under_the_header():
    lines = status_line.block_lines(
        "ENABLED", ["J1 at the limit"], color="green", item_color="yellow")
    assert lines == [
        ("", None), ("ENABLED", "green"), ("  J1 at the limit", "yellow")]


def test_render_draws_the_lines_and_parks_the_cursor_on_top():
    text = status_line.render([("a", None), ("b", None)], 80)
    assert text == "\r\033[J" + "a\n" + "b\n" + "\033[2A"


def test_render_colors_a_line_and_resets_after_it():
    text = status_line.render([("ok", "green")], 80)
    assert "\033[32mok\033[0m\n" in text


def test_render_cuts_lines_to_the_width_so_none_wraps():
    text = status_line.render([("0123456789", "yellow")], 6)
    assert "01234\033[0m\n" in text and "012345" not in text


def test_render_without_lines_only_clears():
    assert status_line.render([], 80) == "\r\033[J"


class Logger:
    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(text)


def test_without_a_terminal_the_status_is_logged_only_when_it_changes():
    logger = Logger()
    status = status_line.StatusLine(logger, use_tty=False)
    status.show("Move the GELLO:", ["J1  3.0 deg  x", "J2  1.5 deg  y"])
    status.show("Move the GELLO:", ["J1  3.0 deg  x", "J2  1.5 deg  y"])
    status.show("GELLO matches the Panda: READY to enable")
    status.clear()
    assert logger.lines == [
        "Move the GELLO: J1  3.0 deg  x | J2  1.5 deg  y",
        "GELLO matches the Panda: READY to enable"]

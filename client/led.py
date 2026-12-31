"""The panel's status rows and outcome lines: their colours and HTML."""

import html

GREEN = "#2fb344"
AMBER = "#f59f00"
RED = "#e03131"
GREY = "#868e96"
BLUE = "#228be6"
"""A state that is neither good nor bad: the mode, the pose graph."""
ORANGE = "#f76707"


def led_row_html(color: str, text_html: str) -> str:
    """One status row: a glowing dot in `color` and `text_html` (already escaped)."""
    return (
        '<div style="display:flex;align-items:center;gap:0.6em;padding:0.1em 0.75em;font-size:0.875em">'
        f'<span style="flex:none;width:0.85em;height:0.85em;border-radius:50%;background:{color};'
        f'box-shadow:0 0 0.4em {color}"></span>'
        f"<span>{text_html}</span>"
        "</div>"
    )


def line_html(text: str, color: str) -> str:
    """One line of `text` in `color`."""
    return f'<div style="font-size:0.85em;color:{color};padding:0 0.5em">{html.escape(text)}</div>'


def outcome_html(text: str, ok: bool | None) -> str:
    """The outcome of a request: green for success, red for a failure, grey while pending (`ok` None)."""
    return line_html(text, {True: GREEN, False: RED, None: GREY}[ok])

"""Open a URL in the desktop browser, fully detached from this terminal.

``webbrowser.open`` can start the browser as a child sharing our terminal: its
warnings land in the operator's console and it may compete for keyboard input.
"""
from __future__ import annotations

import shutil
import subprocess


def open_detached(url: str) -> bool:
    opener = shutil.which("xdg-open")
    if opener is None:
        return False
    try:
        subprocess.Popen([opener, url], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)
        return True
    except OSError:
        return False

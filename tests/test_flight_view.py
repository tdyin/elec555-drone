import re
import socket
import urllib.error
import urllib.request

import pytest

from drone_ranging.hardware.flight_io import BROWSER_KEYS, FlightView, view_page


class StubWorker:
    def latest(self):
        return None


class StubCamera:
    latest_frame = None
    worker = StubWorker()


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def view():
    v = FlightView(StubCamera(), port=free_port())
    v.received = []
    v.key_sink = v.received.append
    url = v.start()
    yield v, url
    v.stop()


def post(url, body, token):
    headers = {} if token is None else {"X-Token": token}
    req = urllib.request.Request(url + "key", data=body.encode(), headers=headers, method="POST")
    try:
        return urllib.request.urlopen(req, timeout=2).status
    except urllib.error.HTTPError as exc:
        return exc.code


def test_browser_keys_forwarded_only_with_session_token(view):
    v, url = view
    assert post(url, " ", v.token) == 204
    assert post(url, "Escape", v.token) == 204
    assert post(url, "t", v.token) == 204
    assert post(url, "t", None) == 403          # no token (e.g. another web page)
    assert post(url, "t", "guess") == 403
    assert post(url, "z", v.token) == 409       # not an operator key
    assert v.received == [" ", "\x1b", "t"]


def test_page_embeds_token_and_renders_without_camera(view):
    v, url = view
    html = urllib.request.urlopen(url, timeout=2).read().decode()
    assert v.token in html
    assert v.render() is not None  # no camera frame yet: still renders a status image


def test_frame_endpoint_serves_latest_jpeg(view):
    v, url = view
    assert urllib.request.urlopen(url + "frame.jpg", timeout=2).status == 204  # nothing rendered yet
    v._jpeg = v.render()
    r = urllib.request.urlopen(url + "frame.jpg", timeout=2)
    assert r.status == 200 and r.read(2) == b"\xff\xd8"


def test_default_port_is_chosen_by_os():
    v = FlightView(StubCamera())
    url = v.start()
    try:
        assert v.port != 0 and url.endswith(f":{v.port}/")
    finally:
        v.stop()


def test_page_script_keys_match_server_keys():
    html = view_page("abc").decode()
    script = re.search(r"<script>(.*)</script>", html, re.S).group(1)
    for key in BROWSER_KEYS:
        assert repr(key) in script or f'"{key}"' in script or f"'{key}'" in script


def test_link_lost_detected_without_cflib_callbacks():
    # cflib can clear cf.link and then fail before calling our callbacks.
    import threading
    from drone_ranging.hardware.flight_io import CrazyflieLink
    link = CrazyflieLink.__new__(CrazyflieLink)
    link._lost, link.lost_messages = threading.Event(), []
    link.cf = type("CF", (), {"link": object()})()
    assert not link.link_lost()
    link.cf.link = None
    assert link.link_lost() and link.lost_messages


class _Stream:
    def __init__(self, frames=(), error=None, delay_s=0.0):
        self._frames, self._error, self._delay = list(frames), error, delay_s

    def frames(self):
        import time
        time.sleep(self._delay)
        yield from self._frames
        if self._error:
            raise self._error

    def close(self):
        pass


def _feed(stream):
    from drone_ranging.hardware.flight_io import CameraFeed
    return CameraFeed(stream, "configs/calibration.aideck-jpeg-qvga.json", "configs/ranging.aideck.json",
                      receive_delay_bound_s=0.31, max_age_s=0.6)


def test_camera_check_fails_fast_on_frozen_stream():
    # Frozen deck: TCP connects but the first read times out.
    import time
    feed = _feed(_Stream(error=TimeoutError("timed out")))
    feed._thread.start()  # receiver only; no ranging needed for the check
    started = time.monotonic()
    assert not feed.wait_first_frame(5.0)
    assert time.monotonic() - started < 1.0 and "TimeoutError" in feed.end_reason


def test_camera_check_times_out_without_frames_and_passes_with_one():
    silent = _feed(_Stream(delay_s=2.0))
    silent._thread.start()
    assert not silent.wait_first_frame(0.3)
    live = _feed(_Stream(frames=["frame"], delay_s=0.1))
    live._thread.start()
    assert live.wait_first_frame(2.0)

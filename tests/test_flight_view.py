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

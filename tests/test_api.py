from unittest.mock import patch

import pytest
from fastapi.testclient import TestClient

from benchmark.app import _host_ip, create_app


class StubRuntime:
    def __init__(self):
        self.available = True
        self.calls = []
        self.closed = False
        self.state = "idle"

    def availability(self):
        return self.available, None if self.available else "ROS 2 Jazzy is unavailable"

    def status(self):
        return {"state": self.state, "streams": []}

    def start(self, *args):
        if self.state == "playing":
            raise RuntimeError("already playing")
        self.calls.append(args)
        self.state = "playing"
        return self.status()

    def stop(self):
        self.state = "stopped"
        return self.status()

    def preview(self, topic):
        return b"jpeg" if topic == "/preview" else None

    def close(self):
        self.closed = True


@pytest.fixture
def service(tmp_path, make_bag):
    make_bag(tmp_path / "test.db3")
    runtime = StubRuntime()
    app = create_app(tmp_path, runtime)
    with TestClient(app) as client:
        yield client, runtime
    assert runtime.closed


def request(**overrides):
    return {"bag_id": "test.db3", "mappings": [{"source": "/camera1/image", "target": "/triorb/camera1/image"}], **overrides}


def test_play_uses_catalog_types_and_options(service):
    client, runtime = service
    result = client.post("/api/play", json=request(rate=0.5, publish_clock=True))
    assert result.status_code == 200
    path, bag_id, mappings, rate, clock, experiment = runtime.calls[0]
    assert path.name == "test.db3"
    assert bag_id == "test.db3"
    assert mappings == [{"source": "/camera1/image", "target": "/triorb/camera1/image", "type": "sensor_msgs/msg/Image"}]
    assert (rate, clock) == (0.5, True)
    assert experiment["mode"] == "raw"
    assert experiment["source_frame_rates"]["/camera1/image"] == 10
    assert experiment["expected_source_frames"]["/camera1/image"] == 2
    assert client.post("/api/play", json=request()).status_code == 409
    assert client.post("/api/stop", json={}).json()["state"] == "stopped"


@pytest.mark.parametrize("target", ["relative", "/", "/9camera", "/camera//image", "/camera image", "/camera:=/other", "/clock"])
def test_rejects_invalid_targets(service, target):
    client, runtime = service
    result = client.post("/api/play", json=request(mappings=[{"source": "/camera1/image", "target": target}]))
    assert result.status_code == 400
    assert not runtime.calls


@pytest.mark.parametrize("body", [
    request(bag_id="../test.db3"),
    request(mappings=[{"source": "/ground_truth/pose", "target": "/camera/image"}]),
    request(mappings=[{"source": "/camera1/image", "target": "/out"}, {"source": "/camera2/image", "target": "/out"}]),
    request(mappings=[]), request(rate=0), request(rate=4.1),
])
def test_rejects_invalid_selection(service, body):
    client, runtime = service
    assert client.post("/api/play", json=body).status_code in (400, 422)
    assert not runtime.calls


@pytest.mark.parametrize("address", ["192.0.2.14", "2001:db8::7"])
def test_host_ip_prefers_the_interface_used_by_the_client(address):
    assert _host_ip((address, 8000)) == address


def test_local_access_uses_the_routed_host_ip():
    with patch("benchmark.app.socket.socket") as socket:
        route = socket.return_value.__enter__.return_value
        route.getsockname.return_value = ("192.0.2.14", 12345)
        assert _host_ip(("127.0.0.1", 8000)) == "192.0.2.14"
        route.connect.side_effect = OSError("Network unreachable")
        assert _host_ip(("::1", 8000)) == "::1"
        assert _host_ip(("0.0.0.0", 8000)) is None


def test_host_ip_in_status_is_independent_of_playback(service):
    client, runtime = service
    with patch("benchmark.app._host_ip", return_value="192.0.2.14"):
        result = client.get("/api/status").json()
    assert result == {**runtime.status(), "host_ip": "192.0.2.14"}
    assert "host_ip" not in runtime.status()


def test_missing_ros_still_allows_listing_and_status(service):
    client, runtime = service
    runtime.available = False
    result = client.get("/api/bags").json()
    assert not result["ros_available"]
    assert len(result["bags"]) == 1
    topics = result["bags"][0]["topics"]
    assert [(topic["name"], topic["camera_number"]) for topic in topics] == [
        ("/camera1/image", 1), ("/camera2/image", 2),
    ]
    assert client.get("/api/status").status_code == 200
    assert client.post("/api/play", json=request()).status_code == 503


def test_preview_http_headers_and_not_found(service):
    client, _ = service
    result = client.get("/api/preview", params={"topic": "/preview"})
    assert result.status_code == 200
    assert result.headers["content-type"] == "image/jpeg"
    assert result.headers["cache-control"] == "no-store"
    assert client.get("/api/preview", params={"topic": "/unknown"}).status_code == 404
    assert client.get("/api/unknown").status_code == 404

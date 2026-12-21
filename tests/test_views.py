import json
import unittest
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from threading import Thread
from unittest.mock import Mock

from camera import STREAMS, Kinect
from kinect import UsbCamera
from server import ViewerHandler


class CameraViews(unittest.TestCase):
    def test_driver_configures_only_one_video_channel(self):
        camera = UsbCamera()
        camera.configure = Mock()
        for name, mode, depth in (
            ("dual", "rgb", True),
            ("ir-depth", "ir", True),
            ("rgb", "rgb", False),
            ("ir", "ir", False),
        ):
            with self.subTest(view=name):
                camera.configure_streams(STREAMS[name])
                camera.configure.assert_called_once_with(mode, depth)
                camera.configure.reset_mock()
        for name in ("rgb-ir", "rgb-depth-ir"):
            with self.assertRaises(ValueError):
                camera.configure_streams(STREAMS[name])
        camera.configure.assert_not_called()

    def test_invalid_selection_preserves_capture(self):
        camera = Kinect()
        previous = camera.view, camera.target.value, camera.revision
        for name in ("rgb-ir", "rgb-depth-ir", "unknown"):
            with self.assertRaises(ValueError):
                camera.select(name)
            self.assertEqual((camera.view, camera.target.value, camera.revision), previous)

    def test_layout_discovery_and_rejection_leave_the_device_alone(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), ViewerHandler)
        self.addCleanup(server.server_close)
        server.authority = f"127.0.0.1:{server.server_port}"
        server.camera = Mock()
        worker = Thread(target=server.serve_forever)
        worker.start()
        self.addCleanup(worker.join)
        self.addCleanup(server.shutdown)
        client = HTTPConnection(server.authority, timeout=5)
        self.addCleanup(client.close)
        client.request("GET", "/api/views")
        response = client.getresponse()
        self.assertEqual(response.status, 200)
        views = json.load(response)
        self.assertEqual(views["dual"], {"feeds": ["rgb", "depth"], "reason": None})
        self.assertEqual(views["ir-depth"], {"feeds": ["ir", "depth"], "reason": None})
        for name, feeds in (
            ("rgb-ir", ["rgb", "ir"]),
            ("rgb-depth-ir", ["rgb", "depth", "ir"]),
        ):
            self.assertEqual(views[name]["feeds"], feeds)
            self.assertTrue(views[name]["reason"])
            for method in ("GET", "POST"):
                client.request(
                    method,
                    f"/api/stream-v2?view={name}",
                    headers={"Origin": f"http://{server.authority}"},
                )
                response = client.getresponse()
                self.assertEqual(response.status, 422)
                self.assertEqual(json.load(response), views[name])
        server.camera.select.assert_not_called()
        server.camera.subscribe.assert_not_called()

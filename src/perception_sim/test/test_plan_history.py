import pytest

pytest.importorskip('rclpy')

from visualization_msgs.msg import Marker

from perception_sim.search_visualization import AdaptiveMarkers


class Publisher:
    def __init__(self):
        self.last = None

    def publish(self, msg):
        self.last = msg


class Node:
    def __init__(self, limit):
        self.limit = limit

    def create_publisher(self, *_):
        return Publisher()

    def declare_parameter(self, *_):
        from types import SimpleNamespace

        return SimpleNamespace(value=self.limit)


def test_display_cap_demotion_and_reset():
    paths = AdaptiveMarkers(Node(2))
    paths.original_path([(0, 0), (2, 0)])
    original = paths.old_path.last
    paths.original_path([(0, 1), (2, 1)])
    assert paths.old_path.last is original
    assert original.type == Marker.LINE_LIST and original.lifetime.sec == 0
    for key in range(1, 5):
        paths.replan(key, [(0, key), (2, key)])
    shown = paths.history_pub.last.markers
    assert [(m.id, m.action) for m in shown] == [(3, Marker.ADD), (2, Marker.ADD), (1, Marker.DELETE)]
    assert shown[0].color.a > shown[1].color.a
    assert len(paths.history) == 3 and paths.latest[0] == 4
    assert paths.updated_path.last.type == Marker.LINE_STRIP
    assert paths.updated_path.last.lifetime.sec == 0
    paths.reset_paths()
    assert paths.old_path.last.action == Marker.DELETEALL
    assert paths.updated_path.last.action == Marker.DELETEALL
    assert paths.history_pub.last.markers[0].action == Marker.DELETEALL
    assert not paths.visible and paths.latest is None


def test_zero_history_cap_keeps_latest_and_archive():
    paths = AdaptiveMarkers(Node(0))
    paths.replan(1, [(0, 0), (1, 0)])
    paths.replan(2, [(0, 1), (1, 1)])
    assert not paths.history_pub.last.markers
    assert paths.history[0][0] == 1 and paths.latest[0] == 2

import numpy as np

from perception_sim.viewpoint_search import Frame, moving_detection


def detection(stamp, position=(1., 2., .2), confidence=.8):
    return Frame(stamp, 'detected', confidence, np.array(position) if position else None)


def test_moving_trigger_requires_distinct_recent_localized_frames():
    first, second = detection(9.7), detection(9.9)
    now, start = 10_000_000_000, 9_500_000_000
    assert moving_detection([first, first], now, start, []) is None
    assert moving_detection([first, detection(9.4)], now, start, []) is None
    assert moving_detection([first, detection(10.1)], now, start, []) is None
    assert moving_detection([first, detection(9.9, None)], now, start, []) is None
    assert moving_detection([first, detection(9.9, (2., 2., .2))], now, start, []) is None
    assert moving_detection([first, detection(9.9, confidence=.2)], now, start, []) is None
    assert moving_detection([first, second], now, start, []) == (first, second)
    assert moving_detection([first, second], now, 9_800_000_000, []) is None
    assert moving_detection([first, second], now, start, [first.position]) is None
    assert moving_detection([first, second], now, start, [np.array([2., 2., .2])]) is not None


def test_weaker_settled_frames_require_sustained_tighter_consensus():
    from perception_sim.viewpoint_search import observation_event, verify_moving_detection

    frames = [detection(stamp, confidence=.32) for stamp in (2., 2.1, 2.2, 2.4)]
    assert observation_event(frames)[0] == 'invalid'
    assert verify_moving_detection(frames[:3])[0] == 'unconfirmed'
    assert verify_moving_detection(frames[:3] + [frames[0]])[0] == 'unconfirmed'
    result, position, stamp, rule = verify_moving_detection(frames)
    assert result == 'confirmed' and stamp == 2.4 and rule == 'sustained'
    assert np.allclose(position, [1., 2., .2])
    assert verify_moving_detection(frames[:3] + [detection(2.4, (1.1, 2., .2), .32)])[0] == 'unconfirmed'

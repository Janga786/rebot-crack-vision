"""tests/test_resilient_camera.py — ResilientCamera against scripted sources and a fake pyrealsense2 whose
cable falls out (no camera, no real sleeping: the clock is fake and sleep() advances it)."""

from __future__ import annotations

import pytest

from crackvision import d405_live as dl
from crackvision import resilient_camera as rcam
from crackvision.resilient_camera import BoundedD405Source, ResilientCamera, d405_opener
from fake_rs import FakeRS
from fake_rs_dropout import UNPLUGGED, Conn, FakeClock, FlakyRS, ScriptedCamera

GONE = dl.D405Error("No RealSense device found.")


def _camera(script, **kwargs):
    """(ResilientCamera, the scripted open_fn, the fake clock, the list of events)."""
    clock = FakeClock()
    events: list[dict] = []
    opener = ScriptedCamera(script, clock=clock, after=kwargs.pop("after", None))
    cam = ResilientCamera(opener, on_event=events.append, sleep=clock.sleep, clock=clock, **kwargs)
    return cam, opener, clock, events


def _kinds(events):
    return [e["event"] for e in events]


# ---- the contract ------------------------------------------------------------------------------------------

def test_frames_continue_and_are_renumbered_across_a_reconnect():
    cam, opener, clock, events = _camera([Conn(frames=3), Conn(frames=None)])
    with cam:
        assert cam.connected and cam.usb_type == "3.2" and cam.session_info["depth_scale_m_per_unit"] == 1e-4
        frames = list(cam.frames(8))
        assert cam.connected
    assert [f.frame_index for f in frames] == list(range(8))                 # numbering continues
    assert [f.extra["connection"] for f in frames] == [1, 1, 1, 2, 2, 2, 2, 2]
    assert [f.extra["source_frame_index"] for f in frames] == [0, 1, 2, 0, 1, 2, 3, 4]
    assert _kinds(events) == ["connected", "dropout", "reconnected"]
    (d,) = cam.dropouts
    assert set(d) == {"t_utc", "error", "reconnected_utc", "down_s"}
    assert d["error"] == "RuntimeError: Frame didn't arrive within 2000"
    assert d["down_s"] == 0.5 and clock.sleeps == [0.5]                       # first backoff step, then back
    assert d["t_utc"] == "2027-01-15T08:00:00.000Z" and d["reconnected_utc"] == "2027-01-15T08:00:00.500Z"
    assert events[1]["frames_before"] == 3 and events[1]["kind"] == "error"
    assert events[2]["down_s"] == 0.5 and events[2]["connection"] == 2 and events[2]["dropout_t_utc"] == d["t_utc"]
    assert opener.sources[0].exited and opener.sources[1].exited               # dropout closed #1, the with closed #2
    assert not cam.connected and cam.closed


def test_absent_camera_at_enter_does_not_raise_and_connects_later():
    cam, opener, clock, events = _camera([GONE, GONE, Conn(frames=None)])
    with cam:
        assert not cam.connected and cam.session_info is None and cam.usb_type is None
        assert cam.last_error == "D405Error: No RealSense device found." and cam.retry_in_s == 0.5
        assert cam.read(timeout_s=0.2) is None and clock.sleeps == [0.2]      # waits no longer than asked
        assert events == []
        assert cam.wait_connected(timeout_s=10.0)
        assert clock.sleeps == pytest.approx([0.2, 0.3, 1.0])                  # 0.5 s, a failed try, 1.0 s
        assert cam.read().frame_index == 0
    assert _kinds(events) == ["connected"]
    assert events[0]["attempts"] == 3 and events[0]["waited_s"] == 1.5 and events[0]["usb_type"] == "3.2"
    assert cam.dropouts == []                                                  # never having been there is no dropout


def test_wait_connected_gives_up_after_its_timeout():
    cam, opener, clock, _ = _camera([], after=GONE)
    with cam:
        assert not cam.wait_connected(timeout_s=3.0)
        assert sum(clock.sleeps) == pytest.approx(3.0)
        assert opener.opens == 3                                            # at 0, 0.5 and 1.5 s; the next is at 3.5


def test_a_disconnect_that_lasts_several_backoff_steps():
    cam, opener, clock, events = _camera([Conn(frames=2), GONE, GONE, GONE, GONE, GONE, GONE, Conn(frames=None)],
                                         attempt_events=True)
    with cam:
        assert [cam.read().frame_index for _ in range(2)] == [0, 1]
        t_drop, nones = None, 0
        while True:
            before = clock()
            frame = cam.read(timeout_s=2.0)
            t_drop = before if t_drop is None else t_drop
            if frame is not None:
                break
            nones += 1
            assert clock() - before <= 2.0 + 1e-9                              # read() honours its timeout
            assert not cam.connected
        assert frame.frame_index == 2 and frame.extra["connection"] == 2
    gaps = [round(b - a, 3) for a, b in zip([t_drop, *opener.open_times[1:]], opener.open_times[1:])]
    assert gaps == [0.5, 1.0, 2.0, 4.0, 8.0, 8.0, 8.0]                         # the last step repeats
    assert nones >= 15 and max(clock.sleeps) <= 2.0
    (d,) = cam.dropouts
    assert d["down_s"] == 31.5
    assert _kinds(events) == ["connected", "dropout", *["connect_failed"] * 6, "reconnected"]
    assert [e["retry_in_s"] for e in events[2:8]] == [1.0, 2.0, 4.0, 8.0, 8.0, 8.0]
    assert events[-1]["attempts"] == 7 and events[-1]["no_frames_s"] == 31.5


def test_any_number_of_dropouts():
    cam, opener, clock, events = _camera([Conn(frames=4)] * 25 + [Conn(frames=None)])
    with cam:
        frames = list(cam.frames(110))
    assert [f.frame_index for f in frames] == list(range(110))
    assert len(cam.dropouts) == 25 and all(d["down_s"] == 0.5 for d in cam.dropouts)
    assert cam.connections == 26 and _kinds(events).count("reconnected") == 25


def test_only_the_four_events_unless_attempts_are_asked_for():
    cam, _, _, events = _camera([Conn(frames=1, usb="2.1"), GONE, Conn(frames=None)])
    with cam:
        list(cam.frames(3))
    assert set(_kinds(events)) <= set(rcam.EVENTS)
    assert _kinds(events) == ["connected", "usb2_warning", "dropout", "reconnected"]
    assert all({"event", "t_utc"} <= set(e) for e in events)


# ---- USB ---------------------------------------------------------------------------------------------------

def test_a_reconnect_that_comes_back_as_usb2_warns_and_is_rechecked():
    cam, _, _, events = _camera([Conn(frames=2, usb="3.2"), Conn(frames=2, usb="2.1"), Conn(frames=None, usb="3.2")])
    with cam:
        assert cam.usb_type == "3.2"
        assert [f.extra["connection"] for f in cam.frames(4)] == [1, 1, 2, 2]
        assert cam.usb_type == "2.1"                                           # read again on the reconnect
        cam.read()
        assert cam.usb_type == "3.2"                                           # and again on the next
    assert _kinds(events) == ["connected", "dropout", "reconnected", "usb2_warning", "dropout", "reconnected"]
    assert events[2]["usb_type"] == "2.1" and events[2]["usb3"] is False and events[2]["previous_usb_type"] == "3.2"
    assert events[3]["usb_type"] == "2.1" and events[3]["streaming"] is True and "USB 3" in events[3]["message"]
    assert events[5]["usb3"] is True and events[5]["previous_usb_type"] == "2.1"


def test_usb2_at_the_first_connection_warns_and_an_unknown_link_does_not():
    cam, _, _, events = _camera([Conn(frames=None, usb="2.1")])
    with cam:
        pass
    assert _kinds(events) == ["connected", "usb2_warning"]
    cam, _, _, events = _camera([Conn(frames=None, usb=None)])               # a source with no USB link (a file)
    with cam:
        assert cam.usb_type is None
    assert _kinds(events) == ["connected"] and events[0]["usb3"] is None


def test_a_camera_that_is_attached_on_usb2_but_refuses_to_stream_is_reported():
    refused = dl.D405Error("the D405 refused 848x480@30")
    refused.usb_type = "2.1"                                                   # what BoundedD405Source attaches
    cam, _, _, events = _camera([Conn(frames=1), refused, refused, Conn(frames=None)])
    with cam:
        frames = list(cam.frames(2))
    assert len(frames) == 2
    warnings = [e for e in events if e["event"] == "usb2_warning"]
    assert len(warnings) == 2 and all(w["streaming"] is False and w["usb_type"] == "2.1" for w in warnings)


# ---- stalls, ends, errors ----------------------------------------------------------------------------------

def test_a_frame_that_takes_longer_than_the_timeout_is_a_dropout_and_the_camera_is_reopened():
    """librealsense can resume by itself after a replug: the long wait is the only sign. The camera is reopened
    so that its USB link is read again; the late frame is not delivered."""
    cam, opener, _, events = _camera([Conn(frames=None, stall_at=3, stall_s=5.0), Conn(frames=None, usb="2.1")],
                                     frame_timeout_s=2.0)
    with cam:
        frames = list(cam.frames(6))
    assert [f.extra["connection"] for f in frames] == [1, 1, 1, 2, 2, 2]
    assert [f.frame_index for f in frames] == list(range(6))
    assert _kinds(events) == ["connected", "dropout", "reconnected", "usb2_warning"]
    assert events[1]["kind"] == "stall" and "no frame for 5.0 s" in events[1]["error"]
    assert opener.sources[0].exited


def test_a_slow_frame_inside_the_timeout_is_just_a_frame():
    cam, _, _, events = _camera([Conn(frames=None, stall_at=2, stall_s=1.5)], frame_timeout_s=2.0)
    with cam:
        assert len(list(cam.frames(5))) == 5
    assert _kinds(events) == ["connected"]


def test_a_finite_source_ends_the_frames_without_a_dropout():
    cam, _, _, events = _camera([Conn(frames=4, error=None)])
    with cam:
        assert [f.frame_index for f in cam.frames()] == [0, 1, 2, 3]
        assert cam.exhausted and not cam.connected and cam.read() is None
    assert cam.dropouts == [] and _kinds(events) == ["connected"]


def test_close_is_idempotent_and_ends_reads():
    cam, opener, clock, _ = _camera([Conn(frames=2, exit_error=True), GONE], after=GONE)
    cam.__enter__()
    assert len(list(cam.frames(2))) == 2
    assert cam.read(timeout_s=1.0) is None                                     # dropped: its __exit__ error is ignored
    (d,) = cam.dropouts
    assert d["reconnected_utc"] is None and d["down_s"] is None                # still down
    cam.close()
    cam.close()
    sleeps = list(clock.sleeps)
    assert cam.read() is None and list(cam.frames(3)) == [] and not cam.wait_connected(5.0)
    assert clock.sleeps == sleeps and cam.dropouts == [d]                      # nothing more happens after close


def test_an_event_callback_that_raises_does_not_stop_the_capture():
    messages: list[str] = []

    def bad_callback(event):
        raise ValueError("boom")
    clock = FakeClock()
    cam = ResilientCamera(ScriptedCamera([Conn(frames=2), Conn(frames=None)], clock=clock), on_event=bad_callback,
                          sleep=clock.sleep, clock=clock, log=messages.append)   # log may be a callable
    with cam:
        assert len(list(cam.frames(5))) == 5
    assert any("on_event(dropout) raised ValueError: boom" in m for m in messages)
    assert any("camera dropout #1" in m for m in messages)


def test_keyboard_interrupt_passes_through_and_reading_resumes():
    class Interrupting:
        session_info = {"device": {"usb_type": "3.2"}}
        calls = 0

        def __enter__(self):
            return self

        def __exit__(self, *exc):
            pass

        def frames(self, n=None):
            from fake_rs_dropout import make_frame
            for i in range(100):
                Interrupting.calls += 1
                if Interrupting.calls == 3:
                    raise KeyboardInterrupt
                yield make_frame(i)

    cam = ResilientCamera(Interrupting)
    with cam:
        assert cam.read().frame_index == 0 and cam.read().frame_index == 1
        with pytest.raises(KeyboardInterrupt):
            cam.read()
        assert cam.connected and cam.dropouts == []
        assert cam.read().frame_index == 2                                     # a fresh generator from the same source


def test_bad_backoff_is_refused():
    with pytest.raises(ValueError):
        ResilientCamera(lambda: None, backoff_s=())


# ---- the real LiveD405Source over a fake pyrealsense2 with a cable -------------------------------------------

def _d405(plan, clock, **kwargs):
    rs = FlakyRS(plan=plan, clock=clock, **kwargs)
    events: list[dict] = []
    cam = ResilientCamera(d405_opener(848, 480, 30, warmup=2, rs=rs), on_event=events.append, sleep=clock.sleep,
                          clock=clock)
    return cam, rs, events


def test_d405_unplug_several_backoff_steps_and_back_as_usb2():
    clock = FakeClock()
    cam, rs, events = _d405([{"frames": 10, "absent_s": 3.0, "usb": "2.1"}], clock)
    with cam:
        assert cam.usb_type == "3.2" and cam.session_info["device"]["serial"] == "123456789012"
        frames = list(cam.frames(20))
        assert cam.usb_type == "2.1"
    # connection 1: 10 framesets = 2 warm-up + 8 frames; then the cable is out for 3 s: tries at 0.5 and 1.5 s
    # find nothing, the one at 3.5 s connects
    assert [f.extra["connection"] for f in frames] == [1] * 8 + [2] * 12
    assert [f.frame_index for f in frames] == list(range(20))
    assert frames[7].color_frame_number == 10 and frames[8].color_frame_number == 3    # the device counter restarts
    assert frames[0].color_rgb.shape == (480, 848, 3) and frames[0].depth_u16[0, 0] == 2000
    (d,) = cam.dropouts
    assert UNPLUGGED in d["error"] and d["down_s"] == 3.5
    assert _kinds(events) == ["connected", "dropout", "reconnected", "usb2_warning"]
    assert events[2]["attempts"] == 3 and events[2]["usb_type"] == "2.1" and events[2]["previous_usb_type"] == "3.2"
    assert rs.pipelines[0].stopped and rs.unplugs == 1 and rs.starts == 2


def test_d405_back_on_usb2_refusing_the_mode_warns_until_the_cable_is_reseated():
    clock = FakeClock()
    cam, rs, events = _d405([{"frames": 6, "absent_s": 0.2, "usb": "2.1"}], clock, refuse_on_usb2=True)
    with cam:
        assert len(list(cam.frames(4))) == 4
        for _ in range(6):
            assert cam.read(timeout_s=2.0) is None                             # attached on USB 2, not streaming
        assert not cam.connected and "refused 848x480@30" in cam.last_error
        warnings = [e for e in events if e["event"] == "usb2_warning"]
        assert warnings and all(w["usb_type"] == "2.1" and w["streaming"] is False for w in warnings)
        rs.device.info["usb_type_descriptor"] = "3.2"                          # the operator reseats the cable
        frame = next(cam.frames(1))
        assert frame.frame_index == 4 and cam.usb_type == "3.2" and cam.connected
    assert _kinds(events)[-1] == "reconnected" and len(cam.dropouts) == 1


def test_d405_absent_at_start():
    clock = FakeClock()
    rs = FlakyRS(clock=clock)
    rs.plugged, rs.back_at = False, clock() + 1.2
    cam = ResilientCamera(d405_opener(848, 480, 30, warmup=0, rs=rs), sleep=clock.sleep, clock=clock)
    with cam:
        assert not cam.connected and "Micro-B" in cam.last_error               # d405_live's hint reaches the operator
        assert cam.read(timeout_s=0.1) is None
        assert cam.wait_connected() and cam.read().frame_index == 0
    assert sum(clock.sleeps) == pytest.approx(1.5)


def test_bounded_source_waits_once_with_the_frame_timeout():
    timeouts: list[int] = []

    class Recording(FakeRS):
        def pipeline(self):
            p = super().pipeline()
            inner = p.wait_for_frames
            p.wait_for_frames = lambda timeout_ms=5000: (timeouts.append(timeout_ms), inner(timeout_ms))[1]
            return p

    rs = Recording(dead_after=6)
    with BoundedD405Source(848, 480, 30, warmup=2, rs=rs, frame_timeout_s=0.7) as cam:
        with pytest.raises(dl.D405Error, match="within 0.7 s"):
            list(cam.frames(10))
    assert timeouts == [5000, 5000, 5000, 700, 700, 700, 700]                  # start(), then one try per frame
    assert rs.pipelines[0].stopped


def test_bounded_source_start_failure_stops_the_pipeline_and_names_the_usb_link():
    rs = FakeRS(dead_after=1)                                                  # dies during the warm-up
    with pytest.raises(dl.D405Error) as failed:
        BoundedD405Source(848, 480, 30, warmup=3, rs=rs).start()
    assert rs.pipelines[0].stopped and failed.value.usb_type == "3.2"
    with pytest.raises(dl.D405Error) as absent:
        BoundedD405Source(848, 480, 30, rs=FakeRS(devices=[])).start()
    assert absent.value.usb_type is None

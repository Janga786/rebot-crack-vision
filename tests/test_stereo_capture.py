"""crackvision.stereo_capture with a fake pyrealsense2: files, session.json, and the settings put back."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from crackvision import stereo_capture as sc


class _Enum:
    def __getattr__(self, name):
        return name


class FakeSensor:
    def __init__(self):
        self.values = {"enable_auto_exposure": 1.0, "exposure": 33000.0, "gain": 16.0, "depth_units": 1e-4}
        self.ranges = {"enable_auto_exposure": (0, 1, 1, 1), "exposure": (1, 165000, 1, 33000), "gain": (16, 248, 1, 16),
                       "depth_units": (1e-6, 1e-2, 1e-6, 1e-4)}
        self.log = []
        self.auto_value = 8000.0

    def supports(self, opt):
        return opt in self.values

    def get_option(self, opt):
        return self.values[opt]

    def set_option(self, opt, v):
        self.log.append((opt, v))
        self.values[opt] = float(v)

    def get_option_range(self, opt):
        lo, hi, step, default = self.ranges[opt]
        return SimpleNamespace(min=lo, max=hi, step=step, default=default)

    def get_depth_scale(self):
        return self.values["depth_units"]

    def current_exposure(self):
        return self.auto_value if self.values["enable_auto_exposure"] else self.values["exposure"]

    def get_stream_profiles(self):
        return [FakeProfile("infrared", 1), FakeProfile("infrared", 2), FakeProfile("depth", 0, "z16")]


class FakeProfile:
    def __init__(self, kind, index, fmt="y8"):
        self.kind, self.index, self.fmt = kind, index, fmt

    def stream_type(self):
        return f"stream.{self.kind}"

    def stream_index(self):
        return self.index

    def format(self):
        return f"format.{self.fmt}"

    def fps(self):
        return 30

    def width(self):
        return 64

    def height(self):
        return 48

    def as_video_stream_profile(self):
        return self

    def get_intrinsics(self):
        return SimpleNamespace(width=64, height=48, fx=430.0, fy=430.0, ppx=32.0, ppy=24.0, model="distortion.brown_conrady",
                               coeffs=[0.0] * 5)

    def get_extrinsics_to(self, other):
        return SimpleNamespace(translation=[-0.018 * (other.index - self.index), 0.0, 0.0])


class FakeFrame:
    def __init__(self, data, exposure):
        self.data, self.exposure = data, exposure

    def __bool__(self):
        return True

    def get_data(self):
        return self.data

    def supports_frame_metadata(self, key):
        return key == "actual_exposure"

    def get_frame_metadata(self, key):
        return self.exposure


class FakeDevice:
    def __init__(self, sensor):
        self.sensor = sensor

    def supports(self, key):
        return True

    def get_info(self, key):
        return {"serial_number": "123", "name": "Fake D405", "firmware_version": "5.17", "usb_type_descriptor": "3.2"}[key]

    def first_depth_sensor(self):
        return self.sensor


class FakeRS:
    def __init__(self, devices=1, fail_at_frame=None, refuse=False):
        self.sensor = FakeSensor()
        self.devices = [FakeDevice(self.sensor)] * devices
        self.stream, self.format, self.option, self.camera_info, self.frame_metadata_value = (_Enum() for _ in range(5))
        self.frames = 0
        self.stopped = False
        self.streams = []
        self.fail_at_frame, self.refuse = fail_at_frame, refuse

    def context(self):
        return SimpleNamespace(query_devices=lambda: self.devices)

    def config(self):
        return SimpleNamespace(enable_device=lambda sn: None, enable_stream=lambda *a: self.streams.append(a))

    def pipeline(self):
        rs = self

        class Pipeline:
            def start(self, config):
                if rs.refuse:
                    raise RuntimeError("Couldn't resolve requests")
                return SimpleNamespace(get_device=lambda: rs.devices[0], get_stream=lambda kind, idx: FakeProfile(kind, idx))

            def stop(self):
                rs.stopped = True

            def wait_for_frames(self, timeout_ms):
                rs.frames += 1
                if rs.fail_at_frame and rs.frames >= rs.fail_at_frame:
                    raise RuntimeError("Frame didn't arrive within 5000")
                e = rs.sensor.current_exposure()
                level = int(min(e / 8000.0 * 60, 255))
                left = np.full((48, 64), level, np.uint8)
                depth = np.full((48, 64), 1000, np.uint16)
                return SimpleNamespace(get_infrared_frame=lambda i: FakeFrame(left + (i - 1), e),
                                       get_depth_frame=lambda: FakeFrame(depth, e))

        return Pipeline()


def test_capture_writes_sets_and_restores_settings(tmp_path):
    rs = FakeRS()
    doc = sc.capture(tmp_path / "cap", rs=rs, width=64, height=48, frames=3, bracket=(4.0, 8.0), warmup=2, settle=2,
                     log=lambda s: None)
    assert [s["name"] for s in doc["sets"]] == ["auto", "exp_x4", "exp_x8"]
    assert [s["exposure_us"] for s in doc["sets"]] == [8000.0, 32000.0, 64000.0]
    assert doc["sets"][1]["exposure_from"] == "frame metadata" and doc["sets"][0]["auto_exposure"] is True
    assert doc["baseline_m"] == pytest.approx(0.018) and doc["depth_scale"] == 1e-4
    assert doc["intrinsics"]["fx"] == 430.0 and doc["schema"] == sc.SCHEMA
    for s in doc["sets"]:
        for kind in ("left", "right", "depth"):
            assert len(list((tmp_path / "cap" / s["name"]).glob(f"{kind}_*.png"))) == 3
    assert json.loads((tmp_path / "cap" / "session.json").read_text())["sets"][2]["factor"] == 8.0
    assert doc["sets"][2]["left_median_grey"] > doc["sets"][0]["left_median_grey"]
    # depth + left + right were asked for, and the camera is as it was found
    assert [a[0] for a in rs.streams] == ["depth", "infrared", "infrared"] and [a[1] for a in rs.streams[1:]] == [1, 2]
    assert rs.sensor.values == {"enable_auto_exposure": 1.0, "exposure": 33000.0, "gain": 16.0, "depth_units": 1e-4}
    assert rs.stopped
    # what the study tool reads
    import cv2
    assert cv2.imread(str(tmp_path / "cap" / "auto" / "depth_000.png"), cv2.IMREAD_UNCHANGED).dtype == np.uint16


def test_exposure_is_clamped_and_depth_unit_is_restored(tmp_path):
    rs = FakeRS()
    rs.sensor.auto_value = 60000.0
    doc = sc.capture(tmp_path / "cap", rs=rs, width=64, height=48, frames=1, bracket=(8.0,), depth_units=1e-5, warmup=1,
                     settle=1, log=lambda s: None)
    assert doc["sets"][1]["exposure_us"] == 165000.0            # the option's maximum, not 480000
    assert doc["depth_scale"] == pytest.approx(1e-5)
    assert rs.sensor.values["depth_units"] == pytest.approx(1e-4) and rs.sensor.values["enable_auto_exposure"] == 1.0


def test_settings_are_restored_when_the_camera_drops_mid_capture(tmp_path):
    rs = FakeRS(fail_at_frame=9)                                # inside the first fixed-exposure set
    with pytest.raises(RuntimeError):
        sc.capture(tmp_path / "cap", rs=rs, width=64, height=48, frames=3, bracket=(4.0,), warmup=2, settle=2, log=lambda s: None)
    assert rs.sensor.values["enable_auto_exposure"] == 1.0 and rs.sensor.values["exposure"] == 33000.0
    assert rs.stopped
    assert not (tmp_path / "cap" / "session.json").exists()


def test_no_camera_and_refused_streams_are_clear_errors(tmp_path, capsys):
    with pytest.raises(sc.StereoCaptureError, match="no RealSense camera"):
        sc.capture(tmp_path / "a", rs=FakeRS(devices=0))
    with pytest.raises(sc.StereoCaptureError, match="--list"):
        sc.capture(tmp_path / "b", rs=FakeRS(refuse=True))
    assert sc.main(["--session", "x"], rs=FakeRS(devices=0)) == 3
    assert "no RealSense camera" in capsys.readouterr().err


def test_list_describes_profiles_and_options(capsys):
    assert sc.main(["--list"], rs=FakeRS()) == 0
    doc = json.loads(capsys.readouterr().out)
    assert {"stream": "infrared", "index": 2, "format": "y8", "width": 64, "height": 48, "fps": 30} in doc["profiles"]
    assert doc["options"]["exposure"]["max"] == 165000 and doc["options"]["depth_units"]["value"] == 1e-4


def test_auto_exposure_is_written_only_when_off_and_restored_once(tmp_path):
    """librealsense #12815: writing enable_auto_exposure=1 while it was already on froze a D405 on FW 5.15.1.
    AE on at the start -> no write before the 'auto' set; the bracket turns it off -> exactly one write back to 1."""
    rs = FakeRS()
    doc = sc.capture(tmp_path / "cap", rs=rs, width=64, height=48, frames=2, bracket=(4.0,), warmup=1, settle=1,
                     log=lambda s: None)
    ae = [v for o, v in rs.sensor.log if o == "enable_auto_exposure"]
    assert ae == [0.0, 1.0], ae
    assert doc["post_restore_frame_ok"] is True and doc["options_after"]["enable_auto_exposure"] == 1.0
    rs2 = FakeRS()                                              # no bracket: AE is never written at all
    sc.capture(tmp_path / "cap2", rs=rs2, width=64, height=48, frames=2, bracket=(), warmup=1, settle=1, log=lambda s: None)
    assert [v for o, v in rs2.sensor.log if o == "enable_auto_exposure"] == []


def test_auto_exposure_off_at_start_is_switched_on_and_put_back_off(tmp_path):
    rs = FakeRS()
    rs.sensor.values["enable_auto_exposure"] = 0.0
    sc.capture(tmp_path / "cap", rs=rs, width=64, height=48, frames=2, bracket=(), warmup=1, settle=1, log=lambda s: None)
    assert [v for o, v in rs.sensor.log if o == "enable_auto_exposure"] == [1.0, 0.0]
    assert rs.sensor.values["enable_auto_exposure"] == 0.0


def test_a_failed_exposure_restore_still_puts_auto_exposure_back(tmp_path):
    """2026-11-12 review: one failed write in the restore left the camera on manual exposure at 8x."""
    rs = FakeRS()
    real_set = rs.sensor.set_option
    state = {"after_bracket": False}

    def flaky(opt, v):
        if opt == "exposure" and state["after_bracket"]:
            raise RuntimeError("set_xu failed: Input/output error")
        real_set(opt, v)
        if opt == "exposure":
            state["after_bracket"] = True             # the bracket's own write went through; the restore will fail
    rs.sensor.set_option = flaky
    doc = sc.capture(tmp_path / "cap", rs=rs, width=64, height=48, frames=2, bracket=(4.0,), warmup=1, settle=1,
                     log=lambda s: None)
    assert rs.sensor.values["enable_auto_exposure"] == 1.0
    assert "exposure" in doc["restore_errors"] and "enable_auto_exposure" not in doc["restore_errors"]


def test_ensure_auto_exposure_switches_it_back_on():
    rs = FakeRS()
    rs.sensor.values["enable_auto_exposure"] = 0.0
    out = sc.ensure_auto_exposure(rs=rs, log=lambda s: None)
    assert out == {"before": 0.0, "after": 1.0} and rs.sensor.values["enable_auto_exposure"] == 1.0
    assert sc.ensure_auto_exposure(rs=rs, log=lambda s: None) == {"before": 1.0, "after": 1.0}

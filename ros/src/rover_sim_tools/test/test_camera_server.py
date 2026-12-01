"""sim_camera_server pipeline: JPEG in, H.264 RTP (payload type 96) out on UDP."""
import socket
import time

import pytest

from rover_sim_tools import sim_camera_server as scs


def test_pipeline_matches_rover_settings():
    d = scs.build_pipeline_description("10.0.0.5", 5001, 20, 512, "zerolatency", 96, 1)
    for part in ("jpegdec", "videoconvert", "video/x-raw,format=NV12", "x264enc tune=zerolatency bitrate=512",
                 "rtph264pay config-interval=1 pt=96", "udpsink host=10.0.0.5 port=5001",
                 "image/jpeg,framerate=20/1"):
        assert part in d


@pytest.mark.skipif(scs.load_gst() is None or scs.missing_elements() or
                    scs.Gst.ElementFactory.find("jpegenc") is None,
                    reason="GStreamer with x264enc/jpegenc not installed")
def test_rtp_packets_arrive():
    Gst = scs.Gst
    # make a real JPEG with GStreamer itself
    gen = Gst.parse_launch("videotestsrc num-buffers=1 ! video/x-raw,width=320,height=240 ! jpegenc "
                           "! appsink name=sink")
    sink = gen.get_by_name("sink")
    gen.set_state(Gst.State.PLAYING)
    sample = sink.emit("pull-sample")
    buf = sample.get_buffer()
    jpeg = buf.extract_dup(0, buf.get_size())
    gen.set_state(Gst.State.NULL)
    assert jpeg[:2] == b"\xff\xd8"

    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(5.0)
    port = rx.getsockname()[1]
    desc = scs.build_pipeline_description("127.0.0.1", port, 20, 512, "zerolatency", 96, 1,
                                          have_h264parse=Gst.ElementFactory.find("h264parse") is not None)

    class _Log:
        def warn(self, *a, **k): pass
        def error(self, *a, **k): pass

    class _Node:
        def get_logger(self): return _Log()

    stream = scs.CameraStream(_Node(), 0, desc)
    try:
        got = None
        deadline = time.time() + 5.0
        while got is None and time.time() < deadline:
            stream.push(jpeg)
            try:
                got = rx.recv(2048)
            except socket.timeout:
                pass
            time.sleep(0.05)
        assert got is not None, "no RTP packet received"
        assert got[0] >> 6 == 2              # RTP version 2
        assert got[1] & 0x7F == 96           # payload type 96, like jetson_server.py
    finally:
        stream.stop()
        rx.close()

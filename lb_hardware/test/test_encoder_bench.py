"""Check telemetry conversion and invalid input without hardware."""
import importlib.util
import json
import math
from pathlib import Path
import struct

import pytest

spec = importlib.util.spec_from_file_location('encoder_bench', Path(__file__).parents[1] / 'scripts/encoder_bench.py')
bench = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bench)


class FakeSocket:
    def __init__(self, payload):
        data = json.dumps(payload).encode()
        self.data = bytearray(b'\x81\x7e' + struct.pack('!H', len(data)) + data)

    def recv(self, size):
        data = bytes(self.data[:size])
        del self.data[:size]
        return data


def test_encoder_state_converts_rotations_and_rpm():
    stream = bench.StatusStream.__new__(bench.StatusStream)
    stream.device_uuid = 'test'
    stream.sock = FakeSocket({'uuid': 'test', 'data': {'status2': {
        'primaryEncoderPosition': 2, 'primaryEncoderVelocity': -60}}})
    position, velocity = stream.read()
    assert position == pytest.approx(4 * math.pi)
    assert velocity == pytest.approx(-2 * math.pi)


def test_invalid_encoder_sample_is_rejected():
    stream = bench.StatusStream.__new__(bench.StatusStream)
    stream.device_uuid = 'test'
    stream.sock = FakeSocket({'uuid': 'test', 'data': {'status2': {
        'primaryEncoderPosition': float('nan'), 'primaryEncoderVelocity': 0}}})
    with pytest.raises(ValueError):
        stream.read()


def test_fast_producer_never_leaves_older_samples_queued():
    samples = bench.LatestSample()
    for index in range(50):
        samples.put((index, 0), index)
        if index % 5 == 4:
            assert samples.take() == ((index, 0), index)
            assert samples.take() is None
    samples.put((99, 0), 99)
    samples.clear()
    assert samples.take() is None


def test_old_sample_is_not_published(monkeypatch):
    now = [1.0]
    monkeypatch.setattr(bench.time, 'monotonic', lambda: now[0])
    samples = bench.LatestSample()
    samples.put((1, 0), 1)
    now[0] += 0.51
    assert samples.take() is None

"""Tests for PPK2_API.get_samples() buffer handling (no hardware needed).

Run with: python -m unittest discover -s tests -v
"""
import os
import random
import struct
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from ppk2_api.ppk2_api import PPK2_API  # noqa: E402


def make_api():
    port = mock.MagicMock()
    port.in_waiting = 0
    port.read.return_value = b""
    port.read_all.return_value = b""
    with mock.patch("serial.Serial", return_value=port):
        api = PPK2_API("/dev/null")
    api.current_vdd = 3300
    return api


def make_raw(count, seed=1):
    rng = random.Random(seed)
    # 14-bit ADC value, range 0..4 in bits 14-16, logic bits 24-31
    return b"".join(
        struct.pack("<I", rng.randrange(16384) | (rng.randrange(5) << 14) | (rng.randrange(256) << 24))
        for _ in range(count)
    )


class GetSamplesTest(unittest.TestCase):
    def setUp(self):
        self.raw = make_raw(2000)
        self.expected = make_api().get_samples(self.raw)

    def feed(self, cuts):
        api = make_api()
        samples, bits = [], []
        start = 0
        for end in list(cuts) + [len(self.raw)]:
            s, b = api.get_samples(self.raw[start:end])
            samples += s
            bits += b
            start = end
        return samples, bits

    def test_whole_buffer(self):
        self.assertEqual(len(self.expected[0]), 2000)
        self.assertEqual(len(self.expected[1]), 2000)

    def test_split_on_sample_boundaries(self):
        self.assertEqual(self.feed([400, 4000]), self.expected)

    def test_split_inside_samples(self):
        self.assertEqual(self.feed([401, 4003, 6006]), self.expected)

    def test_chunk_shorter_than_missing_part_of_sample(self):
        # 1 byte left over, then a 2-byte chunk: together still not a full sample
        self.assertEqual(self.feed([4001, 4003, 4004]), self.expected)

    def test_tiny_chunks(self):
        self.assertEqual(self.feed(range(1, 200)), self.expected)

    def test_empty_chunk(self):
        api = make_api()
        self.assertEqual(api.get_samples(b""), ([], []))
        s1, _ = api.get_samples(self.raw[:6])
        self.assertEqual(api.get_samples(b""), ([], []))
        s2, _ = api.get_samples(self.raw[6:])
        self.assertEqual(s1 + s2, self.expected[0])


if __name__ == "__main__":
    unittest.main()

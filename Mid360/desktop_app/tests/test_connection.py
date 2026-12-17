"""Keep integration-test heartbeats independent of incoming message rate."""

import unittest
from unittest.mock import patch

from integration import Connection


class ConnectionTests(unittest.TestCase):
    def test_observe_limits_heartbeats_during_fast_responses(self):
        connection = object.__new__(Connection)
        connection.telemetry = {}
        sent = []
        clock = [0.0]
        reads = [0]
        connection.send = sent.append

        def read():
            reads[0] += 1
            clock[0] += .01
            return {"type": "heartbeat"}

        connection.read = read
        with patch("integration.time.monotonic", side_effect=lambda: clock[0]):
            connection.observe(2.5)
        self.assertGreater(reads[0], 200)
        self.assertEqual(len(sent), 3)
        self.assertTrue(all(message == {"type": "heartbeat"} for message in sent))


if __name__ == "__main__":
    unittest.main()

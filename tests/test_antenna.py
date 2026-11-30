"""Antenna startup gate and UART extension; no physical serial port required."""
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from cubesat_sim import protocol as w
from cubesat_sim.io import HitlController
from cubesat_sim.protocol_log import format_message


class AntennaTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        clock = patch('cubesat_sim.io.time.monotonic', side_effect=lambda: self.now)
        clock.start(); self.addCleanup(clock.stop)
        self.port = Mock(in_waiting=0)
        self.port.write.side_effect = lambda data: len(data)
        factory = patch('cubesat_sim.io.serial.Serial', return_value=self.port)
        factory.start(); self.addCleanup(factory.stop)
        self.c = HitlController({'port': 'COM12', 'baudrate': 921600, 'timeout_s': .15})
        self.addCleanup(self.c.close)

    def event(self, status=0xf0, switches=0xff):
        return w.encode(w.N, [20100, status, 0, 0, switches])

    def test_unlimited_wait_fragmentation_crc_and_watchdog_after_deployment(self):
        event = self.event()
        bad = bytearray(event); bad[-2] ^= 1
        chunks = iter([b'', b'', self.event(0x70, 0x3f), self.event(0xf4),
                       self.event(switches=0x7f), bytes(bad), b'x'*100+b'\0',
                       event[:4], event[4:]])
        def read(_):
            self.now += 3600
            self.assertIsNone(self.c.stream_started)
            self.port.write.assert_not_called()
            return next(chunks)
        self.port.read.side_effect = read
        self.c.wait_for_antenna_deployment()
        self.assertEqual(self.port.read.call_count, 9)
        self.assertEqual(self.c.rx_frame_errors, 2)
        self.assertIsNone(self.c.stream_started)
        self.c._read_available = Mock(return_value=b'')
        self.c.step(0, 0, .01)
        self.assertEqual(self.c.stream_started, self.now)
        self.now += .16
        self.c._read_available.return_value = event
        with self.assertRaisesRegex(TimeoutError, 'actuator stream timed out'):
            self.c.step(1, .01, .01)

    def test_connection_failure_and_interrupt_are_not_swallowed(self):
        for error in [ConnectionError('gone'), KeyboardInterrupt()]:
            self.c._read = Mock(side_effect=error)
            with self.assertRaises(type(error)):
                self.c.wait_for_antenna_deployment()

    def test_run_waits_before_physics_and_cleans_up_on_cancel(self):
        import io
        from cubesat_sim.__main__ import run
        from cubesat_sim.config import load_config
        from cubesat_sim.physics import Plant
        config = load_config(Path(__file__).resolve().parents[1] / 'config.example.yaml')
        config['simulation'].update(mode='hitl', output_csv=None)
        with patch('cubesat_sim.__main__.HitlController') as factory, \
                patch.object(Plant, 'step') as physics, patch('sys.stderr', io.StringIO()):
            controller = factory.return_value
            controller.wait_for_antenna_deployment.side_effect = KeyboardInterrupt
            with self.assertRaises(KeyboardInterrupt):
                run(config)
            controller.wait_for_antenna_deployment.assert_called_once()
            physics.assert_not_called()
            controller.step.assert_not_called()
            controller.battery.assert_not_called()
            controller.close.assert_called_once()

    def test_extension_vector_and_logging(self):
        self.assertEqual(w.decode(self.event()[:-1]), (w.N, [20100, 0xf0, 0, 0, 0xff]))
        vector = Path(__file__).resolve().parents[2] / 'hitl-platform/tests/antenna-vector.txt'
        if vector.exists():
            self.assertEqual(bytes.fromhex(vector.read_text()), self.event())
        self.assertIn('doors=0xf', format_message(w.N, [20100, 0xf0, 0, 0, 0xff]))

    def test_mixed_status_and_fresh_actuator_frame(self):
        self.c._read_available = Mock(return_value=b'')
        self.c.step(0, 0, .01)
        self.now += .01
        u = w.encode(w.U, [1, 0, 0, 0, 1234, 0, 0, 0, 0, 0,
                           110, self.c.sync_token, 0, 100, 1])
        self.c._read_available.return_value = self.event() + u + self.event()
        _, boom = self.c.step(1, .01, .01)
        self.assertEqual(boom, 1.234)
        self.assertEqual(self.c.last_stream_sequence, 1)


if __name__ == '__main__':
    unittest.main()

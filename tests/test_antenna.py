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
        self.c = HitlController({'port': 'COM12', 'baudrate': 921600, 'timeout_s': .15, 'require_actuator_stream': True})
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

    def test_first_actuator_wait_has_no_deadline_then_watchdog_is_enforced(self):
        calls = 0
        def incoming():
            nonlocal calls
            calls += 1
            # Silent boot, status-only traffic, corrupt and old-session U cannot
            # complete readiness, even after many actuator timeout intervals.
            if calls < 3:
                return b''
            if calls == 3:
                return self.event()
            if calls == 4:
                return b'bad\0'
            token = self.c.sync_token if calls >= 6 else (self.c.sync_token + 1) & 0xffffffff
            return w.encode(w.U, [1, 0, 0, 0, 100, 0, 0, 0, 0, 0,
                                  100, token, 0, 100, 1])
        def sleep(_):
            self.now += 3600
        self.c._read_available = Mock(side_effect=incoming)
        publish = Mock(side_effect=lambda: self.c.battery(0, 4.0, 0))
        with patch('cubesat_sim.io.time.sleep', side_effect=sleep):
            self.c.wait_for_actuator_stream(.01, publish)
        self.assertEqual(calls, 6)
        self.assertEqual(publish.call_count, 6)
        self.assertEqual(self.c.last_stream_sequence, 1)
        self.assertIsNone(self.c.next_sync)
        self.c._read_available = Mock(return_value=self.event())
        self.c.step(0, 0, .01)
        self.now += .16
        with self.assertRaisesRegex(TimeoutError, 'actuator stream timed out'):
            self.c.step(1, .01, .01)

    def test_deployment_requires_algorithm_and_heaters_off(self):
        busy = w.encode(w.N, [1, 0xf1, 0x80, 0, 0xff])
        hot = w.encode(w.N, [2, 0xf0, 0x80, 0, 0xff])
        self.port.read.side_effect = [busy, hot, self.event()]
        self.c.wait_for_antenna_deployment()
        self.assertEqual(self.port.read.call_count, 3)

    def test_run_does_not_advance_physics_while_waiting_for_first_actuator(self):
        import io
        from cubesat_sim.__main__ import run
        from cubesat_sim.config import load_config
        from cubesat_sim.physics import Plant
        config = load_config(Path(__file__).resolve().parents[1] / 'config.example.yaml')
        config['simulation'].update(mode='hitl', output_csv=None)
        with patch('cubesat_sim.__main__.HitlController') as factory, \
                patch.object(Plant, 'step') as physics, patch('sys.stderr', io.StringIO()):
            c = factory.return_value
            c.exchange = "autonomous"
            c.require_actuator_stream = True
            def wait(dt, publish):
                c.wait_for_antenna_deployment.assert_called_once()
                publish()
                c.battery.assert_called_once()
                physics.assert_not_called()
                raise KeyboardInterrupt
            c.wait_for_actuator_stream.side_effect = wait
            with self.assertRaises(KeyboardInterrupt):
                run(config)
            physics.assert_not_called()
            c.step.assert_not_called()
            c.close.assert_called_once()

    def test_run_advances_in_safe_and_holds_partial_extension(self):
        import io
        from cubesat_sim.__main__ import run
        from cubesat_sim.config import load_config
        config = load_config(Path(__file__).resolve().parents[1] / 'config.example.yaml')
        config['simulation'].update(mode='hitl', clock='realtime', output_csv=None,
                                    duration_s=1, step_s=.01, control_period_s=.01)
        config['hitl'].update(startup_delay_s=0, timeout_s=.155)
        self.port.read.side_effect = [w.encode(w.K, [123]), self.event()]
        batteries = []

        def receive(controller):
            # One command at 300 ms, followed by silence for the rest of the run.
            batch = self.port.write.call_args.args[0]
            for packet in batch.split(b'\0'):
                if packet:
                    kind, values = w.decode(packet)
                    if kind == w.B:
                        batteries.append(values[0])
            if len(batteries) == 31:
                token = controller.sync_token
                host = controller.syncs[token][0]
                return w.encode(w.U, [1, 100000, 0, 0, 1000, 0, 0, 0, 0, 0,
                                      300, token, host, host, 1])
            return b''

        log = io.StringIO()
        with patch('cubesat_sim.io.secrets.randbits', return_value=123), \
                patch.object(HitlController, '_read_available', receive), \
                patch('cubesat_sim.__main__.pace', side_effect=lambda start, t, lag: setattr(self, 'now', t)), \
                patch('sys.stderr', log):
            plant = run(config)
        self.assertEqual(batteries, list(range(0, 1000, 10)))
        self.assertAlmostEqual(plant.time_s, 1)
        self.assertAlmostEqual(plant.boom_length, .16 * .05)
        self.assertEqual(plant.power.magnetorquer_power_W, 0)
        self.assertEqual(log.getvalue().count('actuator reports stale'), 1)

    def test_startup_reset_ignores_old_telemetry_and_retries_same_token(self):
        packets = [self.event(), w.encode(w.K, [99]), b'', w.encode(w.K, [123])]
        def read(_):
            self.now += .3
            return packets.pop(0)
        self.port.read.side_effect = read
        with patch('cubesat_sim.io.secrets.randbits', return_value=123):
            self.c.reset_platform()
        requests = [call.args[0] for call in self.port.write.call_args_list]
        self.assertEqual(len(requests), 4)
        self.assertTrue(all(r == b'\0' + w.encode(w.R, [123]) for r in requests))
        self.assertIsNone(self.c.last_stream_rx)
        self.assertEqual(self.c.stream_command[1], 0)

    def test_reset_fails_clearly_with_old_firmware(self):
        def read(_):
            self.now += 1
            return b''
        self.port.read.side_effect = read
        with self.assertRaisesRegex(TimeoutError, 'reset was not acknowledged'):
            self.c.reset_platform()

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
            controller.reset_platform.assert_called_once()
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

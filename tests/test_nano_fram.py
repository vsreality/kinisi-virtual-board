"""Nano 1.0 persistence and bus isolation with the selected production firmware."""
import json
from pathlib import Path
import struct
import unittest

from test_configuration import FIRMWARE, FirmwareBoard, Session
from test_drv8870_sleep import Peer
from kinisi_virtual_board import Schema


class NanoFramTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if Schema(FIRMWARE / "commands.json").version < (2, 27, 0):
            raise unittest.SkipTest("Nano persistence requires firmware protocol 2.27")

    def board(self, revision="0.3.1", **kwargs):
        board = FirmwareBoard(firmware=FIRMWARE, revision=revision, **kwargs)
        self.addCleanup(board.close)
        return board

    def test_both_command_ports_save_and_restore_stopped(self):
        for bus in ("usb", "i2c"):
            with self.subTest(save_over=bus):
                board = self.board()
                self.assertEqual(board.build["build_define"], "MP_V3_1")
                self.assertIn("lib/hardware/hw_temperature.c", board.build["sources"])
                usb = Session(board)
                usb.initialize()
                i2c = Peer(board, "i2c")
                i2c.initialize()
                usb.setup(kind=3, diameter=.125, frequency=25000)
                expected = usb.snapshot()
                self.assertEqual(expected, [3., .125, .48, .31, 4096., 2000., 2000., 2000.,
                                            1., 1., 1., 0., 1., 0., 1., 0., 25000])
                usb.ok("SET_CONTROLLER_FREQUENCY", frequency=100)
                usb.ok("START_PLATFORM_CONTROLLER", kp=10, ki=20, kd=0, integral_limit=100)
                usb.ok("SET_PLATFORM_TARGET_VELOCITY", x=.1)
                board.advance(.05)
                self.assertTrue(any(board.motor_pwm))
                if bus == "usb":
                    usb.ok("SAVE_CONFIGURATION")
                else:
                    i2c.issue("SAVE_CONFIGURATION")
                self.assertGreater(board.fram_transactions[1], 0)
                self.assertEqual(struct.unpack("<d", i2c.issue("GET_CONFIGURATION_FIELD", field=1)), (.125,))
                image = board.fram_image
                self.assertEqual(len(image), 8192)
                board.close()
                boot = self.board(fram_image=image)
                self.assertEqual(boot.motor_pwm, (0.,) * 4)
                self.assertFalse(boot.ready)
                self.assertEqual(boot.fram_transactions[1], 0)
                restored = Session(boot)
                restored.initialize()
                self.assertEqual(restored.snapshot(), expected)
                restored.error("SET_PLATFORM_TARGET_VELOCITY", "CONTROLLER_NOT_INITIALIZED", x=.1)
                restored.error("GET_PLATFORM_ODOMETRY", "ODOMETRY_NOT_INITIALIZED")
                boot.advance(.1)
                self.assertEqual(boot.motor_pwm, (0.,) * 4)
                self.assertEqual(boot.fram_image, image)

    def test_absent_and_interrupted_storage_keep_public_transport_alive(self):
        board = self.board()
        usb = Session(board)
        usb.initialize()
        usb.setup(kind=1, diameter=.14)
        expected = usb.snapshot()
        usb.ok("SAVE_CONFIGURATION")
        good_image = board.fram_image
        missing = self.board(fram_image=good_image, fram_read_failure=True)
        missing.set_fram_fault(read_failure=True, write_after_bytes=0)
        public = Peer(missing, "i2c")
        public.initialize()
        self.assertEqual(struct.unpack("<d", public.issue("GET_CONFIGURATION_FIELD", field=0)), (0.,))
        setup = Session(missing)
        setup.initialize()
        setup.setup(diameter=.16)
        public.issue("SAVE_CONFIGURATION", error="SENSOR_NOT_AVAILABLE")
        self.assertEqual(setup.field(1), .16)
        public.issue("PING")
        self.assertEqual(missing.motor_pwm, (0.,) * 4)
        self.assertEqual(missing.fram_image, good_image)
        self.assertEqual(missing.fram_transactions[1], 0)

        usb.setup(kind=3)
        board.set_fram_fault(write_after_bytes=18)
        usb.error("SAVE_CONFIGURATION", "INTERNAL_ERROR")
        torn = board.fram_image
        self.assertNotEqual(torn, good_image)
        restored = self.board(fram_image=torn)
        session = Session(restored)
        session.initialize()
        self.assertEqual(session.snapshot(), expected)
        self.assertEqual(restored.motor_pwm, (0.,) * 4)
        board.set_fram_fault()
        usb.ok("SAVE_CONFIGURATION")
        recovery = self.board(fram_image=board.fram_image)
        session = Session(recovery)
        session.initialize()
        self.assertEqual(session.snapshot(), usb.snapshot())
        self.assertEqual(recovery.motor_pwm, (0.,) * 4)

    def test_v03_has_no_private_storage(self):
        board = self.board(revision="0.3.0")
        self.assertEqual(board.build["build_define"], "MP_V3")
        for bus in ("usb", "i2c"):
            with self.subTest(bus=bus):
                peer = Peer(board, bus)
                peer.initialize()
                peer.issue("SAVE_CONFIGURATION", error="SENSOR_NOT_AVAILABLE")
                peer.issue("GET_CONFIGURATION_FIELD", field=0, error="SENSOR_NOT_AVAILABLE")
                peer.issue("PING")
        self.assertEqual(board.fram_transactions, (0, 0))
        self.assertEqual(board.fram_image, b"\xff" * 8192)

    def test_revised_gpio_map_and_public_pin_commands(self):
        board = self.board()
        profile = json.loads(Path(board.build["board"]).read_text())
        self.assertEqual(profile["buses"]["private_i2c"]["scl"], "PB8")
        self.assertEqual(profile["buses"]["private_i2c"]["sda"], "PB9")
        # Final J101 manufacturing layout, in wire GPIO order 0 through 9.
        pads = ("PC0", "PC1", "PB5", "PB4", "PD2", "PC12", "PB13", "PB12", "PC10", "PC11")
        self.assertEqual({pin["id"]: pin["pin"] for pin in profile["gpio"]}, dict(enumerate(pads)))
        usb = Session(board)
        usb.initialize()
        public = Peer(board, "i2c")
        public.initialize()
        before = board.fram_transactions
        for pin, pad in enumerate(pads):
            usb.ok("INITIALIZE_GPIO_PIN", pin_number=pin, mode=3)
            baseline = {bank: board.gpio_output_latch(bank) for bank in "ABCDE"}
            usb.ok("SET_GPIO_PIN_STATE", pin_number=pin, state=1)
            expected = dict(baseline)
            mask = 1 << int(pad[2:])
            self.assertFalse(baseline[pad[1]] & mask)
            expected[pad[1]] |= mask
            self.assertEqual({bank: board.gpio_output_latch(bank) for bank in baseline}, expected)
            self.assertEqual(public.issue("GET_GPIO_PIN_STATE", pin_number=pin), b"\x01")
            public.issue("SET_GPIO_PIN_STATE", pin_number=pin, state=0)
            self.assertEqual(board.gpio_output_latch(pad[1]), baseline[pad[1]])
            self.assertEqual(usb.ok("GET_GPIO_PIN_STATE", pin_number=pin), b"\x00")
        self.assertEqual(board.fram_transactions, before)

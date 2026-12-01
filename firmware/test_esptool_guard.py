import subprocess
import sys
import unittest
from pathlib import Path

import esptool_guard


class GuardTests(unittest.TestCase):
    def test_offline_build(self):
        args = ["esptool", "--chip", "esp32", "elf2image", "--flash-mode", "dio", "app.elf"]
        self.assertEqual(esptool_guard.offline_args(args), args[1:])

    def test_all_serial_commands_blocked(self):
        for command in ("write-flash", "app-flash", "erase-flash", "erase-region",
                        "read-flash", "write-mem", "read-mem", "flash-id", "run"):
            with self.subTest(command=command), self.assertRaises(ValueError):
                esptool_guard.offline_args(["esptool", "--chip", "esp32", command])

    def test_serial_flags_blocked_even_with_offline_command(self):
        for option in ("--port", "-p", "--baud", "--before", "--after", "--port=COM4"):
            with self.subTest(option=option), self.assertRaises(ValueError):
                esptool_guard.offline_args(["version", option, "COM4"])

    def test_response_file_blocked(self):
        with self.assertRaises(ValueError):
            esptool_guard.offline_args(["elf2image", "@flash_args"])

    def test_mixed_serial_command_blocked(self):
        with self.assertRaises(ValueError):
            esptool_guard.offline_args(["version", "write-flash", "0x10000", "app.bin"])

    def test_rejects_before_importing_esptool(self):
        tool = Path(esptool_guard.__file__)
        result = subprocess.run([sys.executable, "-I", str(tool), "esptool", "--port", "COM4",
                                 "write-flash", "@flash_args"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn("BLOCKED", result.stderr)
        self.assertNotIn("ModuleNotFoundError", result.stderr)


if __name__ == "__main__":
    unittest.main()

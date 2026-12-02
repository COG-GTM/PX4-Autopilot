#!/usr/bin/env python3

"""
Unit tests for convert_ip.py

Run with: python3 -m unittest Tools/test_convert_ip.py
"""

import os
import subprocess
import sys
import unittest

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TOOLS_DIR)

from convert_ip import ip_to_int32, int32_to_ip


class ConvertIpTest(unittest.TestCase):

    def test_octet_255_is_accepted(self):
        self.assertEqual(ip_to_int32('192.168.1.255'), -1062731265)
        self.assertEqual(ip_to_int32('255.255.255.255'), -1)

    def test_octet_out_of_range_is_rejected(self):
        for ip in ('192.168.1.256', '-1.0.0.0', '1.2.3', '1.2.3.4.5', 'a.b.c.d'):
            with self.subTest(ip=ip):
                with self.assertRaisesRegex(ValueError, 'Not a valid IP'):
                    ip_to_int32(ip)

    def test_reverse_accepts_range_limits(self):
        self.assertEqual(int32_to_ip('-2147483648'), '128.0.0.0')
        self.assertEqual(int32_to_ip('4294967295'), '255.255.255.255')
        self.assertEqual(int32_to_ip('-1'), '255.255.255.255')

    def test_reverse_out_of_range_is_rejected(self):
        for value in ('99999999999', '4294967296', '-2147483649', 'abc'):
            with self.subTest(value=value):
                with self.assertRaisesRegex(ValueError, 'Not a valid IP'):
                    int32_to_ip(value)

    def test_round_trip(self):
        for ip in ('0.0.0.0', '127.0.0.1', '192.168.1.255', '255.255.255.255'):
            with self.subTest(ip=ip):
                self.assertEqual(int32_to_ip(str(ip_to_int32(ip))), ip)


class ConvertIpCliTest(unittest.TestCase):

    def run_cli(self, *cli_args):
        return subprocess.run(
            [sys.executable, os.path.join(TOOLS_DIR, 'convert_ip.py'), *cli_args],
            capture_output=True, text=True)

    def test_forward(self):
        result = self.run_cli('192.168.1.255')
        self.assertEqual(result.returncode, 0)
        self.assertEqual(result.stdout, '-1062731265\n')

    def test_reverse(self):
        result = self.run_cli('-r', '-1062731265')
        self.assertEqual(result.returncode, 0)
        self.assertEqual(result.stdout, '192.168.1.255\n')

    def test_invalid_input_fails(self):
        for cli_args in (['192.168.1.256'], ['-r', '99999999999']):
            with self.subTest(cli_args=cli_args):
                result = self.run_cli(*cli_args)
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(result.stdout, '')
                self.assertIn('Not a valid IP', result.stderr)


if __name__ == '__main__':
    unittest.main()

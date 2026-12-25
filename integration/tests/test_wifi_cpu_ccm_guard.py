import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parents[1]/'hardware/wifi/connect_5g_attended.py'
spec = importlib.util.spec_from_file_location('wifi_connect', SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class WifiCcmGuardTests(unittest.TestCase):
    def test_root_owned_reader_does_not_break_route_cleanup(self):
        from unittest.mock import Mock
        process=Mock()
        process.poll.return_value=None
        process.terminate.side_effect=PermissionError('root-owned')
        module.finish_kernel_reader(process)

    def test_accept_unique_cpu_priority(self):
        text = ('name : ccm(aes)\ndriver : ccm-aes-tegra\npriority : 1000\n\n'
                'name : ccm(aes)\ndriver : ccm-aes-ce\npriority : 2000\n')
        with patch.object(module.Path, 'read_text', return_value=text):
            module.require_cpu_ccm()

    def test_reject_baseline_tie_and_absent(self):
        texts = ['', 'name : ccm(aes)\ndriver : ccm-aes-tegra\npriority : 1000',
                 'name : ccm(aes)\ndriver : ccm-aes-ce\npriority : 2000\n\n'
                 'name : ccm(aes)\ndriver : other\npriority : 2000']
        for text in texts:
            with self.subTest(text=text), patch.object(module.Path, 'read_text', return_value=text):
                with self.assertRaises(RuntimeError):
                    module.require_cpu_ccm()

    def test_address_must_be_unique(self):
        address = [{'addr_info': [{'family': 'inet', 'scope': 'global', 'local': '192.168.123.117'}]}]
        self.assertEqual(module.select_ipv4(address), '192.168.123.117')
        for invalid in ([], address + address):
            with self.assertRaises(ValueError):
                module.select_ipv4(invalid)


if __name__ == '__main__':
    unittest.main()

import importlib.util
from pathlib import Path
import unittest

SOURCE = Path(__file__).resolve().parents[1]/'hardware/wifi/ccm_cpu_priority/attended_prepare.py'
spec = importlib.util.spec_from_file_location('ccm_prepare', SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class CcmPrepareTests(unittest.TestCase):
    def test_parse_only_ccm(self):
        parsed = module.crypto_entries('name : aes\npriority : 300\n\nname : ccm(aes)\ndriver : ccm-aes-tegra\npriority : 1000\n')
        self.assertEqual(len(parsed), 1)
        self.assertEqual(parsed[0]['driver'], 'ccm-aes-tegra')

    def test_cpu_unique_winner(self):
        module.check_default_cpu([
            {'driver': 'ccm-aes-tegra', 'priority': '1000'},
            {'driver': 'ccm-aes-ce', 'priority': '2000'}])

    def test_refuse_hardware_or_tie_or_empty(self):
        for entries in ([], [{'driver': 'ccm-aes-tegra', 'priority': '1000'}],
                        [{'driver': 'ccm-aes-ce', 'priority': '2000'},
                         {'driver': 'ccm-aes-tegra', 'priority': '2000'}]):
            with self.assertRaises(RuntimeError):
                module.check_default_cpu(entries)


if __name__ == '__main__':
    unittest.main()

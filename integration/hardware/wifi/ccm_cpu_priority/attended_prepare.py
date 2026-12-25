#!/usr/bin/env python3
"""Temporary CPU CCM priority experiment. Does NOT connect Wi-Fi or control Go2.

Run only in an attended sudo terminal after reviewing the source and hashes.
No modules_install, initramfs, device-tree, boot config, or network changes.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import tempfile


def run(args):
    return subprocess.run(args, check=True, text=True, capture_output=True).stdout


def crypto_entries(text):
    entries = []
    for block in text.strip().split('\n\n'):
        record = {}
        for line in block.splitlines():
            if ':' in line:
                key, value = line.split(':', 1)
                record[key.strip()] = value.strip()
        if record.get('name') == 'ccm(aes)':
            entries.append(record)
    return entries


def check_default_cpu(entries):
    if not entries:
        raise RuntimeError('no CCM implementations')
    highest = max(int(e['priority']) for e in entries)
    winners = [e for e in entries if int(e['priority']) == highest]
    if len(winners) != 1 or winners[0]['driver'] != 'ccm-aes-ce' or highest != 2000:
        raise RuntimeError('CPU CCM is not the unique highest-priority implementation')


def require_idle():
    if run(['iw', 'dev', 'wlan0', 'link']).strip() != 'Not connected.':
        raise RuntimeError('disconnect the test Wi-Fi before changing CCM')
    for interface in json.loads(run(['ip', '-j', 'address', 'show', 'dev', 'wlan0'])):
        if any(a.get('scope') == 'global' for a in interface.get('addr_info', [])):
            raise RuntimeError('wlan0 still has a global address')
    tasks = subprocess.run(['pgrep', '-af',
        'go2_sport_task_gateway.py|three_object_mission.py|go2_orin_rgbd_streamer|dual_rgbd_board_test.py'],
        text=True, capture_output=True)
    if tasks.returncode not in (0, 1) or tasks.stdout.strip():
        raise RuntimeError('task/camera processes exist or task check failed')
    if run(['docker', 'ps', '--format', '{{.Names}}']).strip():
        raise RuntimeError('running containers must be inspected/stopped first')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['inspect', 'apply', 'restore'])
    p.add_argument('--confirm')
    p.add_argument('--cpu-sha256')
    p.add_argument('--test-sha256')
    p.add_argument('--state', type=Path)
    args = p.parse_args()
    root = Path(__file__).resolve().parent
    boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    before = crypto_entries(Path('/proc/crypto').read_text())
    print(json.dumps({'boot_id': boot, 'ccm_before': before}, indent=2), flush=True)
    if args.action == 'inspect':
        return
    if os.geteuid() != 0 or args.confirm != 'CPU_CCM_TEMPORARY':
        raise RuntimeError('attended sudo and --confirm CPU_CCM_TEMPORARY required')
    if platform.release() != '5.10.104-tegra':
        raise RuntimeError('this build is only for the inspected 5.10.104-tegra kernel')
    require_idle()
    if args.action == 'restore':
        if args.state is None:
            raise RuntimeError('--state from the successful preparation is required')
        state = json.loads(args.state.read_text())
        if state['boot_id'] != boot:
            raise RuntimeError('different boot: do not unload a module from another session')
        if not state.get('applied'):
            raise RuntimeError('state does not record a completed owned preparation')
        check_default_cpu(before)
        run(['rmmod', 'aes_ce_ccm'])  # No force: refuses if the module is in use.
        state['restored'] = True
        args.state.write_text(json.dumps(state, indent=2) + '\n')
        print('CPU CCM experiment restored; installed modules were never replaced.', flush=True)
        return
    for name in ('aes_ce_ccm', 'go2_ccm_selftest'):
        if (Path('/sys/module') / name).exists():
            raise RuntimeError('pre-existing module must be inspected, not overwritten: ' + name)
    if not any(e.get('driver') == 'ccm-aes-tegra' and e.get('priority') == '1000' for e in before):
        raise RuntimeError('the expected Tegra CCM baseline is absent')
    if not Path('/sys/module/aes_ce_cipher').exists():
        raise RuntimeError('expected existing CPU AES dependency is absent')
    cpu, test = root/'aes-ce-ccm.ko', root/'go2_ccm_selftest.ko'
    if not args.cpu_sha256 or not args.test_sha256:
        raise RuntimeError('reviewed module hashes are required')
    if digest(cpu) != args.cpu_sha256 or digest(test) != args.test_sha256:
        raise RuntimeError('module hash mismatch')
    # These are kernel logs, not configuration files or wireless secrets.
    kernel = run(['dmesg'])
    fd, state_name = tempfile.mkstemp(prefix='go2_ccm_cpu_', suffix='.json')
    state_path = Path(state_name)
    state = {'boot_id': boot, 'before': before, 'applied': False,
             'cpu_sha256': args.cpu_sha256, 'test_sha256': args.test_sha256}
    with os.fdopen(fd, 'w') as handle:
        json.dump(state, handle, indent=2)
    print('STATE:', state_path, flush=True)
    print('KERNEL_BEFORE_LAST_LINES:\n' + '\n'.join(kernel.splitlines()[-100:]), flush=True)
    loaded = False
    try:
        run(['insmod', str(cpu)])
        loaded = True
        check_default_cpu(crypto_entries(Path('/proc/crypto').read_text()))
        run(['insmod', str(test)])  # Fails on vector mismatch or wrong default driver.
        run(['rmmod', 'go2_ccm_selftest'])
        state.update(applied=True, known_answer_test='RFC3610 encrypt/decrypt/tamper PASS')
        state_path.write_text(json.dumps(state, indent=2) + '\n')
    except BaseException:
        if Path('/sys/module/go2_ccm_selftest').exists():
            subprocess.run(['rmmod', 'go2_ccm_selftest'], check=False)
        if loaded:
            subprocess.run(['rmmod', 'aes_ce_ccm'], check=False)
        raise
    print(run(['dmesg']).splitlines()[-15:], flush=True)
    print('CPU_CCM_TEMPORARY_READY: default CPU CCM; known-answer checks passed.', flush=True)
    print('No Wi-Fi connection was requested. Reboot restores the installed baseline.', flush=True)


if __name__ == '__main__':
    main()

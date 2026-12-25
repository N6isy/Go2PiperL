#!/usr/bin/env python3
"""Pass the stationary pickup checkpoint to the existing PiPER-L launcher."""
import argparse
import json
import math
import shlex
import subprocess
import sys
import time
from pathlib import Path


ARM = Path(__file__).resolve().parents[1] / 'manipulation/piper_l'
CLASSES = ('yellow_cube', 'zucchini', 'bowl')
SIDES = ('left', 'right', 'front')
CONFIRM = 'ATTENDED_GO2_PIPER'
RESULT_KIND = 'PIPER_L_PICK_RESULT'


def handoff(target, side, wall):
    if target not in CLASSES or side not in SIDES or not math.isfinite(wall):
        raise ValueError('invalid pickup class, side or time')
    return dict(schema_version=1, kind='GO2_STATIONARY_PIPER_PICK',
                object=target, side=side, wall_s=wall)


def publish(path, target, side):
    value = handoff(target, side, time.time())
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value)+'\n', encoding='utf-8')
    temporary.replace(path)


def command(value, now, *, transport='wireless', execute=False):
    if (not isinstance(value,dict) or value.get('schema_version')!=1
            or value.get('kind')!='GO2_STATIONARY_PIPER_PICK'):
        raise ValueError('PiPER pickup checkpoint required')
    target, side, wall = value['object'], value['side'], value['wall_s']
    handoff(target, side, wall)
    if not 0<=now-wall<=10:
        raise ValueError('pickup checkpoint expired; Go2 must still be at the supervised handoff')
    args = ['bash', str(ARM/'run_go2.sh'), 'start', '--transport', transport,
            '--object', target, '--side', side, '--sdk-checked-waypoints']
    if execute:
        args.extend(('--execute', '--confirm', CONFIRM))
    return args


def verify_pick_result(board_result, *, expected_object, expected_side):
    """Fail closed unless board result.json proves a completed carry-held grasp."""
    if not isinstance(board_result, dict):
        raise ValueError('board result.json must be a JSON object')
    if board_result.get('status') != 'PICK_LIFT_CARRY_HELD':
        raise ValueError(f"unexpected PiPER-L result status: {board_result.get('status')!r}")
    if board_result.get('object') != expected_object:
        raise ValueError(f"PiPER-L result object mismatch: expected {expected_object!r}, got {board_result.get('object')!r}")
    if board_result.get('target_side') != expected_side:
        raise ValueError(f"PiPER-L result side mismatch: expected {expected_side!r}, got {board_result.get('target_side')!r}")
    if board_result.get('transport_pose_executed') is not True:
        raise ValueError('PiPER-L carry transport pose not confirmed')
    if board_result.get('automatic_reset') is not False or board_result.get('automatic_retry') is not False:
        raise ValueError('PiPER-L result has unexpected automatic_reset/automatic_retry flag')
    return board_result


def extract_run_directories(stdout_text, board_log_text=None):
    """Extract the local go2_runtime dir and board desktop_run dir from launcher output."""
    local_dir = None
    board_dir = None
    for line in (stdout_text or '').splitlines():
        stripped = line.strip()
        if stripped.startswith('本次日志：'):
            local_dir = stripped.split('本次日志：', 1)[1].strip()
        elif stripped.startswith('本次目录：'):
            board_dir = stripped.split('本次目录：', 1)[1].strip()
    if board_log_text is None and local_dir:
        board_log_path = Path(local_dir) / 'board_task.log'
        if board_log_path.is_file():
            board_log_text = board_log_path.read_text(encoding='utf-8', errors='replace')
    if board_log_text:
        for line in board_log_text.splitlines():
            stripped = line.strip()
            if stripped.startswith('本次目录：'):
                board_dir = stripped.split('本次目录：', 1)[1].strip()
    return local_dir, board_dir


def fetch_board_result(board_run_dir, *, transport='wireless', timeout=15):
    """Read-only fetch of the exact board run's result.json over SSH."""
    if not board_run_dir:
        raise ValueError('missing board run directory; cannot verify PICK_LIFT_CARRY_HELD')
    if str(ARM) not in sys.path:
        sys.path.insert(0, str(ARM))
    from piper_l_task.go2_runtime import load, remote_command
    config = load(ARM / 'config/go2_runtime.json')
    allowed_root = Path(config['board_repo']) / 'manipulation/piper_l/output'
    candidate = Path(board_run_dir)
    if not candidate.is_absolute() or '..' in candidate.parts:
        raise ValueError(f'invalid board run directory: {board_run_dir!r}')
    try:
        candidate.relative_to(allowed_root)
    except ValueError as exc:
        raise ValueError(f'board run directory outside allowed output root: {board_run_dir!r}') from exc
    result_path = candidate / 'result.json'
    proc = subprocess.run(
        remote_command(config, transport, ['cat', str(result_path)]),
        capture_output=True, text=True, timeout=timeout,
    )
    if proc.returncode != 0 or not proc.stdout.strip():
        raise ValueError(f'unable to read board result.json ({result_path}): {proc.stderr.strip()}')
    return json.loads(proc.stdout)


def write_verified_result(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temporary.replace(path)


def validate_verified_result_file(path, *, expected_object, expected_side, not_before_wall_s):
    """Independently re-validate the handoff result artifact before allowing Go2 stand-up."""
    path = Path(path)
    if not path.is_file():
        raise ValueError('verified PiPER-L result file missing')
    data = json.loads(path.read_text(encoding='utf-8'))
    if (not isinstance(data, dict)
            or data.get('schema_version') != 1
            or data.get('kind') != RESULT_KIND):
        raise ValueError('invalid PiPER-L result file kind/schema')
    if data.get('verified_by_board_result') is not True:
        raise ValueError('PiPER-L result was not verified against board result.json')
    verified_at = data.get('verified_at_wall_s')
    if not isinstance(verified_at, (int, float)) or not math.isfinite(verified_at):
        raise ValueError('PiPER-L result timestamp invalid')
    if verified_at < float(not_before_wall_s) - 1.0:
        raise ValueError('PiPER-L result file is stale from an earlier run')
    if data.get('status') != 'PICK_LIFT_CARRY_HELD':
        raise ValueError(f"PiPER-L result status is not PICK_LIFT_CARRY_HELD: {data.get('status')!r}")
    if data.get('object') != expected_object or data.get('side') != expected_side:
        raise ValueError('PiPER-L result object/side does not match locked gateway target')
    verify_pick_result(data.get('board_result'), expected_object=expected_object, expected_side=expected_side)
    return data


def execute_and_verify(argv, *, target, side, transport, result_file):
    """Run PiPER-L launcher, stream output, and verify board PICK_LIFT_CARRY_HELD."""
    result_path = Path(result_file)
    result_path.unlink(missing_ok=True)
    captured_lines = []
    proc = subprocess.Popen(
        argv, cwd=ARM, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
    )
    try:
        assert proc.stdout is not None
        for line in proc.stdout:
            captured_lines.append(line)
            print(line, end='', flush=True)
        code = proc.wait()
    except KeyboardInterrupt:
        proc.terminate()
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            pass
        return 130
    if code != 0:
        return code
    local_dir, board_dir = extract_run_directories(''.join(captured_lines))
    board_result = fetch_board_result(board_dir, transport=transport)
    verify_pick_result(board_result, expected_object=target, expected_side=side)
    write_verified_result(result_path, dict(
        schema_version=1,
        kind=RESULT_KIND,
        status='PICK_LIFT_CARRY_HELD',
        object=target,
        side=side,
        transport=transport,
        local_run_dir=local_dir,
        board_run_dir=board_dir,
        verified_by_board_result=True,
        verified_at_wall_s=time.time(),
        board_result=board_result,
    ))
    print(f'PIPER_L_PICK_VERIFIED: status=PICK_LIFT_CARRY_HELD object={target} side={side} board_dir={board_dir}', flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('handoff', type=Path)
    parser.add_argument('--transport', choices=('wireless','wired'), default='wireless')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--confirm')
    parser.add_argument('--result-file', type=Path,
                        help='write board-verified PICK_LIFT_CARRY_HELD result JSON on success')
    args=parser.parse_args()
    if args.execute and args.confirm!=CONFIRM:
        parser.error('attended PiPER-L confirmation required')
    if args.result_file and not args.execute:
        parser.error('--result-file requires --execute')
    try:
        checkpoint=json.loads(args.handoff.read_text(encoding='utf-8'))
        argv=command(checkpoint,time.time(),
                     transport=args.transport,execute=args.execute)
    except (TypeError, ValueError, OSError, KeyError) as exc:
        parser.error(str(exc))
    print(shlex.join(argv),flush=True)
    if not args.execute:
        return 0
    if args.result_file is not None:
        try:
            return execute_and_verify(
                argv, target=checkpoint['object'], side=checkpoint['side'],
                transport=args.transport, result_file=args.result_file,
            )
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            print(f'PIPER_L_PICK_VERIFY_FAILED: {exc}', file=sys.stderr, flush=True)
            return 2
    return subprocess.call(argv,cwd=ARM)


if __name__=='__main__':
    raise SystemExit(main())

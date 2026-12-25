"""Execute the gateway entry point without importing ROS or any actuator."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest
import subprocess


class ContextError(Exception):
    pass


class ExpectedShutdown(Exception):
    pass


def entrypoint(context_alive):
    source = Path(__file__).parents[1] / "go2_sport_task_gateway.py"
    function = next(node for node in ast.parse(source.read_text()).body
                    if isinstance(node, ast.FunctionDef) and node.name == "main")
    actions = []
    node = SimpleNamespace(close=lambda: actions.append("closed"),
                           destroy_node=lambda: actions.append("destroyed"))

    def spin(_):
        raise ContextError("invalid wait set")

    scope = dict(
        parse_args=lambda: (None, []), VisualFollowGateway=lambda _: node,
        rclpy=SimpleNamespace(init=lambda **_: None, spin=spin,
                             ok=lambda: context_alive, shutdown=lambda: actions.append("shutdown")),
        _rclpy=SimpleNamespace(RCLError=ContextError),
        ExternalShutdownException=ExpectedShutdown, ROSInterruptException=ExpectedShutdown,
    )
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), "exec"), scope)
    return scope["main"], actions


def test_invalid_context_during_shutdown_is_clean():
    main, actions = entrypoint(False)
    assert main() == 0
    assert actions == ["closed", "destroyed"]


def test_real_ros_errors_with_live_context_are_not_hidden():
    main, actions = entrypoint(True)
    with pytest.raises(ContextError):
        main()
    assert actions == ["closed", "destroyed", "shutdown"]


def test_shell_cleanup_stops_motion_owners_before_waiting_for_vision():
    source = (Path(__file__).parents[1]/'run_integrated_real_task.sh').read_text()
    cleanup = source[source.index('cleanup() {'):source.index('trap cleanup EXIT INT TERM')]
    # Run the real cleanup shell body with purely mocked process operations.
    # No ROS, SDK, SSH, kill, or actual child process is involved.
    script = '''
gateway_pid="gateway"
navigation_pid="navigation"
pipeline_pid="vision"
patrol_watch_pid="watcher"
tail_pid=""
cleaning=false
avoidance_lease=false
navigation_started=false
board_start_attempted=false
RUN_ROOT="mock-only"
stop_local_group() { printf 'STOP %s\\n' "$1"; }
wait() { return 0; }
'''+cleanup+'\ncleanup\n'
    result = subprocess.run(['bash','--noprofile','--norc','-c',script],
                            capture_output=True,text=True,timeout=2,check=True)
    assert [line for line in result.stdout.splitlines() if line.startswith('STOP ')] == [
        'STOP gateway','STOP navigation','STOP vision','STOP watcher']

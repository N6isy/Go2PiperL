from pathlib import Path


def test_all_rounds_use_existing_nav2_entry_and_target_handoff():
    root = Path(__file__).resolve().parents[1]
    source = (root/'run_integrated_real_task.sh').read_text()
    entry = source.split('start_commissioning_patrol_after_empty_demo() {',1)[1].split('\nrun_mode=""',1)[0]
    assert 'return_to_drop_navigation.launch.py' in entry
    assert '--execute --post-drop-empty --goal patrol-entry' in entry
    assert '--pickup-watch-result "$entry_watch_file"' in entry
    assert 'stop_local_group "$navigation_pid"' in entry
    assert 'direct_patrol_entry.py' not in source
    assert '--direct-patrol-entry' not in source
    assert 'PATROL_ENTRY_DISTANCE_M' not in source

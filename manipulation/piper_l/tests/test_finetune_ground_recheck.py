import json

import pytest

from tools.run_cube_finetune import observe_with_ground_recheck


@pytest.mark.parametrize('case', ['recover', 'recover_depth', 'repeat', 'stale', 'other_error'])
def test_recheck_only_uses_fresh_pairs_after_specific_fit_failure(tmp_path, case):
    folder = tmp_path/'round_0'
    calls = []

    def observe_pair(path):
        calls.append(path)
        second = len(calls) == 2
        for label, t in zip(('reference', 'current'), (100., 101.)):
            view = path/label
            (view/'analysis').mkdir(parents=True)
            stamp = t+2. if second and case != 'stale' else t
            (view/'sample.json').write_text(json.dumps(dict(camera_stamp_s=stamp)))
        if not second or case == 'repeat':
            reason = ('target unavailable' if case == 'other_error'
                      else 'refined ground normal violates gravity constraint')
            if case=='recover_depth':
                reason='insufficient visible support-surface depth'
            (path/'reference/analysis/report.json').write_text(
                json.dumps(dict(status='BLOCKED_NO_EXECUTION',reason=reason)))
            raise RuntimeError('vision analysis failed')
        return 'new pair'

    if case in ('recover','recover_depth'):
        assert observe_with_ground_recheck(folder, observe_pair) == 'new pair'
    else:
        with pytest.raises(RuntimeError, match='two new frames' if case == 'stale' else 'vision analysis failed'):
            observe_with_ground_recheck(folder, observe_pair)
    assert len(calls) == (1 if case == 'other_error' else 2)
    assert (tmp_path/'round_0_ground_normal_failed/reference/analysis/report.json').exists() == (case != 'other_error')

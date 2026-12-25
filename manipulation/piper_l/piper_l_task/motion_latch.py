"""Contact incidents require physical inspection before bench motion resumes."""
import json
import time

def require_motion_latch_clear(path,*,stage=None,manual_first_target=False,recovery_stream=False):
    state=json.loads(path.read_text())
    if state.get('desktop_operator_session'):
        from .desktop_session import check_file
        check_file(path,path.resolve().parents[1],stage)
        if stage not in ('protected-first-grasp','protected-carry-return'):
            return
    if state.get('all_bench_motion_suspended',False):
        if stage=='protected-carry-return' and state.get('supervised_carry_return_session'):
            from .carry_session import session
            session(state,path.resolve().parents[1],time.time());return
        if stage=='protected-first-grasp' and state.get('supervised_first_contact_session'):
            from .first_contact_session import verify
            verify(state,path.resolve().parents[1],time.time())
            return
        session=state.get('supervised_no_contact_task',{})
        if (stage in ('tabletop-observe','tabletop-hover')
            and session.get('scene_cleared') is True
            and session.get('recovery_evidence_reviewed') is True
            and 0<=time.time()-session.get('confirmed_wall_s',0)<=1800):
            # Fresh scene/path/stream proof is still enforced by each runner.
            # This permission cannot enter descent, jaw control or a grasp.
            return
        # Explicit, short-lived recovery after supported physical inspection.
        # Grasp and commissioning stages remain blocked by the contact latch.
        recovery=state.get('supported_contact_recovery',{})
        if (stage in ('restart-prepare','restart-observe')
            and recovery.get('contact_cleared_and_supported') is True
            and 0<=time.time()-recovery.get('confirmed_wall_s',0)<=900):
            if recovery.get('continuous_recovery_only') is True:
                if stage!='restart-observe' or recovery_stream is not True:
                    raise ValueError('supported permission restricted to continuous recovery validation')
                return
            if (recovery.get('manual_first_target_only') is True
                and stage=='restart-observe' and manual_first_target is not True):
                raise ValueError('supported recovery restricted to the first-target diagnostic; full motion remains suspended')
            return
        raise ValueError('bench motion suspended after table contact: '+state.get('all_bench_motion_reason','physical inspection required'))

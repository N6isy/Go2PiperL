import hashlib,json
import pytest
from piper_l_task.stream_record import verify_record


def fixture(tmp_path):
    from piper_l_task.stream_record import SOURCE_FILES
    names=SOURCE_FILES
    hashes={}
    for name in names:
        f=tmp_path/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text(name)
        hashes[name]=hashlib.sha256(f.read_bytes()).hexdigest()
    r=dict(kind='PIPER_L_SHORT_STREAM_COMMISSIONING_RECORD',scope='supervised no-contact hover only',
        full_grasp_authorized=False,created_wall_s=100.,tested_wall_s=90.,boot_id='boot',
        firmware=dict(software_version='S-V1.9-1'),source_hashes=hashes)
    for key in ('log','manifest'):
        f=tmp_path/key;f.write_text(key);r[key+'_path']=str(f);r[key+'_sha256']=hashlib.sha256(f.read_bytes()).hexdigest()
    p=tmp_path/'record.json';p.write_text(json.dumps(r));return p,r


def test_record_binds_software_and_limits_scope(tmp_path):
    p,r=fixture(tmp_path)
    assert verify_record(p,tmp_path,110.,'boot')['full_grasp_authorized'] is False
    (tmp_path/'piper_l_task/trajectory_stream.py').write_text('changed')
    with pytest.raises(ValueError,match='changed'):verify_record(p,tmp_path,110.,'boot')


def test_old_test_cannot_be_reissued_as_new_permission(tmp_path):
    p,r=fixture(tmp_path);r['created_wall_s']=2000.;p.write_text(json.dumps(r))
    with pytest.raises(ValueError,match='expired'):verify_record(p,tmp_path,2001.,'boot')
    with pytest.raises(ValueError):verify_record(p,tmp_path,110.,'different_boot')


def test_persistent_backend_qualification_never_changes_source_or_boot_binding(tmp_path):
    p,r=fixture(tmp_path);before=p.read_bytes()
    assert verify_record(p,tmp_path,4000.,'boot',qualification_only=True)['full_grasp_authorized'] is False
    assert p.read_bytes()==before
    with pytest.raises(ValueError):verify_record(p,tmp_path,4000.,'new boot',qualification_only=True)
    (tmp_path/'log').write_text('tampered')
    with pytest.raises(ValueError):verify_record(p,tmp_path,4000.,'boot',qualification_only=True)

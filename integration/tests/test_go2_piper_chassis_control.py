from __future__ import annotations

import math
from types import SimpleNamespace as NS

import pytest

from basket_alignment_policy import BasketAlignmentDecision
from basket_reacquisition import reacquisition_decision
from basket_yaw_search import BasketYawSearch
from go2_piper_chassis_control import (
    BALANCESTAND_API_ID,
    MOVE_API_ID,
    STANDUP_API_ID,
    STOPMOVE_API_ID,
    clamp_piper_walk_speed,
    compute_piper_forward_servo,
    compute_piper_reverse_servo,
    estimate_live_front_depth_m,
    lock_legs_then_balance_stand,
)


def _fake_state(
    mode: int = 1,
    gait: int = 0,
    err: int = 0,
    vx: float = 0.0,
    vy: float = 0.0,
    gy: float = 0.0,
    gz: float = 0.0,
):
    return NS(
        mode=mode,
        gait_type=gait,
        error_code=err,
        velocity=[vx, vy, 0.0],
        imu_state=NS(gyroscope=[0.0, gy, gz], rpy=[0.0, 0.0, 0.0]),
        yaw_speed=gz,
    )


def test_forward_servo_wakes_from_stand_then_brakes_piper_overspeed_and_holds_heading():
    # 1) 静站起步(mode=1, mvx=0.0): 发送温和正速度唤醒步态
    vx0, wz0, des0, reached0 = compute_piper_forward_servo(
        remaining_m=0.22,
        measured_vx_mps=0.0,
        sport_mode=1,
        current_yaw_rad=0.0,
        target_yaw_rad=0.0,
    )
    assert not reached0
    assert vx0 == pytest.approx(0.036, abs=1e-4)
    assert wz0 == 0.0
    assert des0 == pytest.approx(0.055, abs=1e-4)

    # 2) 重现 20261202_100506 故障：进入 mode=3 后背臂零偏使 mvx 飙到 +0.146 m/s 且左偏 +3°
    vx_fast, wz_fast, _, reached_fast = compute_piper_forward_servo(
        remaining_m=0.14,
        measured_vx_mps=0.146,
        sport_mode=3,
        current_yaw_rad=math.radians(3.0),
        target_yaw_rad=0.0,
        visual_bearing_deg=4.0,
    )
    assert not reached_fast
    # 必须主动施加负向阻尼压速，且输出右转负角速度纠正左偏与右侧方位角
    assert -0.105 <= vx_fast <= -0.080
    assert wz_fast < -0.05

    # 3) 50Hz 里程计预测剩余距离 <= 5mm 时立即触发提前到站截断
    live_d = estimate_live_front_depth_m(0.484, (0.0, 0.0), (0.191, 0.0), 0.0)
    assert live_d == pytest.approx(0.293, abs=1e-4)
    vx_stop, wz_stop, _, reached_stop = compute_piper_forward_servo(
        remaining_m=live_d - 0.294,
        measured_vx_mps=0.04,
        sport_mode=3,
        current_yaw_rad=0.0,
        target_yaw_rad=0.0,
    )
    assert reached_stop is True
    assert (vx_stop, wz_stop) == (0.0, 0.0)


def test_reverse_servo_actively_cancels_left_yaw_drift_from_piper_cg():
    # 重现 20261202_100506 倒车自发左转：anchor_yaw=-6.9°，机身左偏到 -2.7° (误差 +4.2°)
    cmd_vx, cmd_wz, reached = compute_piper_reverse_servo(
        retreat_remaining_m=0.035,
        measured_vx_mps=0.005,  # 尚未退动
        current_yaw_rad=math.radians(-2.7),
        anchor_yaw_rad=math.radians(-6.9),
    )
    assert not reached
    assert cmd_vx == pytest.approx(-0.135, abs=1e-4)
    # 左偏 (+yaw_err) 必须输出强力负向 wz 右旋拉回，绝不让偏航累积到 7°
    assert cmd_wz < -0.12

    # 退够目标距离立即停止
    assert compute_piper_reverse_servo(0.001, -0.03, 0.0, 0.0) == (0.0, 0.0, True)


def test_lock_legs_then_balance_stand_sequence_from_moving_state():
    clock = [0.0]
    sent: list[tuple[int, dict]] = []
    # 状态演进：mode=3 前冲 -> 着地减速 -> mode=6 锁腿消振 -> mode=1 平衡静站
    cur = {"state": _fake_state(mode=3, gait=1, vx=0.11, gy=0.20, gz=0.15)}

    def publish_api(api_id: int, payload: dict) -> None:
        sent.append((api_id, dict(payload)))
        if api_id == MOVE_API_ID and payload.get("x", 0.0) < 0:
            cur["state"] = _fake_state(mode=3, gait=1, vx=0.05, gy=0.12, gz=0.09)
        elif api_id == STOPMOVE_API_ID and cur["state"].mode == 3:
            cur["state"] = _fake_state(mode=1, gait=1, vx=0.04, gy=0.10, gz=0.06)
        elif api_id == STANDUP_API_ID:
            cur["state"] = _fake_state(mode=6, gait=0, vx=0.0, gy=0.02, gz=0.01)
        elif api_id == BALANCESTAND_API_ID:
            cur["state"] = _fake_state(mode=1, gait=0, vx=0.0, gy=0.01, gz=0.01)

    def wait_fn(dt: float) -> None:
        clock[0] += dt

    info = lock_legs_then_balance_stand(
        publish_api,
        lambda: (cur["state"], 0.01),
        wait_fn,
        monotonic_fn=lambda: clock[0],
    )
    apis = [item[0] for item in sent]
    assert info["locked_mode6"] is True
    assert info["settled_in_lock"] is True
    assert info["final_mode"] == 1
    assert info["stationary"] is True
    # 严格验证先后顺序：主动反推(1008) -> 收脚(1003) -> 锁腿(1004) -> 平衡站立(1002) -> 锁止(1003)
    idx_lock = apis.index(STANDUP_API_ID)
    idx_bal = apis.index(BALANCESTAND_API_ID)
    assert apis[0] == MOVE_API_ID
    assert STOPMOVE_API_ID in apis[:idx_lock]
    assert idx_lock < idx_bal
    assert apis[-1] == STOPMOVE_API_ID


def test_lock_legs_never_stands_up_a_lying_robot():
    clock = [0.0]
    sent: list[int] = []
    lying = _fake_state(mode=7, gait=0, vx=0.0)
    info = lock_legs_then_balance_stand(
        lambda api, _: sent.append(api),
        lambda: (lying, 0.02),
        lambda dt: clock.__setitem__(0, clock[0] + dt),
        monotonic_fn=lambda: clock[0],
    )
    assert STANDUP_API_ID not in sent
    assert BALANCESTAND_API_ID not in sent
    assert all(api == STOPMOVE_API_ID for api in sent)
    assert info["final_mode"] == 7


def test_clamp_piper_walk_speed_for_ground_object_approach():
    # 未起步时保留唤醒速度
    assert clamp_piper_walk_speed(0.06, 0.0, sport_mode=1) == pytest.approx(0.06)
    # 踏步超速到 0.13 m/s 时主动压到负阻尼，防止冲过地面小方块/碗
    damped = clamp_piper_walk_speed(0.06, 0.13, sport_mode=3)
    assert -0.085 <= damped < 0.01


def test_confirming_valid_partial_edge_is_not_hijacked_by_yaw_search():
    obs = NS(narrow_side_fragment=True, near_depth_m=0.42, safety_depth_m=0.39)
    confirming = BasketAlignmentDecision(
        "hold", 0.0, 0.0, 1, False, "confirming cropped yellow edge before turn-only reacquisition"
    )
    search = BasketYawSearch()
    for now in (0.0, 0.4, 0.8):
        res = reacquisition_decision(obs, confirming, search, None, (0.0, 0.0), 0.0, 0.8, 0.8, now)
    assert res is None


def test_look_move_static_aggregation_and_action_planner():
    from go2_look_move_dock import (
        LookMoveConfig,
        TargetMeasurement,
        aggregate_static_measurements,
        plan_next_look_move_action,
    )

    cfg = LookMoveConfig()
    # 1) 过滤低置信度毛刺并取中位数
    s1 = TargetMeasurement(0.74, 0.71, 23.5, 0.95, False, False, (320, 40, 620, 210))
    s2 = TargetMeasurement(0.76, 0.72, 22.9, 0.94, False, False, (318, 42, 618, 212))
    bad = TargetMeasurement(0.15, 0.15, -30.0, 0.40, True, False, (0, 0, 100, 100))
    agg = aggregate_static_measurements([s1, bad, s2])
    assert agg is not None
    assert agg.near_depth_m == pytest.approx(0.75)
    assert agg.bearing_deg == pytest.approx(23.2)

    # 2) 重现 152934 进圈位姿 (0.75m, +23.2°) -> 50Hz 一步右转 -23.2°
    a_turn = plan_next_look_move_action(agg, cfg)
    assert a_turn.kind == "TURN"
    assert a_turn.value == pytest.approx(-23.2, abs=1e-3)

    # 3) 单侧切边碎片 -> 至少转 fragment_min_turn_deg (8°) 防小角度过冲震荡
    frag = TargetMeasurement(0.55, 0.52, 8.0, 0.92, True, False, (400, 20, 640, 240))
    a_frag = plan_next_look_move_action(frag, cfg)
    assert a_frag.kind == "TURN"
    assert a_frag.value == pytest.approx(-8.0)

    # 4) 已正对但距 0.72m -> 一步推进 0.428m；更远 1.15m 限幅 0.65m
    far_aligned = TargetMeasurement(0.72, 0.70, 1.5, 0.96, False, False, (200, 20, 440, 200))
    a_fwd_far = plan_next_look_move_action(far_aligned, cfg)
    assert a_fwd_far.kind == "FORWARD"
    assert a_fwd_far.value == pytest.approx(0.428, abs=1e-3)
    very_far = TargetMeasurement(1.15, 1.12, -1.0, 0.96, False, False, (230, 20, 410, 180))
    a_very_far = plan_next_look_move_action(very_far, cfg)
    assert a_very_far.kind == "FORWARD"
    assert a_very_far.value == pytest.approx(0.65, abs=1e-3)

    # 5) 终段距 0.33m -> 精确推进 0.038m 到靶心 0.292m
    near_aligned = TargetMeasurement(0.33, 0.31, -2.0, 0.96, False, False, (100, 0, 540, 320))
    a_fwd_near = plan_next_look_move_action(near_aligned, cfg)
    assert a_fwd_near.kind == "FORWARD"
    assert a_fwd_near.value == pytest.approx(0.038, abs=1e-4)

    # 6) 过近 0.264m -> 精确锁航向直退 0.028m 回到靶心 0.292m
    too_close = TargetMeasurement(0.264, 0.250, 12.0, 0.95, True, False, (250, 0, 640, 340))
    a_rev = plan_next_look_move_action(too_close, cfg)
    assert a_rev.kind == "REVERSE"
    assert a_rev.value == pytest.approx(0.028, abs=1e-4)

    # 7) 命中 [0.28, 0.30]m 且对正（或近距双边满屏 / 近距宽篮子擦边居中）-> DONE
    done_full = TargetMeasurement(0.292, 0.275, 2.5, 0.97, False, False, (50, 0, 590, 380))
    done_wide = TargetMeasurement(0.290, 0.272, 9.0, 0.97, False, True, (0, 0, 640, 420))
    # 重现 154507 Round 6: near=0.299m, brg=+3.4deg, 宽篮子右缘擦边 (frag=True) -> 直接 DONE
    done_close_edge = TargetMeasurement(0.299, 0.266, 3.4, 0.97, True, False, (120, 0, 640, 390))
    assert plan_next_look_move_action(done_full, cfg).kind == "DONE"
    assert plan_next_look_move_action(done_wide, cfg).kind == "DONE"
    assert plan_next_look_move_action(done_close_edge, cfg).kind == "DONE"

    # 近距擦边但偏角确实较大 (+8.7°) -> 按实际角度微调 (-8.7°)，不再硬转 -14°
    close_skew = TargetMeasurement(0.297, 0.271, 8.7, 0.96, True, False, (200, 0, 640, 390))
    a_skew = plan_next_look_move_action(close_skew, cfg)
    assert a_skew.kind == "TURN"
    assert a_skew.value == pytest.approx(-8.7, abs=1e-3)

    # 8) 目标不可见 -> SEARCH
    assert plan_next_look_move_action(None, cfg).kind == "SEARCH"

    # 9) 更近 10cm 目标区间 [0.18, 0.20]m（便于趴下机械臂前伸放物）
    close_cfg = LookMoveConfig(
        target_depth_min_m=0.18,
        target_depth_max_m=0.20,
        target_depth_aim_m=0.192,
        emergency_safety_depth_m=0.13,
    )
    at_30 = TargetMeasurement(0.30, 0.27, 1.0, 0.96, False, False, (80, 0, 560, 360))
    assert plan_next_look_move_action(at_30, close_cfg).kind == "FORWARD"
    assert plan_next_look_move_action(at_30, close_cfg).value == pytest.approx(0.108, abs=1e-4)
    at_19 = TargetMeasurement(0.192, 0.165, 2.0, 0.97, False, True, (0, 0, 640, 440))
    assert plan_next_look_move_action(at_19, close_cfg).kind == "DONE"
    too_close_16 = TargetMeasurement(0.160, 0.140, 1.5, 0.96, False, True, (0, 0, 640, 460))
    assert plan_next_look_move_action(too_close_16, close_cfg).kind == "REVERSE"

    # 10) 清晰锚点(0.26..0.35m) + 50Hz 终段精准前推 10cm（含 +1.5cm 锁腿回缩补偿）
    from go2_look_move_dock import compute_final_blind_advance_m
    assert compute_final_blind_advance_m(0.292, 0.30, 0.10) == pytest.approx(0.115, abs=1e-4)
    assert compute_final_blind_advance_m(0.331, 0.30, 0.10) == pytest.approx(0.154, abs=1e-4)
    assert compute_final_blind_advance_m(0.282, 0.30, 0.10) == pytest.approx(0.105, abs=1e-4)
    assert compute_final_blind_advance_m(0.460, 0.30, 0.10) == pytest.approx(0.283, abs=1e-4)
    assert compute_final_blind_advance_m(0.298, 0.30, 0.0) == 0.0
    wide_cfg = LookMoveConfig(
        target_depth_min_m=0.26,
        target_depth_max_m=0.48,
        target_depth_aim_m=0.36,
        target_bearing_deg=7.0,
        far_bearing_deg=5.5,
    )
    assert plan_next_look_move_action(
        TargetMeasurement(0.45, 0.42, 6.4, 0.96, False, False, (150, 10, 490, 300)), wide_cfg
    ).kind == "DONE"
    assert plan_next_look_move_action(
        TargetMeasurement(0.75, 0.72, 6.4, 0.96, False, False, (200, 10, 440, 220)), wide_cfg
    ).kind == "TURN"


def test_piper_basket_drop_plan_limits_and_script_syntax():
    from piper_basket_drop import (
        DROP_JOINTS_DEG,
        BasketDropPlan,
        build_board_drop_script,
        validate_drop_plan,
    )

    plan = BasketDropPlan()
    validate_drop_plan(plan)
    assert DROP_JOINTS_DEG == (0.0, 120.0, -110.0, 0.0, 55.0, 0.0)
    script = build_board_drop_script(plan)
    # 确认生成的板端执行脚本本身语法合法且严格符合 pyAgxArm 实机接口契约
    compile(script, "<board_drop>", "exec")
    assert 'interface="socketcan"' in script
    assert 'channel="can0"' in script
    assert 'init_effector("agx_gripper")' in script
    assert "arm.connect()" in script
    assert 'arm.set_motion_mode("j")' in script
    assert 'move_gripper_m(value=CFG["open_width_m"], force=CFG["open_force_n"])' in script
    assert "arm.disconnect()" in script
    assert "return_to_ready" in script

    with pytest.raises(ValueError):
        validate_drop_plan(BasketDropPlan(speed_percent=50))
    with pytest.raises(ValueError):
        validate_drop_plan(BasketDropPlan(drop_deg=(0.0, 190.0, -110.0, 0.0, 55.0, 0.0)))


def test_object_look_move_planner_and_final_advance():
    from go2_look_move_object import (
        ObjectApproachConfig,
        ObjectMeasurement,
        aggregate_object_measurements,
        compute_object_final_advance_m,
        plan_next_object_action,
        resolve_final_body_x_m,
    )

    cfg = ObjectApproachConfig()
    assert cfg.final_body_x_m == pytest.approx(0.300, abs=1e-4)
    assert resolve_final_body_x_m("bowl", 0.300) == pytest.approx(0.350, abs=1e-4)
    assert resolve_final_body_x_m("yellow_cube", 0.300) == pytest.approx(0.300, abs=1e-4)
    assert resolve_final_body_x_m("zucchini", 0.300) == pytest.approx(0.300, abs=1e-4)
    bowl_cfg = ObjectApproachConfig(final_body_x_m=resolve_final_body_x_m("bowl", 0.300))
    assert compute_object_final_advance_m(0.680, bowl_cfg) == pytest.approx(0.345, abs=1e-4)

    # 1) 偏角过大先转正
    m_off = ObjectMeasurement("yellow_cube", 0.90, -0.20, 12.5, 0.95, 0.95)
    act = plan_next_object_action(m_off, cfg)
    assert act.kind == "TURN"
    assert act.value == pytest.approx(-12.5, abs=0.1)

    # 2) 对正但过远 -> 一步直进到宽锚点中心 0.67m；远距偏角 >5.5° 先转正
    m_far = ObjectMeasurement("zucchini", 1.05, 0.01, -1.5, 0.90, 1.08)
    act_far = plan_next_object_action(m_far, cfg)
    assert act_far.kind == "FORWARD"
    assert act_far.value == pytest.approx(0.38, abs=1e-3)
    m_far_skew = ObjectMeasurement("zucchini", 1.10, -0.12, 6.2, 0.90, 1.12)
    assert plan_next_object_action(m_far_skew, cfg).kind == "TURN"

    # 3) 命中宽锚点 [0.55, 0.80]m（±6.0° / ±5.5cm 防碗超 200px）-> DONE + 终段精准前推不被 0.48m 截断
    m_anchor = ObjectMeasurement("bowl", 0.660, -0.015, 2.0, 0.96, 0.70)
    act_done = plan_next_object_action(m_anchor, cfg)
    assert act_done.kind == "DONE"
    assert compute_object_final_advance_m(m_anchor.body_x_m, cfg) == pytest.approx(0.375, abs=1e-4)
    m_anchor_wide = ObjectMeasurement("yellow_cube", 0.790, -0.050, 5.5, 0.95, 0.83)
    assert plan_next_object_action(m_anchor_wide, cfg).kind == "DONE"
    assert compute_object_final_advance_m(m_anchor_wide.body_x_m, cfg) == pytest.approx(0.505, abs=1e-4)
    m_bowl_lat = ObjectMeasurement("bowl", 0.680, -0.070, 5.2, 0.95, 0.72)
    assert plan_next_object_action(m_bowl_lat, cfg).kind == "TURN"

    # 4) 过近且歪斜 -> 先转向；过近但已对正 -> 温和倒退回锚点
    m_close = ObjectMeasurement("bowl", 0.50, 0.08, -9.0, 0.92, 0.54)
    assert plan_next_object_action(m_close, cfg).kind == "TURN"
    m_close_aligned = ObjectMeasurement("bowl", 0.52, 0.01, -1.0, 0.92, 0.56)
    assert plan_next_object_action(m_close_aligned, cfg).kind == "REVERSE"

    # 5) 聚合中位数过滤单帧跳点
    agg = aggregate_object_measurements(
        [
            ObjectMeasurement("yellow_cube", 0.65, 0.01, 1.0, 0.95, 0.70),
            ObjectMeasurement("yellow_cube", 0.67, 0.00, 1.5, 0.94, 0.72),
            ObjectMeasurement("yellow_cube", 1.20, 0.15, 9.0, 0.80, 1.25),
        ]
    )
    assert agg is not None
    assert agg.body_x_m == pytest.approx(0.67, abs=1e-3)


def test_map_editor_pgm_roundtrip_and_mission_yaml_update(tmp_path):
    import numpy as np
    from edit_lab_map_and_patrol import (
        apply_brush_circle,
        pixel_to_world,
        read_pgm_p5,
        save_patrol_boundary,
        sha256_file,
        update_mission_yaml_hashes_and_boundary,
        world_to_pixel,
        write_pgm_p5,
    )

    img = np.full((60, 80), 254, dtype=np.uint8)
    apply_brush_circle(img, 30, 20, 3, 0)
    assert int(img[20, 30]) == 0
    pgm = tmp_path / "test.pgm"
    write_pgm_p5(pgm, img)
    loaded = read_pgm_p5(pgm)
    assert np.array_equal(loaded, img)

    # 坐标正反变换互逆
    c, r = world_to_pixel(1.849, -0.216, origin_x=-5.79, origin_y=-6.14, resolution=0.05, height=60)
    wx, wy = pixel_to_world(c, r, origin_x=-5.79, origin_y=-6.14, resolution=0.05, height=60)
    assert wx == pytest.approx(1.849, abs=1e-6)
    assert wy == pytest.approx(-0.216, abs=1e-6)

    # 巡检多边形与 YAML 哈希同步更新
    bjson = tmp_path / "boundary.json"
    pts = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.5), (0.0, 1.5)]
    save_patrol_boundary(bjson, pts)
    myaml = tmp_path / "mission.yaml"
    myaml.write_text(
        "map:\n  occupancy_image_sha256: oldhash\n"
        "patrol:\n  boundary_file: null\n  boundary_sha256: null\n  boundary_area_m2: null\n"
        "  pickup_region:\n    frame_id: map\n    validation: unbounded_full_lab\n    points: []\n",
        encoding="utf-8",
    )
    new_sha = sha256_file(pgm)
    update_mission_yaml_hashes_and_boundary(myaml, pgm_sha256=new_sha, boundary_path=bjson, boundary_points=pts)
    txt = myaml.read_text(encoding="utf-8")
    assert new_sha in txt
    assert str(bjson.resolve()) in txt
    assert "boundary_area_m2: 3.0" in txt
    assert "- [2.0, 1.5]" in txt


def test_piper_pick_handoff_front_and_mission_class_parser():
    from piper_pick_handoff import handoff, verify_pick_result
    from piper_three_object_mission import parse_class_list

    h = handoff("yellow_cube", "front", 1000.0)
    assert h["side"] == "front"
    verify_pick_result(
        {
            "status": "PICK_LIFT_CARRY_HELD",
            "object": "zucchini",
            "target_side": "front",
            "transport_pose_executed": True,
            "automatic_reset": False,
            "automatic_retry": False,
        },
        expected_object="zucchini",
        expected_side="front",
    )
    assert parse_class_list("yellow_cube,zucchini,bowl,yellow_cube") == [
        "yellow_cube",
        "zucchini",
        "bowl",
    ]
    with pytest.raises(ValueError):
        parse_class_list("unknown_item")
def test_soft_stop_converges_smoothly_and_escalates_on_creep():
    from go2_piper_chassis_control import (
        BALANCESTAND_API_ID,
        STANDUP_API_ID,
        STOPMOVE_API_ID,
        soft_stop_to_balance_stand,
    )

    # 1) 正常温和减速：不切 mode=6 锁腿，仅发 STOPMOVE 落回 mode=1 静站
    t = [0.0]
    sent: list[int] = []
    st = [NS(mode=3, gait_type=1, error_code=2, velocity=[0.03, 0.0, 0.0], yaw_speed=0.05, imu_state=NS(gyroscope=[0.0, 0.02, 0.05]))]

    def pub1(api_id, _payload):
        sent.append(api_id)
        if api_id == STOPMOVE_API_ID:
            st[0] = NS(mode=1, gait_type=0, error_code=0, velocity=[0.01, 0.0, 0.0], yaw_speed=0.01, imu_state=NS(gyroscope=[0.0, 0.01, 0.01]))

    def wait1(dt):
        t[0] += dt

    res1 = soft_stop_to_balance_stand(pub1, lambda: (st[0], 0.02), wait1, monotonic_fn=lambda: t[0])
    assert res1["stationary"] is True
    assert res1["final_mode"] == 1
    assert res1["locked_mode6"] is False
    assert res1["escalated_to_lock"] is False
    assert STANDUP_API_ID not in sent

    # 2) 出现持续前溜 (mode=3, vx=0.09) -> 0.35s 看门狗自动升级切 mode=6 锁腿钉死并回 mode=1
    t2 = [0.0]
    sent2: list[int] = []
    st2 = [NS(mode=3, gait_type=1, error_code=2, velocity=[0.09, 0.0, 0.0], yaw_speed=0.02, imu_state=NS(gyroscope=[0.0, 0.03, 0.02]))]

    def pub2(api_id, _payload):
        sent2.append(api_id)
        if api_id == STANDUP_API_ID:
            st2[0] = NS(mode=6, gait_type=0, error_code=0, velocity=[0.0, 0.0, 0.0], yaw_speed=0.0, imu_state=NS(gyroscope=[0.0, 0.0, 0.0]))
        elif api_id == BALANCESTAND_API_ID and st2[0].mode == 6:
            st2[0] = NS(mode=1, gait_type=0, error_code=0, velocity=[0.0, 0.0, 0.0], yaw_speed=0.0, imu_state=NS(gyroscope=[0.0, 0.0, 0.0]))

    def wait2(dt):
        t2[0] += dt

    res2 = soft_stop_to_balance_stand(pub2, lambda: (st2[0], 0.02), wait2, monotonic_fn=lambda: t2[0])
    assert res2["escalated_to_lock"] is True
    assert res2["locked_mode6"] is True
    assert res2["final_mode"] == 1
    assert res2["stationary"] is True
    assert STANDUP_API_ID in sent2

    # 3) 趴卧态 (mode=5) 绝不误拉起
    sent3: list[int] = []
    lying = NS(mode=5, gait_type=0, error_code=0, velocity=[0.0, 0.0, 0.0], yaw_speed=0.0, imu_state=NS(gyroscope=[0.0, 0.0, 0.0]))
    res3 = soft_stop_to_balance_stand(lambda aid, _: sent3.append(aid), lambda: (lying, 0.02), lambda _dt: None)
    assert res3["final_mode"] == 5
    assert STANDUP_API_ID not in sent3 and BALANCESTAND_API_ID not in sent3


def test_fast_chassis_servo_preserves_terminal_precision_and_conservative_env_fallback(monkeypatch):
    from go2_piper_chassis_control import (
        PiperForwardServoConfig,
        PiperReverseServoConfig,
        active_piper_forward_servo_config,
        active_piper_reverse_servo_config,
        compute_piper_forward_servo,
    )

    monkeypatch.delenv("GO2_CONSERVATIVE_CHASSIS_SPEED", raising=False)
    fast_cruise = active_piper_forward_servo_config(blind_final=False)
    fast_blind = active_piper_forward_servo_config(blind_final=True)
    fast_rev = active_piper_reverse_servo_config()

    assert fast_cruise.far_speed_mps > PiperForwardServoConfig().far_speed_mps
    assert fast_cruise.far_speed_mps > fast_blind.far_speed_mps > PiperForwardServoConfig().far_speed_mps
    # 终段 <=6cm 爬行速度与 5mm 停靠裕量必须与原基线 100% 一致，确保零精度损失
    assert fast_cruise.creep_speed_mps == pytest.approx(PiperForwardServoConfig().creep_speed_mps)
    assert fast_blind.creep_speed_mps == pytest.approx(PiperForwardServoConfig().creep_speed_mps)
    assert fast_cruise.stop_margin_m == pytest.approx(PiperForwardServoConfig().stop_margin_m)
    assert fast_rev.gentle_reverse_mps == pytest.approx(PiperReverseServoConfig().gentle_reverse_mps)

    # 踏步超速时依然施加负向阻尼压速，绝不失控前冲
    cmd_vx, _, des_vx, reached = compute_piper_forward_servo(
        remaining_m=0.04,
        measured_vx_mps=0.12,
        sport_mode=3,
        current_yaw_rad=0.0,
        target_yaw_rad=0.0,
        config=fast_cruise,
    )
    assert not reached
    assert des_vx == pytest.approx(0.026)
    assert cmd_vx < -0.05

    # 环境变量一键回退保守基线
    monkeypatch.setenv("GO2_CONSERVATIVE_CHASSIS_SPEED", "1")
    assert active_piper_forward_servo_config(blind_final=False) == PiperForwardServoConfig()
    assert active_piper_forward_servo_config(blind_final=True) == PiperForwardServoConfig()
    assert active_piper_reverse_servo_config() == PiperReverseServoConfig()


def test_front_body_target_tracker_far_weak_confirmation_and_glare_coast():
    from front_object_detector_stream import BodyTargetTracker

    tr = BodyTargetTracker(high_conf=0.50, far_low_conf=0.32, far_min_body_x_m=1.20)
    # 1) 近距低置信度噪点 (<1.2m, conf=0.38) 必须严格拒收
    near_noise = [{
        "class_name": "yellow_cube", "confidence": 0.38,
        "body_x": 0.85, "body_y": 0.05, "body_z": 0.02,
        "bearing_deg": -3.0, "depth_m": 0.92, "mask_pixels": 60,
        "bbox_xyxy": [280, 200, 310, 230], "depth_verified": True,
    }]
    assert tr.update(near_noise, 1.0) == []

    # 2) 远距弱小目标 (body_x=1.85m, conf=0.39) 第1帧暂不输出，第2帧空间一致才确认输出
    far_f1 = [{
        "class_name": "yellow_cube", "confidence": 0.39,
        "body_x": 1.85, "body_y": -0.10, "body_z": 0.02,
        "bearing_deg": 3.1, "depth_m": 1.95, "mask_pixels": 26,
        "bbox_xyxy": [330, 120, 346, 136], "depth_verified": True,
    }]
    assert tr.update(far_f1, 2.0) == []
    far_f2 = [dict(far_f1[0], body_x=1.83, confidence=0.41)]
    out2 = tr.update(far_f2, 2.3)
    assert len(out2) == 1 and out2[0]["class_name"] == "yellow_cube"

    # 3) 第3帧继续命中后，第4帧遭遇反光短暂漏检 (0.20s 内) 自动平滑保活 1 帧，第5帧过期自动清除
    tr.update([dict(far_f1[0], body_x=1.82, confidence=0.55)], 2.6)
    coasted = tr.update([], 2.8)
    assert len(coasted) == 1 and coasted[0].get("coasted") is True
    assert tr.update([], 3.0) == []

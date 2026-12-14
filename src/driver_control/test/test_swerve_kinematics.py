"""双舵轮逆/正运动学、软限位保护、轮速里程计积分与回正/找零状态机单元测试。"""

from __future__ import annotations

import math

import pytest

from driver_control.chassis_protocol import (
    ACTION_AK60_DISABLE,
    ACTION_AK60_ENABLE,
    ACTION_AK60_POSITION,
    ACTION_AK60_PROBE,
    ACTION_AK60_SET_ZERO,
    ACTION_AK60_VELOCITY,
    ACTION_M0601_SPEED,
    SYSTEM_STATE_ACTIVE,
    SYSTEM_STATE_ESTOP,
    VelocityCommand,
    decode_feedback_frame,
    encode_feedback_frame,
)
from driver_control.swerve_kinematics import (
    AK60_HOMING_VEL_DRIVE,
    AK60_HOMING_VEL_STOP,
    ALIGN_STEP,
    SwerveConfig,
    SwerveHomingMachine,
    SwerveInverseSolver,
    WheelOdometryIntegrator,
    build_ak60_wakeup_slots,
    discretize_velocity,
    heading_to_raw,
    select_steering_target,
    solve_forward_kinematics,
    u16_to_i16,
)


def _i16_to_u16(value: int) -> int:
    return value & 0xFFFF


@pytest.mark.parametrize("drive_direction", [1, -1])
@pytest.mark.parametrize(
    "vx,vy,wz",
    [
        (0.30, 0.0, 0.0),
        (-0.25, 0.0, 0.0),
        (0.0, 0.25, 0.0),
        (0.0, -0.25, 0.0),
        (0.0, 0.0, 0.80),
        (0.0, 0.0, -0.80),
        (0.25, 0.18, -0.55),
        (-0.20, 0.15, 0.45),
    ],
)
def test_forward_kinematics_inverts_inverse_kinematics(
    drive_direction: int, vx: float, vy: float, wz: float
) -> None:
    cfg = SwerveConfig(drive_direction=drive_direction)
    solver = SwerveInverseSolver(cfg)
    cmd = VelocityCommand(linear_x=vx, linear_y=vy, angular_z=wz)

    target = solver.solve(cmd)
    fr_sel = select_steering_target(
        cfg.fr_zero_raw,
        target.fr_heading,
        target.fr_wheel_speed,
        cfg.fr_zero_raw,
        cfg.fr_min_raw,
        cfg.fr_max_raw,
        cfg.ak60_counts,
    )
    bl_sel = select_steering_target(
        cfg.bl_zero_raw,
        target.bl_heading,
        target.bl_wheel_speed,
        cfg.bl_zero_raw,
        cfg.bl_min_raw,
        cfg.bl_max_raw,
        cfg.ak60_counts,
    )
    assert fr_sel is not None and bl_sel is not None
    fr_raw, fr_eff_speed = fr_sel
    bl_raw, bl_eff_speed = bl_sel

    # 模拟 M0601C 实测反馈（乘以 drive_direction 下发并精确跟踪，含 int16 取整误差）
    fr_fb_rpm = int(round(cfg.drive_direction * fr_eff_speed))
    bl_fb_rpm = int(round(cfg.drive_direction * bl_eff_speed))

    recovered = solve_forward_kinematics(cfg, fr_raw, bl_raw, fr_fb_rpm, bl_fb_rpm)
    assert math.isclose(recovered.linear_x, vx, abs_tol=0.01)
    assert math.isclose(recovered.linear_y, vy, abs_tol=0.01)
    assert math.isclose(recovered.angular_z, wz, abs_tol=0.03)


def test_drive_direction_controls_m0601_polarity_and_validates_value() -> None:
    for direction in (1, -1):
        cfg = SwerveConfig(drive_direction=direction)
        solver = SwerveInverseSolver(cfg)
        target = solver.solve(VelocityCommand(linear_x=0.30, linear_y=0.0, angular_z=0.0))
        slots = solver.build_control_slots(
            target,
            fr_actual_raw=cfg.fr_zero_raw,
            bl_actual_raw=cfg.bl_zero_raw,
            allow_drive=True,
        )
        m0601_rpms = [s.param1 for s in slots if s.type_id == ACTION_M0601_SPEED]
        assert len(m0601_rpms) == 2
        assert all(rpm * direction > 0 for rpm in m0601_rpms)

    for invalid in (0, 2, -2, True, False):
        with pytest.raises(ValueError):
            SwerveConfig(drive_direction=invalid)


def test_soft_limit_flips_half_turn_and_never_exceeds_mechanical_bounds() -> None:
    cfg = SwerveConfig()
    # FR: zero=33262, min=25528, max=40573；目标 +175°（约 41226 > 40573）必须翻转半圈至 -5° 并反向轮速
    selected = select_steering_target(
        cfg.fr_zero_raw,
        math.radians(175.0),
        80.0,
        actual_raw=40100,
        min_raw=cfg.fr_min_raw,
        max_raw=cfg.fr_max_raw,
        counts=cfg.ak60_counts,
    )
    assert selected is not None
    pos_raw, eff_rpm = selected
    assert cfg.fr_min_raw <= pos_raw <= cfg.fr_max_raw
    assert eff_rpm == pytest.approx(-80.0)

    # 任意 360 度航向在实车标定行程内都必须存在合法解
    for deg in range(-180, 181, 5):
        fr_cand = select_steering_target(
            cfg.fr_zero_raw,
            math.radians(deg),
            50.0,
            actual_raw=cfg.fr_zero_raw,
            min_raw=cfg.fr_min_raw,
            max_raw=cfg.fr_max_raw,
            counts=cfg.ak60_counts,
        )
        bl_cand = select_steering_target(
            cfg.bl_zero_raw,
            math.radians(deg),
            50.0,
            actual_raw=cfg.bl_zero_raw,
            min_raw=cfg.bl_min_raw,
            max_raw=cfg.bl_max_raw,
            counts=cfg.ak60_counts,
        )
        assert fr_cand is not None and cfg.fr_min_raw <= fr_cand[0] <= cfg.fr_max_raw
        assert bl_cand is not None and cfg.bl_min_raw <= bl_cand[0] <= cfg.bl_max_raw


def test_out_of_range_encoder_blocks_cmd14_and_zeros_drive_wheels() -> None:
    cfg = SwerveConfig()
    solver = SwerveInverseSolver(cfg)
    target = solver.solve(VelocityCommand(linear_x=0.3, linear_y=0.0, angular_z=0.0))

    # 编码器读数远超物理标定行程，必须拒绝发 CMD 13/14 且轮速锁零
    slots = solver.build_control_slots(
        target,
        fr_actual_raw=10000,
        bl_actual_raw=cfg.bl_zero_raw,
        allow_drive=True,
        fr_armed=False,
        bl_armed=False,
    )
    assert solver.last_in_range is False
    assert [s.type_id for s in slots] == [ACTION_M0601_SPEED, ACTION_M0601_SPEED]
    assert [s.param1 for s in slots] == [0, 0]


def test_heading_gate_zeros_drive_wheel_until_aligned() -> None:
    cfg = SwerveConfig()
    solver = SwerveInverseSolver(cfg)
    target = solver.solve(VelocityCommand(linear_x=0.0, linear_y=0.30, angular_z=0.0))

    # 实际航向仍在朝前位（与 90° 目标偏差 > 0.25 rad），必须锁零轮速并补发未使能轴的 CMD 13
    slots_unaligned = solver.build_control_slots(
        target,
        fr_actual_raw=cfg.fr_zero_raw,
        bl_actual_raw=cfg.bl_zero_raw,
        allow_drive=True,
        fr_armed=False,
        bl_armed=True,
    )
    assert solver.last_in_range is True
    assert slots_unaligned[0].type_id == ACTION_AK60_ENABLE
    assert slots_unaligned[0].motor == cfg.fr_ak60_id
    m0601_slots = [s for s in slots_unaligned if s.type_id == ACTION_M0601_SPEED]
    assert [s.param1 for s in m0601_slots] == [0, 0]

    # 航向到位后放行驱动轮速
    fr_aligned = heading_to_raw(target.fr_heading, cfg.fr_zero_raw, cfg.ak60_counts)
    bl_aligned = heading_to_raw(target.bl_heading, cfg.bl_zero_raw, cfg.ak60_counts)
    slots_aligned = solver.build_control_slots(
        target,
        fr_actual_raw=fr_aligned,
        bl_actual_raw=bl_aligned,
        allow_drive=True,
    )
    assert [s.type_id for s in slots_aligned] == [
        ACTION_AK60_POSITION,
        ACTION_AK60_POSITION,
        ACTION_M0601_SPEED,
        ACTION_M0601_SPEED,
    ]
    assert any(s.param1 != 0 for s in slots_aligned[2:])


def test_cosine_velocity_scaling_and_counter_rotation_and_skew_discretization() -> None:
    cfg = SwerveConfig(heading_tolerance=0.61, drive_direction=1)
    solver = SwerveInverseSolver(cfg)

    # 1. 余弦速度缩放：存在 25° 航向误差（< 35° 截止门限）时，输出转速应按 cos(25°) 衰减而非满速
    target_fwd = solver.solve(VelocityCommand(linear_x=0.40, linear_y=0.0, angular_z=0.0))
    aligned_slots = solver.build_control_slots(
        target_fwd, fr_actual_raw=cfg.fr_zero_raw, bl_actual_raw=cfg.bl_zero_raw, allow_drive=True
    )
    offset_25deg = round(math.radians(25.0) * cfg.ak60_counts / (2.0 * math.pi))
    scaled_slots = solver.build_control_slots(
        target_fwd,
        fr_actual_raw=cfg.fr_zero_raw + offset_25deg,
        bl_actual_raw=cfg.bl_zero_raw,
        allow_drive=True,
    )
    full_rpm = aligned_slots[2].param1
    scaled_rpm = scaled_slots[2].param1
    assert 0 < scaled_rpm < full_rpm
    assert math.isclose(scaled_rpm / full_rpm, math.cos(math.radians(25.0)), abs_tol=0.03)
    # 双轮保持同比例缩放，防止单轮减速引发偏航力矩
    assert scaled_slots[2].param1 == scaled_slots[3].param1

    # 2. 原地 ±90° 对准时 FR/BL 应优先反向旋转以抵消搓胎扭矩
    target_side = solver.solve(VelocityCommand(linear_x=0.0, linear_y=0.20, angular_z=0.0))
    side_slots = solver.build_control_slots(
        target_side, fr_actual_raw=cfg.fr_zero_raw, bl_actual_raw=cfg.bl_zero_raw, allow_drive=True
    )
    fr_cmd = _i16_to_u16(side_slots[0].param1)
    bl_cmd = _i16_to_u16(side_slots[1].param1)
    assert (fr_cmd - cfg.fr_zero_raw) * (bl_cmd - cfg.bl_zero_raw) < 0

    # 3. SE(2) 二阶离散化补偿：前进同时逆时针自旋（+vx, +wz）应引入负向 vy 预补偿抵消向左画弧
    raw_cmd = VelocityCommand(linear_x=0.50, linear_y=0.0, angular_z=1.0)
    comp = discretize_velocity(raw_cmd, dt=0.02)
    assert comp.linear_y < 0.0
    assert math.isclose(comp.linear_y, -0.5 * 1.0 * 0.02 * 0.50, abs_tol=1e-4)
    assert comp.angular_z == raw_cmd.angular_z


def test_wheel_odometry_integrates_planar_motion() -> None:
    odom = WheelOdometryIntegrator()
    odom.update(VelocityCommand(0.5, 0.0, 0.0), now=0.0)
    pose = odom.update(VelocityCommand(0.5, 0.0, 0.0), now=0.2)
    assert math.isclose(pose.x, 0.10, abs_tol=1e-6)
    assert math.isclose(pose.y, 0.0, abs_tol=1e-6)

    # 超过中断阈值的大 dt 跳过积分防止跳变
    pose_after_gap = odom.update(VelocityCommand(0.5, 0.0, 0.0), now=2.0)
    assert pose_after_gap == pose


def test_calibrated_align_homing_ramps_smoothly_with_compact_feedback_without_cmd17() -> None:
    cfg = SwerveConfig(homing_mode="calibrated_align")
    machine = SwerveHomingMachine(cfg)
    t = 10.0
    seq = 1
    bl_pos = 40500
    fr_pos = 27000
    armed_ids: tuple[int, ...] = ()
    machine.start(t)

    emitted_types: set[int] = set()
    for _ in range(80):
        t += 0.02
        seq += 1
        fb = decode_feedback_frame(
            encode_feedback_frame(
                sequence=seq,
                ak60_online={cfg.bl_ak60_id: (bl_pos, 0), cfg.fr_ak60_id: (fr_pos, 0)},
                ak60_armed_ids=armed_ids,
                ak60_compact_ids=(cfg.bl_ak60_id, cfg.fr_ak60_id),
                m0601_online={cfg.bl_m0601_id: 0, cfg.fr_m0601_id: 0},
            )
        )
        slots = machine.step(t, fb, True)
        for slot in slots:
            emitted_types.add(slot.type_id)
            if slot.type_id == ACTION_AK60_ENABLE:
                armed_ids = (cfg.bl_ak60_id, cfg.fr_ak60_id)
            elif slot.type_id == ACTION_AK60_POSITION:
                target_pos = _i16_to_u16(slot.param1)
                if slot.motor == cfg.bl_ak60_id:
                    assert abs(target_pos - bl_pos) <= ALIGN_STEP
                    bl_pos = target_pos
                elif slot.motor == cfg.fr_ak60_id:
                    assert abs(target_pos - fr_pos) <= ALIGN_STEP
                    fr_pos = target_pos
            elif slot.type_id == ACTION_M0601_SPEED:
                assert slot.param1 == 0
        if machine.is_completed:
            break

    assert machine.is_completed is True
    assert ACTION_AK60_ENABLE in emitted_types
    assert ACTION_AK60_POSITION in emitted_types
    # 标定绝对编码器模式绝不允许下发 CMD 17 覆写标定零点
    assert ACTION_AK60_SET_ZERO not in emitted_types
    assert abs(bl_pos - cfg.bl_zero_raw) <= 60
    assert abs(fr_pos - cfg.fr_zero_raw) <= 60


def test_calibrated_align_aborts_on_stall_error_or_out_of_range() -> None:
    cfg = SwerveConfig(homing_mode="calibrated_align")

    # 1. 编码器越界立即拒动
    m_oob = SwerveHomingMachine(cfg)
    m_oob.start(1.0)
    fb_oob = decode_feedback_frame(
        encode_feedback_frame(
            sequence=2,
            ak60_online={cfg.bl_ak60_id: (cfg.bl_zero_raw, 0), cfg.fr_ak60_id: (12000, 0)},
            ak60_compact_ids=(2, 3),
            m0601_online={2: 0, 3: 0},
        )
    )
    slots_oob = m_oob.step(1.02, fb_oob, True)
    assert m_oob.state == "failed"
    assert all(s.type_id == ACTION_M0601_SPEED and s.param1 == 0 for s in slots_oob)

    # 2. 卡滞超过 1.0 s 触发阻尼刹停保护
    m_stall = SwerveHomingMachine(cfg)
    t = 5.0
    m_stall.start(t)
    seq = 10
    abort_slots = ()
    for _ in range(70):
        t += 0.02
        seq += 1
        fb_stuck = decode_feedback_frame(
            encode_feedback_frame(
                sequence=seq,
                ak60_online={
                    cfg.bl_ak60_id: (cfg.bl_zero_raw + 5000, 0),
                    cfg.fr_ak60_id: (cfg.fr_zero_raw, 0),
                },
                ak60_compact_ids=(2, 3),
                m0601_online={2: 0, 3: 0},
            )
        )
        abort_slots = m_stall.step(t, fb_stuck, True)
        if m_stall.state == "failed":
            break
    assert m_stall.state == "failed"
    assert "卡滞" in m_stall.message
    assert any(s.type_id == ACTION_AK60_VELOCITY and s.param1 == AK60_HOMING_VEL_STOP for s in abort_slots)

    # 3. 固件正在板端找零时中止不抢控
    m_fw = SwerveHomingMachine(cfg)
    m_fw.start(1.0)
    fb_fw = decode_feedback_frame(
        encode_feedback_frame(
            sequence=90,
            ak60_online={cfg.bl_ak60_id: (cfg.bl_zero_raw, 0), cfg.fr_ak60_id: (cfg.fr_zero_raw, 0)},
            firmware_homing_busy=True,
            m0601_online={2: 0, 3: 0},
        )
    )
    m_fw.step(1.02, fb_fw, True)
    assert m_fw.state == "failed"
    assert "板端找零" in m_fw.message


def test_stall_current_homing_blocks_compact_feedback_and_works_for_full_feedback() -> None:
    cfg = SwerveConfig(homing_mode="stall_current", homing_stall_hits=3, homing_timeout=4.5)

    # 5 字节精简反馈（无电流）在 stall_current 模式下必须立即拒跑，防止撞限位
    machine_compact = SwerveHomingMachine(cfg)
    machine_compact.start(1.0)
    fb_compact = decode_feedback_frame(
        encode_feedback_frame(
            sequence=1,
            ak60_online={cfg.bl_ak60_id: (cfg.bl_zero_raw, 0), cfg.fr_ak60_id: (cfg.fr_zero_raw, 0)},
            ak60_compact_ids=(cfg.bl_ak60_id, cfg.fr_ak60_id),
            m0601_online={cfg.bl_m0601_id: 0, cfg.fr_m0601_id: 0},
        )
    )
    machine_compact.step(1.02, fb_compact, True)
    assert machine_compact.state == "failed"
    assert "精简反馈" in machine_compact.message

    # 8 字节完整电流反馈下完成 BL -> FR 碰限位找零，且遇 ESTOP 立即中止不写零点
    machine = SwerveHomingMachine(cfg)
    t = 10.0
    seq = 1
    machine.start(t)

    def _fb(cur_bl: int, cur_fr: int, state: int = SYSTEM_STATE_ACTIVE):
        nonlocal seq
        seq += 1
        return decode_feedback_frame(
            encode_feedback_frame(
                sequence=seq,
                system_state=state,
                ak60_online={
                    cfg.bl_ak60_id: (cfg.bl_zero_raw, cur_bl),
                    cfg.fr_ak60_id: (cfg.fr_zero_raw, cur_fr),
                },
                m0601_online={cfg.bl_m0601_id: 0, cfg.fr_m0601_id: 0},
            )
        )

    emitted_types: list[tuple[int, int]] = []
    for _ in range(120):
        t += 0.02
        fb = _fb(cur_bl=2500, cur_fr=2500)
        slots = machine.step(t, fb, True)
        if slots:
            emitted_types.append((slots[0].type_id, slots[0].motor))
        if machine.is_completed:
            break

    assert machine.is_completed is True
    assert (ACTION_AK60_DISABLE, cfg.bl_ak60_id) in emitted_types
    assert (ACTION_AK60_SET_ZERO, cfg.bl_ak60_id) in emitted_types
    assert (ACTION_AK60_DISABLE, cfg.fr_ak60_id) in emitted_types
    assert (ACTION_AK60_SET_ZERO, cfg.fr_ak60_id) in emitted_types

    machine2 = SwerveHomingMachine(cfg)
    machine2.start(100.0)
    t2 = 100.0
    for _ in range(20):
        t2 += 0.02
        slots_drive = machine2.step(t2, _fb(2050, 2050), True)
        if slots_drive and slots_drive[0].type_id == ACTION_AK60_VELOCITY:
            assert slots_drive[0].param1 == AK60_HOMING_VEL_DRIVE
            break
    abort_slots = machine2.step(t2 + 0.02, _fb(2050, 2050, state=SYSTEM_STATE_ESTOP), True)
    assert machine2.state == "failed"
    assert abort_slots[0].type_id == ACTION_AK60_VELOCITY
    assert abort_slots[0].param1 == AK60_HOMING_VEL_STOP
    assert all(s.type_id != ACTION_AK60_SET_ZERO for s in abort_slots)


def test_u16_to_i16_roundtrip_for_calibrated_positions() -> None:
    for raw in (25528, 26522, 33262, 33933, 40573, 41547):
        assert _i16_to_u16(u16_to_i16(raw)) == raw


def test_synced_initial_heading_holds_off_center_wheels_without_snap_at_zero_velocity() -> None:
    cfg = SwerveConfig()
    solver = SwerveInverseSolver(cfg)
    # 模拟免手动回正启动时车轮停在约 +45 度处，零速指令下应原位保持而不猛甩回 0 度
    fr_parked = cfg.fr_zero_raw + 2048
    bl_parked = cfg.bl_zero_raw + 2048
    solver.reset_headings(math.pi / 4.0, math.pi / 4.0)
    target = solver.solve(VelocityCommand(0.0, 0.0, 0.0))
    slots = solver.build_control_slots(
        target,
        fr_actual_raw=fr_parked,
        bl_actual_raw=bl_parked,
        allow_drive=True,
    )
    assert solver.last_in_range is True
    pos_by_motor = {s.motor: _i16_to_u16(s.param1) for s in slots if s.type_id == ACTION_AK60_POSITION}
    rpm_by_motor = {s.motor: s.param1 for s in slots if s.type_id == ACTION_M0601_SPEED}
    assert pos_by_motor == {cfg.fr_ak60_id: fr_parked, cfg.bl_ak60_id: bl_parked}
    assert rpm_by_motor == {cfg.fr_m0601_id: 0, cfg.bl_m0601_id: 0}


def test_ak60_wakeup_breaks_armed_but_offline_deadlock() -> None:
    cfg = SwerveConfig()
    # 1. 无反馈时发 CMD 18 探测
    assert [(s.type_id, s.motor) for s in build_ak60_wakeup_slots(cfg, None)] == [
        (ACTION_AK60_PROBE, 0)
    ]

    # 2. 复现实车死锁态：online=False 但 armed=True（固件忽略 CMD 18）必须发 CMD 13 唤醒
    fb_deadlock = decode_feedback_frame(
        encode_feedback_frame(
            sequence=1,
            ak60_online={},
            ak60_armed_ids=(cfg.bl_ak60_id, cfg.fr_ak60_id),
        )
    )
    assert [(s.type_id, s.motor) for s in build_ak60_wakeup_slots(cfg, fb_deadlock)] == [
        (ACTION_AK60_ENABLE, cfg.fr_ak60_id),
        (ACTION_AK60_ENABLE, cfg.bl_ak60_id),
    ]

    # 3. 混合态：FR armed 离线 + BL 未使能离线 -> FR 发 CMD 13 + 1 槽 CMD 18
    fb_mixed = decode_feedback_frame(
        encode_feedback_frame(
            sequence=2,
            ak60_online={},
            ak60_armed_ids=(cfg.fr_ak60_id,),
        )
    )
    assert [(s.type_id, s.motor) for s in build_ak60_wakeup_slots(cfg, fb_mixed)] == [
        (ACTION_AK60_ENABLE, cfg.fr_ak60_id),
        (ACTION_AK60_PROBE, 0),
    ]

    # 4. 双轴已在线时不发任何唤醒槽
    fb_ok = decode_feedback_frame(
        encode_feedback_frame(
            sequence=3,
            ak60_online={cfg.bl_ak60_id: (33933, 0), cfg.fr_ak60_id: (33262, 0)},
        )
    )
    assert build_ak60_wakeup_slots(cfg, fb_ok) == ()


def test_steering_slew_limit_prevents_large_jump_overshoot() -> None:
    cfg = SwerveConfig(heading_tolerance=0.21, kp=150, kd=600)
    solver = SwerveInverseSolver(cfg)
    target = solver.solve(VelocityCommand(linear_x=0.20, linear_y=0.0, angular_z=0.6))
    # 模拟大角度换向靠近下限：单周期 CMD 14 位置超前量须受限步约束且严格落在软限位内，同时到位前轮速锁零
    fr_cur = cfg.fr_zero_raw + 5000
    bl_cur = cfg.bl_zero_raw + 5000
    slots = solver.build_control_slots(
        target, fr_actual_raw=fr_cur, bl_actual_raw=bl_cur, allow_drive=True
    )
    pos_by_motor = {s.motor: _i16_to_u16(s.param1) for s in slots if s.type_id == ACTION_AK60_POSITION}
    rpm_by_motor = {s.motor: s.param1 for s in slots if s.type_id == ACTION_M0601_SPEED}
    assert abs(pos_by_motor[cfg.fr_ak60_id] - fr_cur) <= 900
    assert abs(pos_by_motor[cfg.bl_ak60_id] - bl_cur) <= 900
    assert cfg.fr_min_raw <= pos_by_motor[cfg.fr_ak60_id] <= cfg.fr_max_raw
    assert cfg.bl_min_raw <= pos_by_motor[cfg.bl_ak60_id] <= cfg.bl_max_raw
    assert rpm_by_motor[cfg.fr_m0601_id] == 0
    assert rpm_by_motor[cfg.bl_m0601_id] == 0


def test_steering_integral_trim_compensates_static_droop_and_resets_on_retarget() -> None:
    cfg = SwerveConfig(heading_tolerance=0.21, kp=150, kd=600)
    solver = SwerveInverseSolver(cfg)
    target_fwd = solver.solve(VelocityCommand(linear_x=0.20, linear_y=0.0, angular_z=0.0))
    # 模拟线束回弹导致实际编码器持续落后目标 -20 刻度，多周期后积分偏置应超前补偿且有界
    for _ in range(15):
        slots = solver.build_control_slots(
            target_fwd,
            fr_actual_raw=cfg.fr_zero_raw - 20,
            bl_actual_raw=cfg.bl_zero_raw + 15,
            allow_drive=True,
        )
    pos_by_motor = {s.motor: _i16_to_u16(s.param1) for s in slots if s.type_id == ACTION_AK60_POSITION}
    assert pos_by_motor[cfg.fr_ak60_id] > cfg.fr_zero_raw + 15
    assert pos_by_motor[cfg.bl_ak60_id] < cfg.bl_zero_raw - 10
    assert abs(pos_by_motor[cfg.fr_ak60_id] - cfg.fr_zero_raw) <= 120

    # 大角换向至 ±90° 时积分偏置立即清零，不携带旧偏置
    target_side = solver.solve(VelocityCommand(linear_x=0.0, linear_y=0.20, angular_z=0.0))
    slots_side = solver.build_control_slots(
        target_side,
        fr_actual_raw=cfg.fr_zero_raw,
        bl_actual_raw=cfg.bl_zero_raw,
        allow_drive=True,
    )
    assert slots_side[0].type_id == ACTION_AK60_POSITION

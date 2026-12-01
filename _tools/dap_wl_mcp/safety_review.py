"""Small source checks for the current board project."""

import re

from board import ROOT


def inspect_safety():
    cache = {}
    checks = []

    def source(name):
        if name not in cache:
            path = ROOT / name
            cache[name] = path.read_text(encoding="utf-8-sig", errors="replace") if path.is_file() else ""
        return cache[name]

    def add(name, path, pattern, detail, *, stronger_check=True):
        hit = re.search(pattern, source(path), re.S | re.M)
        checks.append({
            "check": name,
            "status": "pattern_found" if hit and stronger_check else "needs_review",
            "file": str(ROOT / path),
            "line": source(path).count("\n", 0, hit.start()) + 1 if hit else None,
            "detail": detail,
        })

    control = "Core/Src/chassis_control.c"
    main = "Core/Src/main.c"
    interlock = "Core/Inc/motor_interlock.h"
    interrupts = "Core/Src/stm32h7xx_it.c"
    pitch = "Core/Src/pitch_motor.c"
    add("boot_power_default", main,
        r"HAL_GPIO_WritePin\(GPIOC,\s*Power_OUT2_EN_Pin\s*\|\s*Power_OUT1_EN_Pin,\s*GPIO_PIN_RESET\)",
        "检查两路板载 XT30 是否默认关闭。")
    add("hl_cut_and_fault_lock", control,
        r"if\s*\(mode\s*==\s*VISION_REMOTE_SWITCH_HL\)\s*\{\s*MotorPower_Cut\(\);",
        "检查 HL 分支关断动力，以及故障后是否回到锁定状态。",
        stronger_check="MotorInterlock_Lock(&state->motor_interlock)" in source(control))
    add("deliberate_rearm", interlock,
        r"state->phase\s*==\s*MOTOR_HL_ACKNOWLEDGED\s*&&\s*neutral",
        "检查 HL 确认、回中、动力等待和反馈就绪的序列。",
        stronger_check="MOTOR_POWER_SETTLE_MS" in source(interlock) and
                       "feedback_ok" in source(interlock))
    add("fatal_fault_cut", interrupts, r"void HardFault_Handler\(",
        "检查 NMI、HardFault、MemManage、BusFault、UsageFault 的关断路径。",
        stronger_check=all(
            re.search(rf"void {name}\(void\)\s*\{{[^}}]*MotorPower_Cut\(\);", source(interrupts))
            for name in ("NMI_Handler", "HardFault_Handler", "MemManage_Handler",
                         "BusFault_Handler", "UsageFault_Handler")
        ))
    add("iwdg_and_control_gap", control, r"LL_IWDG_Enable\(IWDG1\)",
        "检查独立看门狗与控制周期超时，时限和复位后的电源行为需离线和实机验证。",
        stronger_check="interval >= CHASSIS_CONTROL_GAP_MS" in source(control) and
                       "LL_IWDG_ReloadCounter(IWDG1)" in source(control))
    add("can2_receive_buffer", pitch, r"uint8_t\s+data\[64\]",
        "检查 HAL 依据 DLC 复制之前，调用侧已分配至多 64 字节的缓冲。")
    add("pitch_thermal_and_current_trip", control, r"pitch_fb->(?:temp_c|current)",
        "检查温度、电流是否实际参与故障停机。单纯读取反馈不能证明有保护。",
        stronger_check=all(key in source(control) for key in ("pitch_fb->temp_c", "pitch_fb->current")))
    add("yaw_travel", control, r"\bVISION_YAW_TRAVEL_RAD\b",
        "核查 Yaw 绝对行程限制是否接入运行路径，并按机架、滑环和线束核实。")
    add("pitch_relative_travel", control, r"enc_pitch_rad\s*(?:<=|>=)\s*VISION_PITCH_",
        "核查 Pitch 是否用相对机架的编码器角度实施机械限位。")
    return {
        "scope": "本仓库的静态模式检查",
        "checks": checks,
        "needs_review_count": sum(item["status"] == "needs_review" for item in checks),
        "physical_validation": "软件检查看不出接线短路、MOSFET 损坏或供电尖峰。",
    }

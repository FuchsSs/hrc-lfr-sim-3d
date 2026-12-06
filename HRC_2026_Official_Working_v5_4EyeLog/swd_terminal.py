#!/usr/bin/env python3
"""Interactive SWD Terminal for STM32 Blue Pill (no USB-TTL needed).
Commands:
  s + Enter          : START robot (controller_start)
  x + Enter          : STOP robot  (controller_stop -> Short-Brake & IDLE)
  z + Enter          : ZERO encoders
  spd <pwm%>         : Set base_pwm live (5..50% commanded)
  r/rl/rr [pwm] [cpr]: 1-rev wheel test (default 10% / 808 ticks)
  tl/tr [deg] [pwm]  : Pivot Left / Right test (default 90 deg / 12%)
  q + Enter          : STOP robot & quit
Live telemetry is printed every ~0.35s and saved to motor_tune_log.csv.
"""

import csv
import os
import select
import subprocess
import sys
import time

ELF = "/home/fuchs/Documents/HRC_LINE_FOLLOWER/HRC_2026_BluePill_newBt4pc0de_v2/HRC/firmware_bluepill_f103c8/.pio/build/line_run_64k/firmware.elf"
NM = "/home/fuchs/.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm"
OOCD = "/home/fuchs/.platformio/packages/tool-openocd/bin/openocd"
OSCR = "/home/fuchs/.platformio/packages/tool-openocd/openocd/scripts"
LOG_CSV = "/home/fuchs/Documents/HRC_LINE_FOLLOWER/motor_tune_log.csv"


def find_addr(sym):
    out = subprocess.check_output([NM, ELF], text=True)
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[2] == sym:
            return "0x" + parts[0]
    raise RuntimeError(f"Symbol not found: {sym}")


def oocd_cmd(cmds):
    args = [
        OOCD, "-s", OSCR,
        "-f", "interface/stlink.cfg",
        "-f", "target/stm32f1x.cfg",
        "-c", f"adapter speed 50; init; {cmds}; exit",
    ]
    subprocess.run(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)


def read_tel(addr_tel):
    tmp = "/tmp/swd_tel.bin"
    oocd_cmd(f"halt; dump_image {tmp} {addr_tel} 160; resume")
    if not os.path.exists(tmp):
        return ""
    raw = open(tmp, "rb").read().split(b"\x00", 1)[0]
    return raw.decode(errors="replace").strip()


def send_cmd(addr_cmd, val):
    oocd_cmd(f"halt; mww {addr_cmd} {val}; resume")


TEST_STATES = {
    "REV_RUN", "REV_DONE", "REV_STOP", "REV_TOUT",
    "TURN_RUN", "TURN_L_OK", "TURN_R_OK", "TURN_STOP", "TURN_TOUT",
    "WPID_OK", "WPID_STOP",
}


def safe_int(kv, key, default=0):
    try:
        return int(kv.get(key, default))
    except (ValueError, TypeError):
        return default


def parse_tel(line):
    if "|" not in line:
        return None
    parts = line.split("|")
    kv = {}
    state = parts[0]
    for p in parts[1:]:
        if "=" in p:
            k, v = p.split("=", 1)
            kv[k] = v
    if "d" not in kv:
        return None
    return state, kv


def wait_for_result(addr_tel, addr_cmd, target_states, timeout_s=6.5):
    deadline = time.time() + timeout_s
    quit_requested = False
    while time.time() < deadline:
        r, _, _ = select.select([sys.stdin], [], [], 0.40)
        if r:
            raw = sys.stdin.readline().strip().lower()
            if raw in ("x", "q"):
                send_cmd(addr_cmd, 2)
                print("\n>>> [ABORT] Da gui lenh DUNG KHAN CAP!")
                if raw == "q":
                    quit_requested = True
        line = read_tel(addr_tel)
        parsed = parse_tel(line)
        if parsed and parsed[0] in target_states:
            return parsed, quit_requested
    return None, quit_requested


def main():
    addr_cmd = find_addr("g_swd_cmd")
    addr_pwm = find_addr("g_swd_pwm")
    addr_cpr = find_addr("g_swd_cpr")
    addr_deg = find_addr("g_swd_deg")
    addr_arg = find_addr("g_swd_arg")
    addr_tel = find_addr("g_swd_tel")
    print("============================================================")
    print("  HRC 2026 - SWD TERMINAL DIEU KHIEN & HIEU CHUAN LIVE")
    print("  [s] / [x] / [z]        = START / STOP (xem mat) / ZERO enc")
    print("  [spd <5..50>]          = Doi base_pwm (VD: spd 12)")
    print("  [kp <0..40>]           = Doi Kp live  (VD: kp 12.5)")
    print("  [kd <0..40>]           = Doi Kd live  (VD: kd 6.0)")
    print("  [piv <8..45>]          = Doi toc do xoay goc (VD: piv 16)")
    print("  [inv] / [fin]          = Dao logic cam bien / Bat-tat dung Finish")
    print("  [wtest [pwm%]]         = Test PID toc do 2 banh 2.5s (VD: wtest 10)")
    print("  [wkp <v>] [wki <v>]    = Chinh PI banh live (mac dinh: 0.08 / 0.80)")
    print("  [wpid]                 = Bat/tat PID vong kin 2 banh")
    print("  [r/rl/rr] [tl/tr] [q]  = Test 1 vong / quay goc / thoat")
    print(f"  Log luu tai: {LOG_CSV}")
    print("============================================================")

    f_csv = open(LOG_CSV, "w", newline="", encoding="utf-8")
    writer = csv.writer(f_csv)
    writer.writerow(["time_s", "state", "raw", "sensors", "err", "hint", "pwm_L_pct", "pwm_R_pct", "dist_mm", "params"])
    t0 = time.time()

    try:
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.35)
            if r:
                raw_cmd = sys.stdin.readline().strip()
                parts_c = raw_cmd.lower().split()
                cmd = parts_c[0] if parts_c else ""
                if cmd == "s":
                    send_cmd(addr_cmd, 1)
                    print("\n>>> [START] Robot dang chay!")
                elif cmd == "x":
                    send_cmd(addr_cmd, 2)
                    print("\n>>> [STOP] Da dung robot!")
                elif cmd == "z":
                    send_cmd(addr_cmd, 3)
                    print("\n>>> [ZERO] Da reset encoder = 0!")
                elif cmd == "spd":
                    if len(parts_c) < 2:
                        print("\n>>> Cu phap: spd <pwm%> (VD: spd 10 -> ~23% PWM that)")
                    else:
                        try:
                            pwm_val = max(5, min(50, int(parts_c[1])))
                        except ValueError:
                            print("\n>>> Loi: pwm phai la so nguyen (5..50).")
                            continue
                        oocd_cmd(f"halt; mww {addr_pwm} {pwm_val}; mww {addr_cmd} 9; resume")
                        real_pwm = 15.0 + pwm_val * (78.0 - 15.0) / 78.0
                        print(f"\n>>> [SPEED] base_pwm = {pwm_val}% lenh (~{real_pwm:.1f}% PWM that)")
                elif cmd in ("kp", "kd"):
                    if len(parts_c) < 2:
                        print(f"\n>>> Cu phap: {cmd} <gia tri> (VD: {cmd} 12.5)")
                    else:
                        try:
                            val = max(0.0, min(40.0, float(parts_c[1])))
                        except ValueError:
                            print(f"\n>>> Loi: {cmd} phai la so (0..40).")
                            continue
                        code = 10 if cmd == "kp" else 11
                        oocd_cmd(f"halt; mww {addr_arg} {int(round(val * 10))}; mww {addr_cmd} {code}; resume")
                        print(f"\n>>> [{cmd.upper()}] = {val:.1f}")
                elif cmd == "piv":
                    if len(parts_c) < 2:
                        print("\n>>> Cu phap: piv <8..45> (VD: piv 16)")
                    else:
                        try:
                            val = max(8, min(45, int(parts_c[1])))
                        except ValueError:
                            print("\n>>> Loi: piv phai la so nguyen (8..45).")
                            continue
                        oocd_cmd(f"halt; mww {addr_arg} {val}; mww {addr_cmd} 12; resume")
                        print(f"\n>>> [PIVOT] pivot_pwm = {val}%")
                elif cmd == "inv":
                    send_cmd(addr_cmd, 13)
                    print("\n>>> [INV] Da dao logic cam bien line_active_high!")
                elif cmd == "fin":
                    send_cmd(addr_cmd, 14)
                    print("\n>>> [FIN] Da bat/tat dung tai vach dich 11111!")
                elif cmd == "wtest":
                    try:
                        pwm_val = int(parts_c[1]) if len(parts_c) >= 2 else 10
                    except ValueError:
                        print("\n>>> Cu phap: wtest <5..40> (VD: wtest 10)")
                        continue
                    pwm_val = max(5, min(40, pwm_val))
                    oocd_cmd(f"halt; mwb {addr_tel} 0; mww {addr_pwm} {pwm_val}; mww {addr_cmd} 15; resume")
                    print(f"\n>>> [WPID] Dang chay thu PID 2 banh o {pwm_val}% trong 2.5s... [nhan x de dung]")
                    res, quit_req = wait_for_result(addr_tel, addr_cmd, ("WPID_OK", "WPID_STOP"), timeout_s=5.0)
                    if res:
                        st, kv = res
                        print(
                            f">>> [{st}] target={kv.get('e','0')} RPM | "
                            f"rpmL={kv.get('rpmL','0')} rpmR={kv.get('rpmR','0')} | "
                            f"realPWM L={safe_int(kv,'L')/10.0:.1f}% R={safe_int(kv,'R')/10.0:.1f}% | "
                            f"diff_ticks(L-R)={kv.get('d','0')} (L,R={kv.get('p','')})"
                        )
                    else:
                        print(">>> [TIMEOUT] Khong nhan duoc ket qua WPID tu STM32.")
                    if quit_req:
                        break
                elif cmd in ("wkp", "wki"):
                    if len(parts_c) < 2:
                        print(f"\n>>> Cu phap: {cmd} <so thuc> (VD: wkp 0.08, wki 0.80)")
                    else:
                        try:
                            val = float(parts_c[1])
                        except ValueError:
                            print(f"\n>>> Loi: {cmd} phai la so thuc.")
                            continue
                        code = 16 if cmd == "wkp" else 17
                        oocd_cmd(f"halt; mww {addr_arg} {int(round(val * 100))}; mww {addr_cmd} {code}; resume")
                        print(f"\n>>> [{cmd.upper()}] = {val:.2f}")
                elif cmd == "wpid":
                    send_cmd(addr_cmd, 18)
                    print("\n>>> [WPID] Da bat/tat PID vong kin 2 banh!")
                elif cmd in ("r", "rl", "rr"):
                    try:
                        pwm_val = int(parts_c[1]) if len(parts_c) >= 2 else 10
                        cpr_val = int(parts_c[2]) if len(parts_c) >= 3 else 808
                    except ValueError:
                        print("\n>>> Loi: tham so phai la so nguyen. VD: rl 25 808")
                        continue
                    pwm_val = max(5, min(65, pwm_val))
                    cpr_val = max(51, min(50000, cpr_val))
                    code = 4 if cmd == "r" else (5 if cmd == "rl" else 6)
                    oocd_cmd(
                        f"halt; mwb {addr_tel} 0; mww {addr_pwm} {pwm_val}; "
                        f"mww {addr_cpr} {cpr_val}; mww {addr_cmd} {code}; resume"
                    )
                    print(f"\n>>> [1-REV] Dang quay {cmd.upper()} o {pwm_val}% lenh (muc tieu {cpr_val} xung)... [nhan x de dung]")
                    res, quit_req = wait_for_result(
                        addr_tel, addr_cmd, ("REV_DONE", "REV_STOP", "REV_TOUT"), timeout_s=6.0
                    )
                    if res:
                        st, kv = res
                        print(
                            f">>> [{st}] ticks L={kv.get('rpmL','0')} R={kv.get('rpmR','0')} "
                            f"| d={kv.get('d','0')}mm | target={kv.get('R','0')} ticks"
                        )
                    else:
                        print(">>> [TIMEOUT] Khong nhan duoc ket qua 1-REV tu STM32.")
                    if quit_req:
                        print("\n>>> Da dung robot va thoat.")
                        break
                elif cmd in ("tl", "tr"):
                    try:
                        deg_val = int(parts_c[1]) if len(parts_c) >= 2 else 90
                        pwm_val = int(parts_c[2]) if len(parts_c) >= 3 else 12
                    except ValueError:
                        print("\n>>> Loi: tham so phai la so nguyen. VD: tl 90 12")
                        continue
                    deg_val = max(5, min(720, deg_val))
                    pwm_val = max(5, min(50, pwm_val))
                    code = 7 if cmd == "tl" else 8
                    dir_str = "TRAI (CCW)" if cmd == "tl" else "PHAI (CW)"
                    oocd_cmd(
                        f"halt; mwb {addr_tel} 0; mww {addr_deg} {deg_val}; "
                        f"mww {addr_pwm} {pwm_val}; mww {addr_cmd} {code}; resume"
                    )
                    print(f"\n>>> [TURN] Dang quay {dir_str} {deg_val} do o {pwm_val}% lenh... [nhan x de dung]")
                    res, quit_req = wait_for_result(
                        addr_tel, addr_cmd, ("TURN_L_OK", "TURN_R_OK", "TURN_STOP", "TURN_TOUT"), timeout_s=7.5
                    )
                    if res:
                        st, kv = res
                        yaw_f = safe_int(kv, "err") / 100.0
                        tgt_f = safe_int(kv, "R") / 10.0
                        pwm_f = safe_int(kv, "L") / 10.0
                        trk = kv.get("d", "135")
                        print(
                            f">>> [{st}] target={tgt_f:.1f} deg | enc_yaw={yaw_f:+.2f} deg | "
                            f"ticks L={kv.get('rpmL','0')} R={kv.get('rpmR','0')} | PWM={pwm_f:.1f}% | track={trk}mm"
                        )
                        if st == "TURN_TOUT":
                            print("    [CANH BAO] Het thoi gian 6s chua quay du goc -> thu tang PWM (VD: tl 90 15).")
                        else:
                            print("    (Neu quay thuc te THIEU goc -> tang ROBOT_TRACK_WIDTH_MM; DU goc -> giam)")
                    else:
                        print(">>> [TIMEOUT] Khong nhan duoc ket qua TURN tu STM32.")
                    if quit_req:
                        print("\n>>> Da dung robot va thoat.")
                        break
                elif cmd == "q":
                    send_cmd(addr_cmd, 2)
                    print("\n>>> Da dung robot va thoat.")
                    break

            line = read_tel(addr_tel)
            parsed = parse_tel(line)
            if parsed and parsed[0] not in TEST_STATES:
                state, kv = parsed
                raw_bits = kv.get("RAW", "-----")
                s_bits = kv.get("S", "00000")
                err_f = safe_int(kv, "e", safe_int(kv, "err")) / 100.0
                hint = kv.get("H", "-")
                pl_f = safe_int(kv, "L") / 10.0
                pr_f = safe_int(kv, "R") / 10.0
                d = kv.get("d", "0")
                p_str = kv.get("p", "")
                dt = time.time() - t0
                print(
                    f"[{dt:6.1f}s] {state:<10} RAW=[{raw_bits}] S=[{s_bits}] e={err_f:+5.2f} H={hint} | "
                    f"L={pl_f:+5.1f}% R={pr_f:+5.1f}% | d={d}mm | {p_str}"
                )
                writer.writerow([f"{dt:.2f}", state, raw_bits, s_bits, f"{err_f:.2f}", hint, f"{pl_f:.1f}", f"{pr_f:.1f}", d, p_str])
                f_csv.flush()
    finally:
        f_csv.close()


if __name__ == "__main__":
    main()

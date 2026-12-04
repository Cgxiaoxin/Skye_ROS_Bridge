#!/usr/bin/env python3
"""扫描左臂（ARM0）各轴传感器：读 SensorVersion / SensorSerial，看哪些轴有响应。

须先停 skye_robot_driver（同一控制器只能一个 SDK link）。
"""
import ctypes
import os
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SDK = str(REPO_ROOT / "third_party/gento_sdk/lib/x86_64/libGentoSDK.so")
IP = (6, 6, 7, 190)
AXES = range(8)


def main():
    if not os.path.isfile(SDK):
        print("找不到", SDK)
        return 1
    sdk = ctypes.CDLL(SDK)

    sdk.FX_L1_System_Link.argtypes = [ctypes.c_ubyte] * 4 + [ctypes.c_uint]
    sdk.FX_L1_System_Link.restype = ctypes.c_int
    sdk.FX_L1_System_Unlink.argtypes = []
    sdk.FX_L1_System_Unlink.restype = ctypes.c_int

    for fn in (
        "FX_L0_Arm0_State_GetSensorVersion",
        "FX_L0_Arm0_State_GetSensorSerial",
        "FX_L0_Arm0_State_GetServoVersion",
    ):
        f = getattr(sdk, fn)
        if fn.endswith("ServoVersion"):
            f.argtypes = [ctypes.c_int, ctypes.c_char_p]
        else:
            f.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
        f.restype = ctypes.c_int

    ret = sdk.FX_L1_System_Link(*IP, 2)
    if ret < 0:
        print(f"link 失败 {ret}。先停 skye_robot_driver: pkill -f skye_robot_driver")
        return 1
    print(f"link ok delay={ret}ms")

    n_ok = 0
    print(f"{'axis':>4}  {'ver_ret':>7}  {'version':>10}  {'ser_ret':>7}  {'serial':>12}")
    for ax in AXES:
        ver = ctypes.c_int(-1)
        ser = ctypes.c_int(-1)
        rv = sdk.FX_L0_Arm0_State_GetSensorVersion(ax, ctypes.byref(ver))
        rs = sdk.FX_L0_Arm0_State_GetSensorSerial(ax, ctypes.byref(ser))
        ok = rv == 0 and rs == 0
        n_ok += ok
        print(f"{ax:>4}  {rv:>7}  {ver.value:>10}  {rs:>7}  {ser.value:>12}"
              + ("   <== 有响应" if ok else ""))

    sv = ctypes.create_string_buffer(30)
    for ax in AXES:
        r = sdk.FX_L0_Arm0_State_GetServoVersion(ax, sv)
        if r == 0:
            print(f"axis {ax} servo_ver={sv.value.decode(errors='replace')}")

    sdk.FX_L1_System_Unlink()
    print(f"\n共 {n_ok} 路传感器有响应")
    return 0


if __name__ == "__main__":
    sys.exit(main())

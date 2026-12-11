# -*- coding: utf-8 -*-
"""本备份的一键启动入口；不带参数即使用当前备份的实跑配置。"""
import importlib.util
import os
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
MAIN = os.path.join(ROOT, "src", "06_pid_track.py")

FIXED_ARGS = [
    "--center-source", "reference",
    "--warmup-timeout", "0",
    "--duration", "240",
    "--x", "0.16",
    "--kp", "0.36",
    "--kd", "0.0045",
    "--d-tau", "0.02",
    "--z-max", "60",
    "--bend-z-max", "0",
    "--turn-slowdown", "0.75",
    "--min-speed", "0.08",
    "--err-max", "400",
    "--head-gain", "0",
    "--outside-bias", "0",
    "--two-bend-margin", "52",
    "--second-bend-margin", "60",
    "--third-bend-margin", "36",
    "--return-bend-margin", "40",
    "--finish-lane-bias", "18",
    "--no-route",
    "--no-exit-assist",
    "--lost-timeout", "4",
    "--record",
    "--live-frame",
]


def main():
    os.chdir(ROOT)
    sys.path.insert(0, os.path.join(ROOT, "src"))
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_args = [
        "--yaw-log", os.path.join("state", "yaw_" + stamp + ".csv"),
        "--control-log", os.path.join("state", "control_" + stamp + ".csv"),
    ]
    sys.argv = [MAIN] + FIXED_ARGS + log_args + sys.argv[1:]
    spec = importlib.util.spec_from_file_location("backup_stream_wait_pid_track", MAIN)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.main()


if __name__ == "__main__":
    raise SystemExit(main())

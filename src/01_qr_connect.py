#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
01_qr_connect.py —— EP 组网(STA) 扫码入网，并把「车的 IP」抓出来存盘

依据
----
1) 官方例程 examples/01_robot/05_sta_conn_helper.py 的流程：
      ConnectionHelper -> build_qrcode_string -> myqr 出二维码 -> 按扫码键 -> wait_for_connection 打印 Connected!
2) SDK 源码 robomaster/conn.py:446-461 ConnectionHelper.wait_for_connection()：
      bind 45678 -> recvfrom -> simple_encrypt 解密 -> STAConnInfo.unpack -> 校验 _recv_appid -> 回发 appid
3) SDK 源码 robomaster/protocol.py:2311 STAConnInfo.unpack()：回复包里自带车的 IP(_ip) 与 MAC(_mac)

比官方示例多做的一件事
--------------------
官方 helper 只返回 True/False，不告诉你车的 IP。这里复刻它的收包逻辑，额外把
「来源 IP」和「包里自报的 IP」打印出来并写入 state/car_ip.txt，
后续脚本就不必依赖「只等 3 秒」的 UDP 广播发现（手机热点经常把广播挡掉）。

用法（注意：必须用 conda env ep 的 3.8 解释器）
    D:\\Anaconda\\envs\\ep\\python.exe src\\01_qr_connect.py
    D:\\Anaconda\\envs\\ep\\python.exe src\\01_qr_connect.py --wait 120 --no-show

退出码
    0 = 收到车的回包（Connected）   2 = 端口 45678 被占用（上次没退干净）   3 = 超时没收到回包
"""
import argparse
import os
import socket
import sys
import time

import config

DEFAULT_SSID = config.HOTSPOT_SSID
DEFAULT_PASSWORD = config.HOTSPOT_PASSWORD


def say(*a):
    print(*a, flush=True)
    

def port_busy(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("0.0.0.0", port))
        return False
    except OSError:
        return True
    finally:
        s.close()

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ssid", default=DEFAULT_SSID)
    ap.add_argument("--password", default=DEFAULT_PASSWORD)
    ap.add_argument("--wait", type=float, default=360.0, help="等回包的秒数，默认 360")
    ap.add_argument("--no-show", action="store_true", help="只生成 qrcode.png，不弹系统看图器")
    args = ap.parse_args()

    config.banner("M1 第 1 步：EP 组网(STA) 入网向导")

    try:
        from robomaster import conn, algo, protocol
        from MyQR import myqr
        from PIL import Image
    except ImportError as e:
        config.sdk_missing_hint(e)
        return 1

    say("  热点 SSID : %s" % args.ssid)
    say("  热点密码 : %s" % args.password)
    say("=" * 68)

    if port_busy(config.HELPER_PORT):
        say("[X] UDP %d 已被占用，先关掉别的 connect 脚本 / 上一次残留的 python。"
            % config.HELPER_PORT)
        say("    Windows 查占用： netstat -ano | findstr :%d" % config.HELPER_PORT)
        return 2

    helper = conn.ConnectionHelper()
    info = helper.build_qrcode_string(ssid=args.ssid, password=args.password)

    say("")
    say("[1/3] 生成二维码 ...")
    config.ensure_dirs()
    result = myqr.run(words=info, save_dir=config.ASSETS_DIR)   # 让二维码落在 assets/ 下
    qr_path = config.QRCODE_FILE
    if isinstance(result, tuple) and len(result) >= 3:
        p = str(result[2])
        qr_path = p if os.path.isabs(p) else os.path.join(config.ASSETS_DIR, p)
    img = Image.open(qr_path)
    if args.no_show:
        img.load()
    else:
        img.show()      # 官方示例就是 img.show()，会在系统看图器里弹出来
    say("     二维码：%s" % qr_path)

    with open(config.QRCODE_STRING_FILE, "w", encoding="utf-8") as f:
        f.write(info + "\n")

    say("")
    say("[2/3] 现在请：")
    say("      a) 把 EP 中控的连接模式开关拨到「组网模式」")
    say("      b) 按住中控上的「扫码连接」按键，用车的摄像头对准屏幕上这张二维码")
    say("      c) 车灯先白色呼吸、成功后转青绿色常亮")
    say("")
    say("[3/3] 等待车的回包（最多 %.0f 秒，Ctrl+C 可中断）..." % args.wait)

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", config.HELPER_PORT))
    s.settimeout(min(5.0, args.wait))
    deadline = time.time() + args.wait
    got = False
    try:
        while time.time() < deadline:
            try:
                data, addr = s.recvfrom(1024)
            except socket.timeout:
                left = int(deadline - time.time())
                say("     ... 还没收到，剩余 %d 秒" % left)
                continue
            if not data:
                continue
            decode_buf = algo.simple_encrypt(data)
            ci = protocol.STAConnInfo()
            if not ci.unpack(decode_buf):
                say("     收到 %s 的包，但不是 STAConnInfo，忽略。" % (addr[0],))
                continue
            if ci._recv_appid != helper._appid:
                say("     收到 %s 的包，appid=%r 不匹配（可能是别的设备/别的脚本），忽略。"
                    % (addr[0], ci._recv_appid))
                continue
            s.sendto(helper._appid.encode(encoding="utf-8"), addr)
            payload_ip = getattr(ci, "_ip", None)
            mac = getattr(ci, "_mac", None)
            say("")
            say("[OK] Connected!  车已入网")
            say("     来源 IP (来源地址) : %s" % (addr[0],))
            say("     包内 IP  (车自报)  : %s" % (payload_ip,))
            say("     车 MAC            : %s" % (mac,))
            ip = payload_ip or addr[0]
            config.save_car_ip(ip)
            say("     已写入 %s  -> ip=%s" % (config.CAR_IP_FILE, ip))
            got = True
            break
    except KeyboardInterrupt:
        say("\n已中断。")
    finally:
        s.close()

    if not got:
        say("")
        say("[X] 超时没收到回包。逐条排查：")
        say("    1. 中控开关真的在「组网模式」吗？直连模式是另一个位置。")
        say("    2. 电脑此刻是不是还连着校园网/别的 WiFi？单网卡只能连一个，必须先连手机热点。")
        say("    3. 热点是 2.4GHz 吗？车的 WiFi 模块只认 2.4GHz。")
        say("    4. 热点安全类型是 WPA2 吗？WPA3 车可能连不上。")
        say("    5. SSID/密码有没有多余空格？")
        say("    6. 热点最大连接设备数是不是满了？")
        say("    7. 车没电 / 没开机 / 固件低于 01.01.0500。")
        return 3
    return 0


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    sys.exit(main())

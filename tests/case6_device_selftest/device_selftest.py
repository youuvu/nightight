#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""case6: 整机板端自检(需要开发板通过 USB 连接电脑)

通过串口命令行(复用 USB Serial/JTAG)做整机冒烟测试:
  - 能进入命令行提示符 nl3>
  - heap 命令: 剩余堆最小值在合理范围
  - state 命令: 输出完整(起止标记/fw_version/light/radar/ssid)
  - on / off 命令: 灯态跟着变化(集成灯控 + LED 驱动 + 设置存储)
  - 可选 --host: 通过 HTTP 校验 /api/state 与 ?log=1(集成配网页组件)
  - 全程串口输出中不出现 Guru/panic/assert

用法:
  python device_selftest.py --port COM6
  python device_selftest.py --port COM6 --host 192.168.1.13
预期: 全部 PASS, 打印 RESULT: PASS 且退出码 0
依赖: pip install pyserial (http 校验用标准库 urllib)
"""
import argparse
import re
import sys
import time
import urllib.request

checks = []


def check(name, ok, detail=""):
    checks.append((name, bool(ok), detail))
    print("  [%s] %s%s" % ("PASS" if ok else "FAIL", name, (" — " + detail) if detail else ""))


class SerialCli:
    def __init__(self, port, baud):
        import serial  # 延迟导入: 只跑 --host 时不需要 pyserial
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.ser.dtr = False
        self.ser.rts = False
        self.buf = b""
        self.tail = ""  # 最近所有串口输出(用于检查 Guru/panic)

    def _read(self, timeout):
        t = time.time()
        while time.time() - t < timeout:
            d = self.ser.read(8192)
            if d:
                self.buf += d
                self.tail = (self.tail + d.decode("utf-8", "replace"))[-4000:]

    def read_until(self, marker, timeout):
        t = time.time()
        while time.time() - t < timeout:
            self._read(0.05)
            if marker in self.buf:
                return True
        return False

    def send(self, cmd, marker, timeout=3.0):
        self.buf = b""
        self.ser.write((cmd + "\r\n").encode())
        self.read_until(marker, timeout)
        return self.buf.decode("utf-8", "replace")

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def parse_field(text, key):
    m = re.search(r"(?m)^%s=(\S*)" % re.escape(key), text)
    return m.group(1) if m else None


def http_get(url, timeout=6):
    req = urllib.request.Request(url, headers={"User-Agent": "night_light-selftest"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.getcode(), r.read()


def serial_tests(port, baud):
    print("[STEP] 打开串口 %s @ %d, 等待命令行提示符 nl3>" % (port, baud))
    cli = SerialCli(port, baud)
    try:
        cli.buf = b""
        cli.ser.write(b"\r\n")
        ok = cli.read_until(b"nl3>", 10.0)
        check("串口命令行进入提示符 nl3>", ok)
        if not ok:
            return False

        # heap
        out = cli.send("heap", b"min heap size", 3.0)
        m = re.search(r"min heap size:\s*(\d+)", out)
        heap = int(m.group(1)) if m else -1
        check("heap 命令返回最小空闲堆", heap > 50000, "min heap = %d bytes" % heap)

        # state 输出完整性
        out = cli.send("state", b"# END STATE", 4.0)
        check("state 输出包含开始/结束标记", "# BEGIN STATE" in out and "# END STATE" in out)
        fw = parse_field(out, "fw_version")
        check("state 包含 fw_version", bool(fw), "fw_version=%s" % fw)
        check("state 包含 light 字段", parse_field(out, "light") in ("on", "off"))
        check("state 包含 radar 字段", parse_field(out, "radar") in ("ready", "wait", "off"),
              "radar=%s" % parse_field(out, "radar"))
        check("state 包含 ssid 字段", parse_field(out, "ssid") is not None)

        # on -> light=on
        cli.send("on", b"nl3>", 2.0)
        time.sleep(0.4)
        out = cli.send("state", b"# END STATE", 4.0)
        light = parse_field(out, "light")
        check("on 命令后灯态为 on", light == "on", "light=%s" % light)

        # off -> light=off
        cli.send("off", b"nl3>", 2.0)
        time.sleep(0.4)
        out = cli.send("state", b"# END STATE", 4.0)
        light = parse_field(out, "light")
        check("off 命令后灯态为 off", light == "off", "light=%s" % light)

        time.sleep(0.3)
        cli._read(0.3)
        bad = [k for k in ("Guru Meditation", "panic", "assert failed", "Stack protection")
               if k in cli.tail]
        check("串口输出无 Guru/panic/assert", not bad, ",".join(bad))
        return True
    finally:
        cli.close()


def http_tests(host):
    base = "http://%s" % host
    print("[STEP] HTTP 校验 %s" % base)
    try:
        code, body = http_get(base + "/api/state")
        text = body.decode("utf-8", "replace")
        check("GET /api/state 返回 200", code == 200, "HTTP %d, %d bytes" % (code, len(body)))
        check("/api/state 含 fw_version", "fw_version=" in text)
        check("/api/state 默认不含 log=(减负)", not re.search(r"(?m)^log=", text))

        code, body = http_get(base + "/api/state?log=1")
        text = body.decode("utf-8", "replace")
        check("GET /api/state?log=1 返回 200", code == 200, "HTTP %d, %d bytes" % (code, len(body)))
        check("/api/state?log=1 含 log= 行", bool(re.search(r"(?m)^log=", text)))

        code, body = http_get(base + "/")
        check("GET / (配网页) 返回 200 且非空", code == 200 and len(body) > 2000,
              "HTTP %d, %d bytes" % (code, len(body)))
    except Exception as e:  # noqa: BLE001
        check("HTTP 请求成功", False, repr(e))


def main():
    ap = argparse.ArgumentParser(description="night_light 板端整机自检")
    ap.add_argument("--port", help="串口, 例如 COM6 (不传则跳过串口项)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--host", help="设备 IP, 例如 192.168.1.13 (可选, 校验配网页 API)")
    args = ap.parse_args()

    print("===== case6: device selftest =====")
    if args.port:
        serial_tests(args.port, args.baud)
    if args.host:
        http_tests(args.host)
    if not args.port and not args.host:
        print("  [SKIP] 需要至少指定 --port 或 --host")
        return 2

    failed = [c for c in checks if not c[1]]
    print("RESULT: %s (%d checks%s)" % (
        "PASS" if not failed else "FAIL", len(checks),
        "" if not failed else ", %d failed" % len(failed)))
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())

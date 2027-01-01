#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""case5: 固件构建产物检查(在 idf.py build 之后运行)

不依赖硬件, 只校验 build/ 下的产物是否符合预期:
  - 目标芯片为 esp32c3、工程名 night_light
  - 生成了 night_light.bin 与 flasher_args.json
  - 固件体积小于 ota_0 分区(partitions.csv)并留有合理余量
用法: python check_build.py
预期: 全部 PASS, 退出码 0
"""
import csv
import json
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
BUILD = os.path.join(ROOT, "build")

checks = []


def check(name, ok, detail=""):
    checks.append((name, bool(ok), detail))
    print("  [%s] %s%s" % ("PASS" if ok else "FAIL", name, (" — " + detail) if detail else ""))


def app_partition_size():
    """从 partitions.csv 读 ota_0 的 size"""
    path = os.path.join(ROOT, "partitions.csv")
    with open(path, "r", encoding="utf-8") as f:
        for row in csv.reader(f):
            row = [c.strip() for c in row]
            if not row or row[0].startswith("#") or len(row) < 5:
                continue
            if row[0] == "ota_0":
                return int(row[4], 0)
    return None


def main():
    print("===== case5: build artifacts check =====")
    pd_path = os.path.join(BUILD, "project_description.json")
    if not os.path.exists(pd_path):
        print("  [FAIL] 找不到 build/project_description.json，请先执行 idf.py build")
        return 1
    with open(pd_path, "r", encoding="utf-8") as f:
        pd = json.load(f)
    check("目标芯片为 esp32c3", pd.get("target") == "esp32c3", str(pd.get("target")))
    check("工程名为 night_light", pd.get("project_name") == "night_light", str(pd.get("project_name")))

    check("存在 build/flasher_args.json", os.path.exists(os.path.join(BUILD, "flasher_args.json")))

    bin_path = os.path.join(BUILD, "night_light.bin")
    if not os.path.exists(bin_path):
        check("存在 build/night_light.bin", False)
    else:
        size = os.path.getsize(bin_path)
        part = app_partition_size()
        check("存在 build/night_light.bin", True, "%d bytes (0x%x)" % (size, size))
        if part:
            free = part - size
            pct = free * 100.0 / part
            check("固件小于 ota_0 分区 (0x%x)" % part, size < part,
                  "余量 %d bytes (%.1f%%)" % (free, pct))
            check("分区余量 >= 5%", pct >= 5.0, "%.1f%%" % pct)
        else:
            check("partitions.csv 中找到了 ota_0 分区", False)

    failed = [c for c in checks if not c[1]]
    print("RESULT: %s (%d checks%s)" % (
        "PASS" if not failed else "FAIL", len(checks),
        "" if not failed else ", %d failed" % len(failed)))
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())

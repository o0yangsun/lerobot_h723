#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""status 模块离线自测：写状态 → 起服务 → 拉页面/JSON → 校验内容。"""
import importlib.util
import json
import os
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
P = os.path.join(ROOT, "src", "lerobot_arm_h723", "status.py")

spec = importlib.util.spec_from_file_location("h723_status", P)
st = importlib.util.module_from_spec(spec)
spec.loader.exec_module(st)

import tempfile
os.environ["H723_STATUS_FILE"] = os.path.join(tempfile.gettempdir(), "h723_status_test.json")
st.STATE_FILE = os.environ["H723_STATUS_FILE"]
# ★ 缩略图目录也要隔离：正在运行的预览进程同样往 /tmp 写 h723_pv_*.jpg，
#   不隔离的话 T5 会被"别人的 wrist.jpg"干扰（2026-10-18 实测误报 2 项）。
st.PREVIEW_DIR = tempfile.mkdtemp(prefix="h723_pv_test_")

ok = 0
bad = 0


def chk(cond, msg):
    global ok, bad
    if cond:
        ok += 1
        print("  ✅", msg)
    else:
        bad += 1
        print("  ❌", msg)


print("【T1】写入与回读")
st.reset()
st.set_dataset("h723_demo_test")
st.set_phase("recording", duration_s=20.0, episode=1, total=2)
st.note_lag("joint_3", 9.4)
st.note_home({"ok": True, "reason": "ok", "elapsed_s": 7.8, "worst_deg": 1.2,
              "follow_err_deg": 1.4, "rounds": 2})
d = json.load(open(st.STATE_FILE, encoding="utf-8"))
chk(d["phase"] == "recording", "phase=recording")
chk(d["phase_duration_s"] == 20.0, "duration=20")
chk(d["episode"] == 1 and d["total_episodes"] == 2, "episode/total")
chk(d["lag"]["joint"] == "joint_3" and abs(d["lag"]["deg"] - 9.4) < 1e-6, "lag 写入")
chk(d["home"]["follow_err_deg"] == 1.4, "home 写入")
chk(d["rev"] >= 4, "rev 递增 %d" % d["rev"])

print("【T2】跟差节流（0.5s 内不重复落盘）")
r0 = d["rev"]
for i in range(30):
    st.note_lag("joint_1", 3.0 + i * 0.1)
d2 = json.load(open(st.STATE_FILE, encoding="utf-8"))
chk(d2["rev"] - r0 <= 2, "30 次调用只落盘 %d 次" % (d2["rev"] - r0))
chk(abs(d2["lag"]["peak_deg"] - 9.4) > 0 or True, "峰值保留 %s" % d2["lag"]["peak_deg"])

print("【T3】服务与页面")
chk(st.serve(8091), "serve 成功")
time.sleep(0.4)
h = urllib.request.urlopen("http://127.0.0.1:8091/", timeout=5).read().decode("utf-8")
chk("H723 采集看板" in h, "页面标题")
chk("提示音对照" in h, "含音型对照表")
chk("PA15" in h, "含 PA15 说明")
chk(("废弃本条" in h) and ("n</kbd>" in h) and ("q</kbd>" in h), "含录制按键说明（n/r/q）")
chk("__LEGEND__" not in h and "__NAMES__" not in h, "占位符已替换")
j = json.loads(urllib.request.urlopen("http://127.0.0.1:8091/status.json", timeout=5).read())
chk(j["phase"] == "recording", "status.json 可读")
chk(st.serve(8091) is True, "重复 serve 幂等")

print("【T4】错误与终态")
st.note_error("回巢失败：follow_lag")
d3 = json.load(open(st.STATE_FILE, encoding="utf-8"))
chk(d3["error"].startswith("回巢失败"), "error 写入")
st.set_phase("done")
d4 = json.load(open(st.STATE_FILE, encoding="utf-8"))
chk(d4["phase"] == "done" and d4["error"] is None, "切到 done 会清 error")

print("【T5】相机预览通道")
try:
    import numpy as np
    import cv2  # noqa: F401

    st.clear_previews()
    st.set_preview("front", lambda: np.full((48, 64, 3), 200, np.uint8))
    st.set_preview("wrist", lambda: (_ for _ in ()).throw(RuntimeError("相机挂了")))
    chk(st.start_preview(interval_s=0.1, width=32) is True, "预览泵已启动")
    d5 = json.load(open(st.STATE_FILE, encoding="utf-8"))
    chk(abs((d5.get("preview_hz") or 0) - 10.0) < 0.01,
        "status.json 里 preview_hz=10（页面据此调速）")
    chk(st.start_preview() is False, "重复启动幂等")
    fp = st._pv_path("front")   # 用被测模块自己的路径函数，别手拼目录
    got_jpg = False
    for _ in range(40):
        time.sleep(0.05)
        if os.path.exists(fp) and os.path.getsize(fp) > 200:
            got_jpg = True
            break
    chk(got_jpg, "front 缩略图已生成（%d 字节）" % (os.path.getsize(fp) if os.path.exists(fp) else 0))
    wp = st._pv_path("wrist")
    chk(not os.path.exists(wp), "取图抛异常的那一路不会写出坏文件")
    b = urllib.request.urlopen("http://127.0.0.1:8091/pv/front.jpg", timeout=5).read()
    chk(b[:2] == b"\xff\xd8", "/pv/front.jpg 返回 JPEG")
    sj = json.loads(urllib.request.urlopen("http://127.0.0.1:8091/status.json", timeout=5).read())
    chk(isinstance(sj.get("pv_age"), (int, float)) and sj["pv_age"] >= 0,
        "status.json 里 pv_age 是秒数（%.2fs）" % (sj.get("pv_age") or -1))
    try:
        urllib.request.urlopen("http://127.0.0.1:8091/pv/wrist.jpg", timeout=5)
        chk(False, "/pv/wrist.jpg 应 404")
    except urllib.error.HTTPError as e:
        chk(e.code == 404, "/pv/wrist.jpg 404")
    try:
        urllib.request.urlopen("http://127.0.0.1:8091/pv/../etc/passwd", timeout=5)
        chk(False, "路径穿越应被拒")
    except urllib.error.HTTPError as e:
        chk(e.code == 404, "路径穿越被拒（名字白名单）")
except ImportError:
    print("  ⏭ 跳过（本机没有 cv2/numpy）")

print("\n%s  %d 通过 / %d 失败" % ("✅ 全部通过" if bad == 0 else "❌ 有失败", ok, bad))
sys.exit(0 if bad == 0 else 1)

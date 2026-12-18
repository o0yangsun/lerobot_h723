#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""采集流程的**唯一状态源** + 只读 Web 看板。

为什么要它
----------
小电脑没有蜂鸣器也没有显示屏（或者说屏幕不在操作手视线里），于是：
  · **蜂鸣器**负责"现在动手"这种即时拍子 —— 但只有 ≤7 种音型，说不清细节；
  · **网页**负责"现在到哪一步 / 还剩几秒 / 为什么停了 / 跟差多大"。
两者必须看同一份状态，否则会互相打架（日志说在录、页面说空闲）。

设计要点
--------
① **单写多读**：录制流程调 `set_phase()/note_*()` 写；网页只读，**绝不反过来驱动机械臂**。
② **原子写**：先写 `.tmp` 再 `os.replace()` —— 网页不会读到半个 JSON。
③ **不写就没更新**：页面靠 `updated_at` 判活；录制进程死了页面会自己变红，
   这本身就是有用的信号（比"页面一直显示录制中"强）。
④ **倒计时在浏览器算**：状态里只存 `phase_started_at + phase_duration_s`，
   页面自己递减 ⇒ 录制进程不需要每帧写盘。
⑤ **写盘有节流**：跟差每帧都在变，但最多 2 Hz 落盘；`set_phase` 立即落盘。

用法
----
    # 页面（录制时会自动起，也可以单独起一个）
    python tools/status_web.py --port 8090

    # 代码里
    from lerobot_arm_h723 import status
    status.serve(8090)                 # 幂等；端口被占就静默跳过
    status.set_phase("recording", duration_s=20.0, episode=1, total=2)
"""

from __future__ import annotations

import json
import os
import threading
import time
from typing import Any

#: 状态文件位置（两边进程都写它，网页读它）
STATE_FILE = os.environ.get("H723_STATUS_FILE", "/tmp/h723_status.json")

#: 多久没更新就认为"录制进程已经不在了"
STALE_S = 3.0

_lock = threading.Lock()
_served = False

# 阶段 → 中文名（网页和日志共用一套口径）
PHASE_NAMES = {
    "idle": "空闲",
    "preflight": "主臂预检",
    "recording": "录制中",
    "reset": "复位窗口",
    "saving": "存盘中",
    "homing": "自动回巢",
    "waiting_unlock": "等你按 PA15",
    "done": "全部完成",
    "error": "出错了",
}

#: 蜂鸣器音型对照 —— 人会忘，把"刚才那几声是什么"印在页面上
BEEP_LEGEND = [
    ("1 短", "第 N 条开录，可以动手了"),
    ("2 短", "本条结束"),
    ("2 中短「叮咚」", "正在存盘（几十秒，别以为卡住）"),
    ("起-起-长", "开始自动回巢，手离开主臂"),
    ("3 短（循环）", "已回到巢位，等你按 PA15 交接"),
    ("1 长", "全部结束"),
    ("5 连急", "出错"),
]

_d: dict[str, Any] = {
    "rev": 0,
    "updated_at": 0.0,
    "phase": "idle",
    "phase_started_at": 0.0,
    "phase_duration_s": None,
    "episode": None,
    "total_episodes": None,
    "dataset": None,
    "lag": None,        # {"joint": "joint_3", "deg": 9.4, "peak_deg": 12.1, "at": ts}
    "home": None,       # {"ok":.., "reason":.., "elapsed_s":.., "worst_deg":.., "follow_err_deg":..}
    "leader_locked": None,   # 1=锁定（拖不动）/ 0=自由 / None=未知
    "preview_hz": 0.0,       # 看板相机的出图帧率（0=没有预览），页面据此决定轮询间隔
    "error": None,
    "note": "",
    "pid": None,
}

_last_write = 0.0
_lag_write_at = 0.0


def _persist() -> None:
    """原子落盘：tmp → replace。任何异常都吞掉 —— 提示通道绝不能拖垮采集。"""
    global _last_write
    _d["rev"] += 1
    _d["updated_at"] = time.time()
    _d["pid"] = os.getpid()
    payload = json.dumps(_d, ensure_ascii=False)
    try:
        tmp = STATE_FILE + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(payload)
        os.replace(tmp, STATE_FILE)
        _last_write = _d["updated_at"]
    except Exception:  # noqa: BLE001
        pass


def set_phase(phase: str, duration_s: float | None = None, **extra: Any) -> None:
    """切换阶段。`duration_s` 给了就让网页自己倒计时。

    `total` 是 `total_episodes` 的别名 —— 补丁里的调用点写的是 `total=...`，
    两个名字都接受，免得因为一个键名对不上就整块信息不显示。
    """
    with _lock:
        _d["phase"] = phase
        _d["phase_started_at"] = time.time()
        _d["phase_duration_s"] = duration_s
        for k, v in extra.items():
            if k == "total":
                k = "total_episodes"
            _d[k] = v
        if phase != "error":
            _d["error"] = None
        _persist()


def set_dataset(name: str) -> None:
    with _lock:
        _d["dataset"] = name
        _persist()


def set_episode(i: int | None, n: int | None) -> None:
    with _lock:
        _d["episode"] = i
        _d["total_episodes"] = n
        _persist()


def note_lag(joint: str, deg: float, force: bool = False) -> None:
    """记录当前跟差。**每帧都调也没关系**：内存更新 + 最多 2 Hz 落盘。"""
    global _lag_write_at
    now = time.time()
    with _lock:
        cur = _d.get("lag") or {}
        peak = max(float(cur.get("peak_deg") or 0.0), float(deg))
        _d["lag"] = {"joint": joint, "deg": round(float(deg), 2),
                     "peak_deg": round(peak, 2), "at": now}
        if not force and (now - _lag_write_at) < 0.5:
            return
        _lag_write_at = now
        _persist()


def clear_lag() -> None:
    with _lock:
        _d["lag"] = None
        _persist()


def set_leader_locked(v: int | None) -> None:
    """主臂扭矩状态。为什么要显示它：这个状态**完全不可见**，
    只能靠用手推一下试出来 —— 而"开录时是锁着的"正好会录出一条静止废数据。"""
    with _lock:
        if _d.get("leader_locked") == v:
            return
        _d["leader_locked"] = v
        _persist()


def note_home(res: dict) -> None:
    """回巢结果（`home_with_leader()` 的返回字典）。"""
    with _lock:
        _d["home"] = {
            "ok": bool(res.get("ok")),
            "reason": res.get("reason"),
            "elapsed_s": res.get("elapsed_s"),
            "worst_deg": res.get("worst_deg"),
            "follow_err_deg": res.get("follow_err_deg"),
            "rounds": res.get("rounds"),
        }
        _persist()


def note_error(msg: str) -> None:
    with _lock:
        _d["error"] = str(msg)
        _persist()


def note(msg: str) -> None:
    with _lock:
        _d["note"] = str(msg)
        _persist()


def snapshot() -> dict[str, Any]:
    with _lock:
        return dict(_d)


# ---------------------------------------------------------------- 相机预览
# 为什么用"落文件"而不是在服务进程里直接读相机：
#   ① 录制时相机被 lerobot-record 子进程**独占**，父进程根本打不开；
#   ② 所以由**持有相机的那个进程**把缩略图写成 jpg，服务端只管读文件，
#      天然跨进程，也不占额外的相机句柄。
# 频率刻意压到 ~2 Hz、宽度 380：`cv2.resize/imencode` 会把 GIL 放掉，
#   这点开销不会明显影响 25 Hz 控制循环（我们刚为此调过一轮帧率）。
PREVIEW_DIR = os.path.dirname(STATE_FILE) or "/tmp"
PREVIEW_NAMES = ("front", "wrist")

_preview_hooks: dict[str, Any] = {}
_preview_lock = threading.Lock()
_preview_workers: dict[str, threading.Thread] = {}


def _pv_path(name: str) -> str:
    return os.path.join(PREVIEW_DIR, f"h723_pv_{name}.jpg")


def set_preview(name: str, fn: Any) -> None:
    """Register or replace a read-only preview source."""
    with _preview_lock:
        _preview_hooks[name] = fn


def remove_preview(name: str, fn: Any) -> None:
    """Remove only the caller's own source; fence an in-flight old image."""
    with _preview_lock:
        if _preview_hooks.get(name) is not fn:
            return
        _preview_hooks.pop(name,None)
        try:
            os.remove(_pv_path(name))
        except OSError:
            pass


def clear_previews() -> None:
    """Remove old preview files (does not unregister sources)."""
    with _preview_lock:
        for name in PREVIEW_NAMES:
            try:
                os.remove(_pv_path(name))
            except OSError:
                pass


def _pv_one(name: str, interval_s: float, width: int, quality: int) -> None:
    try:
        import cv2
        params = [int(cv2.IMWRITE_JPEG_QUALITY),quality]
        path = _pv_path(name)
        while True:
            with _preview_lock:
                fn = _preview_hooks.get(name)
                if fn is None:
                    _preview_workers.pop(name,None)
                    return
            t0 = time.perf_counter()
            try:
                img = fn()
                if img is not None:
                    h,w = img.shape[:2]
                    if w > width:
                        img = cv2.resize(img,(width,max(1,int(h*width/w))),interpolation=cv2.INTER_AREA)
                    ok,buf = cv2.imencode(".jpg",img,params)
                    if ok:
                        # Do not publish an image from a removed/replaced source.
                        with _preview_lock:
                            if _preview_hooks.get(name) is fn:
                                tmp = path+".tmp"
                                with open(tmp,"wb") as f:
                                    f.write(buf.tobytes())
                                os.replace(tmp,path)
            except Exception:
                pass
            finally:
                del fn
            rest = interval_s-(time.perf_counter()-t0)
            if rest>0:
                time.sleep(rest)
    finally:
        with _preview_lock:
            if _preview_workers.get(name) is threading.current_thread():
                _preview_workers.pop(name,None)


def start_preview(interval_s: float = 0.04, width: int = 480, quality: int = 65) -> bool:
    """Start missing preview workers; existing workers read the current hook."""
    started = False
    with _preview_lock:
        for name in _preview_hooks:
            if name in _preview_workers:
                continue
            worker=threading.Thread(target=_pv_one,args=(name,interval_s,width,quality),
                                    name=f"h723-pv-{name}",daemon=True)
            _preview_workers[name]=worker
            try:
                worker.start()
            except BaseException:
                _preview_workers.pop(name,None)
                raise
            started=True
    if started:
        with _lock:
            _d["preview_hz"]=round(1.0/max(interval_s,.01),2)
            _persist()
    return started


# ---------------------------------------------------------------- 网页
_HTML = """<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>H723 采集看板</title>
<style>
  :root{--bg:#14171c;--card:#1d2229;--fg:#e8edf3;--dim:#8b97a6;--ok:#3ddc84;--warn:#ffb020;--bad:#ff4d4f}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--fg);
       font-family:system-ui,-apple-system,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif}
  .wrap{max-width:760px;margin:0 auto;padding:18px}
  .card{background:var(--card);border-radius:14px;padding:16px 18px;margin-bottom:12px}
  .big{font-size:44px;font-weight:700;letter-spacing:1px;line-height:1.1}
  .sub{color:var(--dim);font-size:15px;margin-top:6px}
  .row{display:flex;align-items:baseline;gap:14px;flex-wrap:wrap}
  .dot{width:14px;height:14px;border-radius:50%;background:var(--dim);display:inline-block}
  .kv{display:grid;grid-template-columns:auto 1fr;gap:6px 14px;font-size:15px}
  .kv div:nth-child(odd){color:var(--dim)}
  .bar{height:8px;background:#2a313b;border-radius:4px;overflow:hidden;margin-top:10px}
  .bar i{display:block;height:100%;background:var(--ok);width:0%;transition:width .2s linear}
  table{width:100%;border-collapse:collapse;font-size:14px}
  td{padding:5px 6px;border-bottom:1px solid #262d36}
  td:first-child{color:var(--warn);white-space:nowrap;width:130px}
  .stale{color:var(--bad);font-weight:700}
  .err{color:var(--bad)}
  .cams{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  @media(max-width:560px){.cams{grid-template-columns:1fr}}
  .cams figure{margin:0}
  .cams img{width:100%;display:block;border-radius:8px;background:#0b0e12;min-height:60px}
  .cams img.dead{opacity:.18}
  .cams figcaption{color:var(--dim);font-size:12px;margin-top:5px;text-align:center}
  /* 录制按键表：单独一套样式，别和上面的提示音表串味 */
  .keys td:first-child{color:var(--fg);width:128px}
  .keys td:last-child{text-align:right;white-space:nowrap;font-size:13px}
  kbd{background:#0f1318;border:1px solid #333c47;border-radius:5px;padding:1px 7px;
      font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:12.5px;color:var(--fg)}
  .g{color:var(--ok)} .y{color:var(--warn)} .r{color:var(--bad)}
</style></head><body><div class="wrap">

<div class="card">
  <div class="cams">
    <figure><img id="pv_front" src="pv/front.jpg?0" alt="front">
      <figcaption>front · 第三人称</figcaption></figure>
    <figure><img id="pv_wrist" src="pv/wrist.jpg?0" alt="wrist">
      <figcaption>wrist · 腕部（已旋转，与录进去的一致）</figcaption></figure>
  </div>
</div>

<div class="card">
  <div class="row"><span class="dot" id="dot"></span>
    <span class="big" id="phase">—</span>
    <span class="big" id="ep" style="color:var(--dim);font-size:24px"></span>
  </div>
  <div class="sub" id="line2">等待录制进程…</div>
  <div class="bar"><i id="pb"></i></div>
</div>

<div class="card"><div class="kv">
  <div>主臂</div><div id="lk">—</div>
  <div>跟差</div><div id="lag">—</div>
  <div>上一条回巢</div><div id="home">—</div>
  <div>数据集</div><div id="ds">—</div>
  <div>状态更新</div><div id="upd">—</div>
</div></div>

<div class="card"><div class="sub" style="margin:0 0 8px">录制按键 · 在跑 record_h723.py 的那个终端里按</div>
<table class="keys">
  <tr><td><kbd>n</kbd> 或 <kbd>→</kbd></td><td>提前结束本条</td><td class="g">已录的部分会保存</td></tr>
  <tr><td><kbd>r</kbd> 或 <kbd>←</kbd></td><td>废弃本条、重录</td><td class="y">丢弃 → 回巢 → 等 PA15</td></tr>
  <tr><td><kbd>q</kbd> 或 <kbd>Esc</kbd></td><td>停止整场录制</td><td class="g">当前条保存后退出</td></tr>
  <tr><td><kbd>Ctrl</kbd>+<kbd>C</kbd></td><td>强杀（别用）</td><td class="r">当前条会丢</td></tr>
</table>
<div class="sub" style="margin-top:8px;font-size:13px">
  优先用字母键 —— SSH 上方向键的转义序列容易被拆包/拦截；终端要保持焦点，且不能用 <code>| tee</code> 或 nohup
</div></div>

<div class="card"><div class="sub" style="margin:0 0 8px">提示音对照</div><table id="lg"></table></div>

</div><script>
const LG=__LEGEND__;
document.getElementById('lg').innerHTML=LG.map(r=>`<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('');
const NAMES=__NAMES__;
let lastRev=-1, lastTs=0;
let PVHZ=0;   // 由 tick() 从 status.json 里刷新；相机轮询据此调速
let PVAGE=null;  // 预览图多久没更新（秒）；>3 且本该出图 ⇒ 判为卡死
function fmt(x,n=1){return (x===null||x===undefined)?'—':Number(x).toFixed(n)}
async function tick(){
  let s;
  try{ s=await (await fetch('status.json?t='+Date.now())).json(); }
  catch(e){ document.getElementById('phase').textContent='连接不上'; 
            document.getElementById('dot').style.background='var(--bad)'; return; }
  PVHZ = s.preview_hz || 0;
  PVAGE = (s.pv_age===undefined?null:s.pv_age);
  const age=Date.now()/1000-(s.updated_at||0);
  const stale=age>__STALE__;
  const ph=NAMES[s.phase]||s.phase;
  const dot=document.getElementById('dot');
  const pb=document.getElementById('pb');
  document.getElementById('phase').textContent=ph;
  document.getElementById('phase').style.color=stale?'var(--dim)':'var(--fg)';
  dot.style.background=stale?'var(--bad)':
      (s.phase==='recording'?'var(--ok)':(s.phase==='error'?'var(--bad)':'var(--warn)'));
  document.getElementById('ep').textContent =
      (s.episode!==null&&s.episode!==undefined)?`第 ${s.episode+1} / ${s.total_episodes} 条`:'';
  // 倒计时
  let l2='';
  if(s.phase_duration_s && !stale){
    const el=Date.now()/1000-s.phase_started_at;
    const left=Math.max(0,s.phase_duration_s-el);
    l2=`剩余 ${left.toFixed(1)} s`;
    pb.style.width=Math.min(100,100*el/s.phase_duration_s)+'%';
    pb.style.background = left<3?'var(--warn)':(s.phase==='recording'?'var(--ok)':'#4b8ef7');
  }else{ pb.style.width='0%'; if(s.note) l2=s.note; }
  if(stale) l2='⚠️ 状态已 ' + age.toFixed(1) + ' s 未更新 —— 录制进程可能已退出';
  if(s.error) l2='❌ '+s.error;
  document.getElementById('line2').textContent=l2;
  document.getElementById('line2').className='sub'+(s.error||stale?' err':'');
  // 主臂扭矩状态（这个以前完全不可见，只能用手推一下试出来）
  const lkEl=document.getElementById('lk');
  if(s.leader_locked===1){lkEl.textContent='🔒 锁定（拖不动）';lkEl.style.color='var(--warn)';}
  else if(s.leader_locked===0){lkEl.textContent='✋ 自由（可拖动）';lkEl.style.color='var(--ok)';}
  else{lkEl.textContent='—';lkEl.style.color='var(--dim)';}
  // 跟差
  const lagEl=document.getElementById('lag');
  if(s.lag){
    const d=s.lag.deg, pk=s.lag.peak_deg;
    lagEl.textContent=`${s.lag.joint} ${d.toFixed(1)}°（峰值 ${pk.toFixed(1)}°）`;
    lagEl.style.color = pk>__LAGRED__?'var(--bad)':(pk>__LAGWARN__?'var(--warn)':'var(--ok)');
  }else{ lagEl.textContent='—'; lagEl.style.color='var(--dim)'; }
  const h=s.home;
  document.getElementById('home').textContent = h?
      `${h.ok?'✅':'⚠️'} ${h.reason} · ${fmt(h.elapsed_s)}s · 残差 ${fmt(h.worst_deg)}° · 跟差 ${fmt(h.follow_err_deg)}°`
      :'—';
  document.getElementById('ds').textContent=s.dataset||'—';
  document.getElementById('upd').textContent=age<1.5?'刚刚':age.toFixed(1)+' s 前';
}
setInterval(tick,400); tick();

// 相机画面：用「换 URL 的轮询」而不是 MJPEG 长连接。
// ★ 为什么改回来（2026-10-20 用户反馈"录制时页面完全卡死"）：
//   MJPEG 是一条长连接，一旦断开（关掉预览进程、录制进程换了自己的服务、
//   Wi-Fi 抖动），<img> 会**永远停在最后一帧，浏览器不会自动重连** ——
//   表现就是"卡死"，而且刷新页面才能救。
//   轮询每次都是独立请求，任何一次失败下一拍自动恢复；录制中本来就只有 2 Hz，
//   开销可以忽略。轮询间隔跟着 status.json 里的 preview_hz 走。
const PV=['front','wrist'];
let pvBusy=false;
async function pvTick(){
  if(pvBusy) return;
  pvBusy=true;
  const hz=(PVHZ||0);
  // 出图为 0（没预览）时也别放弃，慢速探着 —— 一开录就会自己接上
  const gap=Math.max(60, Math.min(hz>0.2?1000/hz:800, 800));
  // 本该在出图、但文件 3 秒没变 ⇒ 出图线程卡住了，标灰提示（否则会一直显示旧画面）
  const stalled=(PVAGE!==null && hz>0.2 && PVAGE>3);
  for(const n of PV){
    const el=document.getElementById('pv_'+n);
    if(!el) continue;
    if(stalled){ el.classList.add('dead'); continue; }
    const img=new Image();
    img.onload=()=>{ el.src=img.src; el.classList.remove('dead'); };
    img.onerror=()=>{ el.classList.add('dead'); };
    img.src='pv/'+n+'.jpg?t='+Date.now();
  }
  setTimeout(()=>{ pvBusy=false; }, gap);
}
setInterval(pvTick, 250); pvTick();
</script></body></html>
"""


def html() -> str:
    return (
        _HTML.replace("__LEGEND__", json.dumps(BEEP_LEGEND, ensure_ascii=False))
        .replace("__NAMES__", json.dumps(PHASE_NAMES, ensure_ascii=False))
        .replace("__STALE__", str(STALE_S))
        .replace("__LAGRED__", "8.6")
        .replace("__LAGWARN__", "5.0")
    )


def serve(port: int = 8090, host: str = "0.0.0.0") -> bool:
    """起一个**只读**的网页服务（守护线程，幂等）。

    ★ 只提供 `GET /` 和 `GET /status.json`，没有任何写接口 ——
      网页永远不能驱动机械臂，一个误触就是事故。
    """
    global _served
    if _served:
        return True
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import urlparse

    class H(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            p = urlparse(self.path).path
            if p in ("/", "/index.html"):
                body = html().encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif p == "/status.json":
                try:
                    with open(STATE_FILE, encoding="utf-8") as f:
                        obj = json.loads(f.read() or "{}")
                except Exception:  # noqa: BLE001
                    obj = {}
                # 顺带把"预览图多久没更新"塞进去：页面据此判断是"2 Hz 正常刷新"
                # 还是"进程卡住了" —— 光看 HTTP 200 分不出这两种情况。
                newest = 0.0
                for _n in PREVIEW_NAMES:
                    try:
                        newest = max(newest, os.path.getmtime(_pv_path(_n)))
                    except OSError:
                        pass
                obj["pv_age"] = round(time.time() - newest, 2) if newest else None
                body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif p.startswith("/pv/") and p.endswith(".mjpg"):
                # ── MJPEG 流：一条长连接，边生成边推 ────────────────────────
                # 为什么不用"每 300 ms 换一次 <img> src"的轮询：
                #   那样要 25 fps 就得 50 个请求/秒，页面还会闪。
                #   multipart 流是浏览器原生支持的，一条连接跑到底，帧率跟出图节奏走。
                name = p[4:-5]
                if name not in PREVIEW_NAMES:
                    self.send_response(404)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last_stamp = None
                try:
                    while True:
                        path = _pv_path(name)
                        try:
                            st = os.stat(path)
                            stamp = (st.st_mtime_ns, st.st_size)
                        except OSError:
                            stamp = None
                        if stamp is not None and stamp != last_stamp:
                            # 只在文件**变了**才推一帧 —— 录制中出图是 2 Hz，
                            # 硬按 30 Hz 重发同一张只是白烧带宽。
                            last_stamp = stamp
                            try:
                                with open(path, "rb") as f:
                                    jpg = f.read()
                            except OSError:
                                jpg = b""
                            if jpg:
                                self.wfile.write(
                                    b"--frame\r\nContent-Type: image/jpeg\r\n"
                                    b"Content-Length: " + str(len(jpg)).encode() + b"\r\n\r\n")
                                self.wfile.write(jpg)
                                self.wfile.write(b"\r\n")
                                self.wfile.flush()
                        time.sleep(0.02)
                except (BrokenPipeError, ConnectionResetError):
                    return
                except Exception:  # noqa: BLE001
                    return
            elif p.startswith("/pv/") and p.endswith(".jpg"):
                name = p[4:-4]
                body = b""
                if name in PREVIEW_NAMES:
                    try:
                        with open(_pv_path(name), "rb") as f:
                            body = f.read()
                    except OSError:
                        body = b""
                if not body:
                    self.send_response(404)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.end_headers()

        def log_message(self, *a):  # 别刷屏
            pass

    try:
        srv = ThreadingHTTPServer((host, int(port)), H)
    except Exception:  # noqa: BLE001  端口被占（很可能另一个进程已经在服务了）
        return False
    t = threading.Thread(target=srv.serve_forever, name="h723-status-web", daemon=True)
    t.start()
    _served = True
    return True


def reset() -> None:
    """开始一轮新采集前清空（保留 dataset）。"""
    with _lock:
        _d.update({
            "phase": "idle", "phase_started_at": 0.0, "phase_duration_s": None,
            "episode": None, "total_episodes": None, "lag": None, "home": None,
            "error": None, "note": "", "leader_locked": None,
        })
        _persist()

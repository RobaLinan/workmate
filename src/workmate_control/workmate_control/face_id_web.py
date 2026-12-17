#!/usr/bin/env python3
"""人脸认领 Web 页面（工作流类似 Google Photos 人脸分组）

- 读取 face_retina_node 写出的 ~/.workmate_faces/state.json 与 pending/*.jpg
- 列出待认领的陌生人脸聚类（机器人自动抓拍的缩略图）
- 网页输入姓名 → 发布 /face_id/assign "<id> <姓名>"，节点把特征合并进人脸库
- 忽略 → /face_id/dismiss "<id>"；删除已登记的人 → /face_id/forget "<姓名>"

仅依赖标准库 + rclpy/rclpy std_msgs（无额外 pip 依赖）
"""
import json
import os
import re
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

PAGE_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>WorkMate 人脸认领</title>
<style>
:root { --bg:#f6f7f9; --card:#fff; --text:#1f2328; --sub:#6b7280; --line:#e5e7eb;
        --accent:#2563eb; --accent-h:#1d4ed8; --danger:#dc2626; }
@media (prefers-color-scheme: dark) {
  :root { --bg:#111418; --card:#1b1f24; --text:#e8eaed; --sub:#9aa0a6; --line:#2c3238;
          --accent:#5b8def; --accent-h:#4a7be0; }
}
* { box-sizing: border-box; }
body { margin:0; font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;
       background:var(--bg); color:var(--text); -webkit-font-smoothing:antialiased; }
header { padding:20px 20px 6px; display:flex; align-items:baseline; gap:12px; flex-wrap:wrap; }
header h1 { font-size:20px; margin:0; font-weight:650; letter-spacing:.2px; }
header .stats { color:var(--sub); font-size:13px; }
main { max-width:1120px; margin:0 auto; padding:6px 16px 56px; }
section { margin-top:24px; }
h2 { font-size:15px; font-weight:600; margin:0 0 10px; display:flex; align-items:baseline; flex-wrap:wrap; gap:8px; }
h2 .hint { font-weight:400; color:var(--sub); font-size:12px; }
.grid { display:grid; grid-template-columns:repeat(auto-fill,minmax(172px,1fr)); gap:14px; }
.card { background:var(--card); border:1px solid var(--line); border-radius:16px; overflow:hidden;
        display:flex; flex-direction:column; box-shadow:0 1px 2px rgba(0,0,0,.04); }
.card .photo { width:100%; aspect-ratio:1/1; object-fit:cover; display:block; background:#dfe3e8; }
.card .meta { padding:8px 10px 2px; font-size:12px; color:var(--sub); display:flex;
              align-items:center; justify-content:space-between; gap:6px; }
.card .form { display:flex; gap:6px; padding:6px 10px 10px; }
input[type=text] { flex:1; min-width:0; padding:7px 9px; border-radius:9px; border:1px solid var(--line);
                   background:var(--bg); color:var(--text); font-size:13px; }
input[type=text]:focus { outline:2px solid var(--accent); outline-offset:-1px; border-color:transparent; }
button { border:0; border-radius:9px; padding:7px 11px; font-size:13px; cursor:pointer;
         background:var(--accent); color:#fff; white-space:nowrap; }
button:hover { background:var(--accent-h); }
button:disabled { opacity:.5; cursor:default; }
button.ghost { background:transparent; color:var(--sub); border:1px solid var(--line); padding:3px 8px;
               font-size:12px; border-radius:8px; }
button.ghost:hover { color:var(--danger); border-color:var(--danger); background:transparent; }
.people { display:flex; flex-wrap:wrap; gap:10px; }
.person { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:7px 8px 7px 14px;
          display:flex; align-items:center; gap:10px; font-size:14px; }
.person small { color:var(--sub); font-size:12px; }
.empty { color:var(--sub); font-size:13px; background:var(--card); border:1px dashed var(--line);
         border-radius:14px; padding:26px 16px; text-align:center; }
.toast { position:fixed; left:50%; bottom:24px; transform:translateX(-50%); background:#111; color:#fff;
         padding:9px 16px; border-radius:999px; font-size:13px; opacity:0; transition:opacity .2s;
         pointer-events:none; max-width:90vw; }
.toast.show { opacity:.94; }
</style>
</head>
<body>
<header>
  <h1>WorkMate 人脸认领</h1>
  <span class="stats" id="stats">加载中…</span>
</header>
<main>
  <section>
    <h2>待认领的面孔<span class="hint">机器人遇到不认识的人会自动拍照，输入名字即可登记（输入已有名字会合并）</span></h2>
    <div id="pendingEmpty" class="empty" style="display:none">暂无待认领的面孔。机器人再遇到不认识的人时，会自动拍照放到这里。</div>
    <div id="pending" class="grid"></div>
  </section>
  <section>
    <h2>已登记的人</h2>
    <div id="peopleEmpty" class="empty" style="display:none">还没有登记任何人。认领上面的陌生面孔后，这里会出现名字。</div>
    <div id="people" class="people"></div>
  </section>
</main>
<datalist id="names"></datalist>
<div class="toast" id="toast"></div>
<script>
const $ = (id) => document.getElementById(id);
const state = { gallery: [], pending: [], updated: 0 };
const cards = new Map();
let gallerySig = '';

function esc(s) {
  return String(s).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}
function escAttr(s) { return esc(s).replace(/`/g, '&#96;'); }
function fmtTime(ts) {
  if (!ts) return '';
  const d = new Date(ts * 1000), p = n => String(n).padStart(2, '0');
  return `${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}
function toast(msg) {
  const t = $('toast'); t.textContent = msg; t.classList.add('show');
  clearTimeout(toast._t); toast._t = setTimeout(() => t.classList.remove('show'), 2300);
}
async function api(path, body) {
  const opt = body === undefined ? {} : {
    method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)
  };
  const r = await fetch(path, opt);
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.error || ('HTTP ' + r.status));
  return j;
}

function renderPeople() {
  const g = state.gallery || [];
  const sig = JSON.stringify(g);
  if (sig === gallerySig) return;
  gallerySig = sig;
  $('names').innerHTML = g.map(p => `<option value="${escAttr(p.name)}"></option>`).join('');
  const wrap = $('people');
  wrap.innerHTML = '';
  $('peopleEmpty').style.display = g.length ? 'none' : 'block';
  for (const p of g) {
    const el = document.createElement('div');
    el.className = 'person';
    const nm = document.createElement('span'); nm.textContent = p.name;
    const cnt = document.createElement('small'); cnt.textContent = `${p.embeddings} 条特征`;
    const del = document.createElement('button');
    del.className = 'ghost'; del.textContent = '删除';
    del.onclick = async () => {
      if (!confirm(`删除已登记的人「${p.name}」？`)) return;
      try { await api('/api/forget', {name: p.name}); toast(`已删除 ${p.name}`); setTimeout(() => refresh(), 400); }
      catch (e) { toast('失败：' + e.message); }
    };
    el.append(nm, cnt, del);
    wrap.appendChild(el);
  }
}

function makeCard(p) {
  const el = document.createElement('div'); el.className = 'card';
  const img = document.createElement('img');
  img.className = 'photo'; img.loading = 'lazy'; img.alt = '待认领面孔';
  img.src = '/thumbs/' + encodeURIComponent(p.thumb);
  const meta = document.createElement('div'); meta.className = 'meta';
  const metaText = document.createElement('span');
  const dis = document.createElement('button'); dis.className = 'ghost'; dis.textContent = '忽略';
  meta.append(metaText, dis);
  const form = document.createElement('div'); form.className = 'form';
  const input = document.createElement('input');
  input.type = 'text'; input.placeholder = '输入姓名'; input.maxLength = 32;
  input.setAttribute('list', 'names'); input.autocomplete = 'off';
  const btn = document.createElement('button'); btn.textContent = '登记';
  form.append(input, btn);

  const submit = async () => {
    const name = input.value.trim();
    if (!name) { input.focus(); toast('请输入名字'); return; }
    btn.disabled = true; dis.disabled = true;
    try {
      await api('/api/assign', {id: p.id, name});
      toast(`已登记为「${name}」`);
      el.remove(); cards.delete(p.id);
      state.pending = state.pending.filter(x => x.id !== p.id);
      $('pendingEmpty').style.display = state.pending.length ? 'none' : 'block';
      setTimeout(() => refresh(), 600);
    } catch (e) {
      toast('失败：' + e.message); btn.disabled = false; dis.disabled = false;
    }
  };
  btn.onclick = submit;
  input.addEventListener('keydown', ev => { if (ev.key === 'Enter') submit(); });
  dis.onclick = async () => {
    if (!confirm('忽略这个面孔？（不会加入人脸库）')) return;
    dis.disabled = true;
    try {
      await api('/api/dismiss', {id: p.id});
      toast('已忽略');
      el.remove(); cards.delete(p.id);
      state.pending = state.pending.filter(x => x.id !== p.id);
      $('pendingEmpty').style.display = state.pending.length ? 'none' : 'block';
      setTimeout(() => refresh(), 600);
    } catch (e) { toast('失败：' + e.message); dis.disabled = false; }
  };
  return { el, metaText };
}

function render() {
  const g = state.gallery || [], p = state.pending || [];
  $('stats').textContent = `已登记 ${g.length} 人 · 待认领 ${p.length} 个`;
  renderPeople();
  const ids = new Set(p.map(x => x.id));
  for (const [id, c] of cards) {
    if (!ids.has(id)) { c.el.remove(); cards.delete(id); }
  }
  for (const item of p) {
    let c = cards.get(item.id);
    if (!c) {
      c = makeCard(item);
      cards.set(item.id, c);
      $('pending').appendChild(c.el);
    }
    c.metaText.textContent = `出现 ${item.count} 次 · ${fmtTime(item.last_seen)}`;
  }
  $('pendingEmpty').style.display = p.length ? 'none' : 'block';
}

async function refresh() {
  try {
    const j = await api('/api/state');
    state.gallery = j.gallery || [];
    state.pending = j.pending || [];
    state.updated = j.updated || 0;
    render();
  } catch (e) {
    $('stats').textContent = '连接机器人失败，重试中…';
  }
}
refresh();
setInterval(refresh, 2000);
</script>
</body>
</html>
"""


class FaceIdWebNode(Node):
    def __init__(self):
        super().__init__("face_id_web_node")
        self.declare_parameter("faces_dir", "~/.workmate_faces")
        self.declare_parameter("port", 8765)
        self.declare_parameter("bind_address", "0.0.0.0")
        self.declare_parameter("assign_topic", "/face_id/assign")
        self.declare_parameter("dismiss_topic", "/face_id/dismiss")
        self.declare_parameter("forget_topic", "/face_id/forget")

        self.faces_dir = os.path.expanduser(
            str(self.get_parameter("faces_dir").value))
        self.port = int(self.get_parameter("port").value)
        self.bind_address = str(self.get_parameter("bind_address").value)
        self.state_path = os.path.join(self.faces_dir, "state.json")
        self.pending_dir = os.path.join(self.faces_dir, "pending")

        self.pub_assign = self.create_publisher(
            String, str(self.get_parameter("assign_topic").value), 10)
        self.pub_dismiss = self.create_publisher(
            String, str(self.get_parameter("dismiss_topic").value), 10)
        self.pub_forget = self.create_publisher(
            String, str(self.get_parameter("forget_topic").value), 10)
        self._lock = threading.Lock()

        handler = _make_handler(self)
        self.httpd = ThreadingHTTPServer((self.bind_address, self.port), handler)
        self.httpd.daemon_threads = True
        self._thread = threading.Thread(
            target=self.httpd.serve_forever, daemon=True, name="face_id_web")
        self._thread.start()
        self.get_logger().info(
            "🌐 人脸认领页面已启动: http://%s:%d/ (faces_dir=%s)" %
            (self.bind_address, self.port, self.faces_dir))

    def publish(self, kind, data):
        with self._lock:
            if kind == "assign":
                self.pub_assign.publish(String(data=data))
            elif kind == "dismiss":
                self.pub_dismiss.publish(String(data=data))
            elif kind == "forget":
                self.pub_forget.publish(String(data=data))


def _safe_name(name):
    return isinstance(name, str) and 0 < len(name) <= 64 and not re.search(r"[\x00-\x1f\x7f]", name)


def _make_handler(node):
    thumb_re = re.compile(r"^[A-Za-z0-9_.-]+$")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send(self, status, body, ctype="application/json; charset=utf-8", extra=None):
            if isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            if extra:
                for k, v in extra.items():
                    self.send_header(k, v)
            self.end_headers()
            try:
                self.wfile.write(body)
            except BrokenPipeError:
                pass

        def _json(self, status, obj):
            self._send(status, json.dumps(obj, ensure_ascii=False))

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                self._send(200, PAGE_HTML, "text/html; charset=utf-8")
                return
            if path == "/api/state":
                try:
                    with open(node.state_path, "r", encoding="utf-8") as f:
                        data = json.load(f)
                except Exception:
                    data = {"updated": 0, "gallery": [], "pending": []}
                self._json(200, data)
                return
            if path.startswith("/thumbs/"):
                name = path[len("/thumbs/"):]
                if not thumb_re.match(name) or "/" in name or ".." in name:
                    self._json(400, {"error": "bad name"})
                    return
                fp = os.path.join(node.pending_dir, name)
                if not os.path.isfile(fp):
                    self._json(404, {"error": "not found"})
                    return
                with open(fp, "rb") as f:
                    data = f.read()
                self._send(200, data, "image/jpeg")
                return
            if path == "/favicon.ico":
                self._send(204, b"", "image/x-icon")
                return
            self._json(404, {"error": "not found"})

        def do_POST(self):
            path = urlparse(self.path).path
            try:
                ln = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                ln = 0
            if ln <= 0 or ln > 8192:
                self._json(400, {"error": "bad body"})
                return
            try:
                body = json.loads(self.rfile.read(ln).decode("utf-8"))
            except Exception:
                self._json(400, {"error": "bad json"})
                return
            try:
                if path == "/api/assign":
                    pid = int(body.get("id"))
                    name = str(body.get("name", "")).strip()
                    if pid <= 0 or not _safe_name(name):
                        self._json(400, {"error": "姓名不合法"})
                        return
                    node.publish("assign", "%d %s" % (pid, name))
                    self._json(200, {"ok": True})
                elif path == "/api/dismiss":
                    pid = int(body.get("id"))
                    if pid <= 0:
                        self._json(400, {"error": "id 不合法"})
                        return
                    node.publish("dismiss", "%d" % pid)
                    self._json(200, {"ok": True})
                elif path == "/api/forget":
                    name = str(body.get("name", "")).strip()
                    if not _safe_name(name):
                        self._json(400, {"error": "姓名不合法"})
                        return
                    node.publish("forget", name)
                    self._json(200, {"ok": True})
                else:
                    self._json(404, {"error": "not found"})
            except (TypeError, ValueError):
                self._json(400, {"error": "参数错误"})
            except Exception as e:  # pragma: no cover
                self._json(500, {"error": str(e)})

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = FaceIdWebNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.httpd.shutdown()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

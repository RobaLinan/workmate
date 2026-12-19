#!/usr/bin/env python3
"""人脸认领 Web 页面（工作流类似 Google Photos 人脸分组）

- 读取 face_retina_node 写出的 ~/.workmate_faces/state.json
  与 pending/*.jpg（待认领缩略图）、people/*.jpg（已登记头像）
- 待认领：输入姓名 → /face_id/assign "<id> <姓名>"；忽略 → /face_id/dismiss "<id>"
- 已登记的人：头像 + 名字 + 特征数；改名为已有名字会自动合并 → /face_id/rename "<旧>\t<新>"；
  删除 → /face_id/forget "<姓名>"；也可直接上传照片（一张或多张）登记/追加特征
- 上传照片：/api/enroll_photo → /face_id/enroll_photo (CompressedImage)，结果等 /face_id/enroll_result
- 识别记录：已登记的人出现时由节点记录（events），页面按时间倒序列出

仅依赖标准库 + rclpy/std_msgs（无额外 pip 依赖）
"""
import base64
import json
import os
import re
import threading
import uuid
from array import array
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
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
button.ghost.plain:hover { color:var(--accent); border-color:var(--accent); }
.people { display:grid; grid-template-columns:repeat(auto-fill,minmax(236px,1fr)); gap:10px; }
.person { background:var(--card); border:1px solid var(--line); border-radius:14px; padding:10px;
          display:flex; align-items:center; gap:10px; }
.avatar { width:46px; height:46px; border-radius:50%; overflow:hidden; background:#dfe3e8; color:#6b7280;
          display:flex; align-items:center; justify-content:center; font-weight:600; font-size:18px; flex:none; }
.avatar img { width:100%; height:100%; object-fit:cover; display:block; }
.person .info { flex:1; min-width:0; }
.person .name { font-size:14px; font-weight:600; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
.person .sub { color:var(--sub); font-size:12px; margin-top:2px; }
.person .acts { display:flex; gap:6px; flex:none; }
.person .acts button { padding:4px 8px; font-size:12px; }
.person .edit-row { display:flex; gap:6px; align-items:center; }
.person .edit-row input { padding:5px 8px; }
.enroll-bar { display:flex; align-items:center; gap:8px; flex-wrap:wrap; margin-bottom:12px; }
.enroll-bar input[type=text] { width:220px; flex:none; padding:8px 10px; }
.file-btn { display:inline-flex; align-items:center; background:var(--accent); color:#fff;
            padding:8px 12px; border-radius:9px; font-size:13px; cursor:pointer; white-space:nowrap; }
.file-btn:hover { background:var(--accent-h); }
.file-btn.busy { opacity:.5; pointer-events:none; }
.up-status { color:var(--sub); font-size:12px; }
.events { display:flex; flex-direction:column; gap:8px; }
.event { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:8px 12px;
         display:flex; align-items:center; gap:10px; font-size:13px; }
.event .avatar { width:34px; height:34px; font-size:14px; }
.event .nm { font-weight:600; }
.event .meta { margin-left:auto; color:var(--sub); font-size:12px; white-space:nowrap; }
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
    <h2>已登记的人<span class="hint">可改名（改成已有名字会合并）、删除，或直接上传照片登记</span></h2>
    <div class="enroll-bar">
      <input id="upName" type="text" list="names" maxlength="32" placeholder="输入姓名（已有名字会追加特征）">
      <label class="file-btn" id="upLabel">上传照片登记<input id="upFiles" type="file" accept="image/*" multiple hidden></label>
      <span id="upStatus" class="up-status"></span>
    </div>
    <div id="peopleEmpty" class="empty" style="display:none">还没有登记任何人。可以认领上面的陌生面孔，或直接上传照片登记。</div>
    <div id="people" class="people"></div>
  </section>
  <section>
    <h2>识别记录<span class="hint">已登记的人出现时自动留痕</span></h2>
    <div id="eventsEmpty" class="empty" style="display:none">还没有记录。已登记的人出现在机器人面前时会记录在这里。</div>
    <div id="events" class="events"></div>
  </section>
</main>
<datalist id="names"></datalist>
<div class="toast" id="toast"></div>
<script>
const $ = (id) => document.getElementById(id);
const state = { gallery: [], pending: [], events: [], updated: 0 };
const cards = new Map();
let pendingSig = '';
let peopleSig = '';
let eventsSig = '';
let editingPerson = false;

function esc(s) {
  return String(s).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}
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

function makeAvatar(name, thumb, cls) {
  const av = document.createElement('div');
  av.className = 'avatar' + (cls ? ' ' + cls : '');
  const initial = (Array.from(String(name || '?'))[0]) || '?';
  if (thumb) {
    const img = document.createElement('img');
    img.alt = '';
    img.src = '/people_thumbs/' + encodeURIComponent(thumb);
    img.onerror = () => { img.remove(); av.textContent = initial; };
    av.appendChild(img);
  } else {
    av.textContent = initial;
  }
  return av;
}

// ---------- 待认领 ----------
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

  const removeCard = () => {
    el.remove(); cards.delete(p.id);
    state.pending = state.pending.filter(x => x.id !== p.id);
    $('pendingEmpty').style.display = state.pending.length ? 'none' : 'block';
  };
  const submit = async () => {
    const name = input.value.trim();
    if (!name) { input.focus(); toast('请输入名字'); return; }
    btn.disabled = true; dis.disabled = true;
    try {
      await api('/api/assign', {id: p.id, name});
      toast(`已登记为「${name}」`);
      removeCard();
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
      removeCard();
      setTimeout(() => refresh(), 600);
    } catch (e) { toast('失败：' + e.message); dis.disabled = false; }
  };
  el.append(img, meta, form);
  return { el, metaText };
}

function renderPending() {
  const p = state.pending || [];
  const ids = new Set(p.map(x => x.id));
  for (const [id, c] of cards) {
    if (!ids.has(id)) { c.el.remove(); cards.delete(id); }
  }
  for (const item of p || []) {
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

// ---------- 已登记的人（头像/改名/删除）----------
function buildPeople() {
  const g = state.gallery || [];
  const wrap = $('people');
  wrap.innerHTML = '';
  $('peopleEmpty').style.display = g.length ? 'none' : 'block';
  $('names').innerHTML = g.map(p => `<option value="${esc(p.name)}"></option>`).join('');
  for (const p of g) {
    const el = document.createElement('div'); el.className = 'person';
    el.appendChild(makeAvatar(p.name, p.thumb));
    const info = document.createElement('div'); info.className = 'info';
    const nameEl = document.createElement('div'); nameEl.className = 'name'; nameEl.textContent = p.name;
    const subEl = document.createElement('div'); subEl.className = 'sub'; subEl.textContent = `${p.embeddings} 条特征`;
    info.append(nameEl, subEl);
    const acts = document.createElement('div'); acts.className = 'acts';

    const renameBtn = document.createElement('button');
    renameBtn.className = 'ghost plain'; renameBtn.textContent = '改名';
    const delBtn = document.createElement('button');
    delBtn.className = 'ghost'; delBtn.textContent = '删除';

    renameBtn.onclick = () => {
      if (editingPerson) return;
      editingPerson = true;
      acts.style.display = 'none';
      nameEl.style.display = 'none';
      const row = document.createElement('div'); row.className = 'edit-row';
      const inp = document.createElement('input');
      inp.type = 'text'; inp.maxLength = 32; inp.value = p.name;
      inp.setAttribute('list', 'names'); inp.autocomplete = 'off';
      const ok = document.createElement('button'); ok.textContent = '保存'; ok.style.padding = '4px 8px'; ok.style.fontSize = '12px';
      const cancel = document.createElement('button'); cancel.className = 'ghost plain'; cancel.textContent = '取消';
      row.append(inp, ok, cancel);
      subEl.style.display = 'none';
      info.appendChild(row);
      inp.focus(); inp.select();

      const finish = () => { editingPerson = false; };
      const doCancel = () => { finish(); peopleSig = ''; renderPeople(); refresh(); };
      const doSave = async () => {
        const nn = inp.value.trim();
        if (!nn) { inp.focus(); toast('请输入新名字'); return; }
        if (nn === p.name) { doCancel(); return; }
        ok.disabled = true; cancel.disabled = true; inp.disabled = true;
        try {
          await api('/api/rename', {old: p.name, new: nn});
          toast(`已改名为「${nn}」`);
          finish();
          setTimeout(() => refresh(), 600);
        } catch (e) {
          toast('失败：' + e.message);
          ok.disabled = false; cancel.disabled = false; inp.disabled = false;
        }
      };
      ok.onclick = doSave;
      cancel.onclick = doCancel;
      inp.addEventListener('keydown', ev => {
        if (ev.key === 'Enter') doSave();
        else if (ev.key === 'Escape') doCancel();
      });
    };
    delBtn.onclick = async () => {
      if (editingPerson) return;
      if (!confirm(`删除已登记的人「${p.name}」？`)) return;
      try {
        await api('/api/forget', {name: p.name});
        toast(`已删除 ${p.name}`);
        setTimeout(() => refresh(), 500);
      } catch (e) { toast('失败：' + e.message); }
    };
    acts.append(renameBtn, delBtn);
    el.append(info, acts);
    wrap.appendChild(el);
  }
}

function renderPeople() {
  const g = state.gallery || [];
  const sig = JSON.stringify(g);
  if (sig === peopleSig) return;
  if (editingPerson) return;  // 正在改名时不打断
  peopleSig = sig;
  buildPeople();
}

// ---------- 识别记录 ----------
function renderEvents(force) {
  const ev = state.events || [];
  const sig = JSON.stringify(ev);
  if (!force && sig === eventsSig) return;
  eventsSig = sig;
  const wrap = $('events');
  wrap.innerHTML = '';
  $('eventsEmpty').style.display = ev.length ? 'none' : 'block';
  for (const e of ev) {
    const row = document.createElement('div'); row.className = 'event';
    row.appendChild(makeAvatar(e.name, e.thumb));
    const nm = document.createElement('span'); nm.className = 'nm'; nm.textContent = e.name;
    const meta = document.createElement('span'); meta.className = 'meta';
    meta.textContent = `${fmtTime(e.ts)} · 相似度 ${Math.round((e.similarity || 0) * 100)}%`;
    row.append(nm, meta);
    wrap.appendChild(row);
  }
}

// ---------- 上传照片登记 ----------
function setUploadBusy(busy) {
  const lbl = $('upLabel');
  if (!lbl) return;
  lbl.classList.toggle('busy', busy);
  $('upName').disabled = busy;
}
function fileToJpegDataUrl(file, maxSide = 1280, quality = 0.9) {
  return new Promise((resolve, reject) => {
    const url = URL.createObjectURL(file);
    const img = new Image();
    img.onload = () => {
      try {
        const scale = Math.min(1, maxSide / Math.max(img.naturalWidth, img.naturalHeight));
        const w = Math.max(1, Math.round(img.naturalWidth * scale));
        const h = Math.max(1, Math.round(img.naturalHeight * scale));
        const canvas = document.createElement('canvas');
        canvas.width = w; canvas.height = h;
        canvas.getContext('2d').drawImage(img, 0, 0, w, h);
        URL.revokeObjectURL(url);
        resolve(canvas.toDataURL('image/jpeg', quality));
      } catch (e) { URL.revokeObjectURL(url); reject(new Error('图片处理失败')); }
    };
    img.onerror = () => { URL.revokeObjectURL(url); reject(new Error('图片无法读取')); };
    img.src = url;
  });
}
async function uploadPhotos(files) {
  const arr = Array.from(files || []);
  if (!arr.length) return;
  const name = $('upName').value.trim();
  if (!name) { $('upName').focus(); toast('请先输入姓名'); $('upFiles').value = ''; return; }
  setUploadBusy(true);
  let okN = 0, failN = 0;
  for (let i = 0; i < arr.length; i++) {
    $('upStatus').textContent = `上传中 ${i + 1}/${arr.length}…`;
    try {
      const dataUrl = await fileToJpegDataUrl(arr[i]);
      const r = await api('/api/enroll_photo', {name, image: dataUrl});
      okN++;
      $('upStatus').textContent = r.message || `已登记 ${okN} 张`;
    } catch (e) {
      failN++;
      $('upStatus').textContent = `第 ${i + 1} 张失败：${e.message}`;
      toast(`第 ${i + 1} 张失败：${e.message}`);
    }
  }
  $('upFiles').value = '';
  setUploadBusy(false);
  if (okN) {
    $('upStatus').textContent = `完成：成功 ${okN} 张${failN ? `，失败 ${failN} 张` : ''}`;
    toast(`已登记 ${okN} 张${failN ? `，失败 ${failN} 张` : ''}`);
    refresh();
  }
}

function render() {
  const g = state.gallery || [], p = state.pending || [];
  $('stats').textContent = `已登记 ${g.length} 人 · 待认领 ${p.length} 个 · 识别记录 ${(state.events || []).length} 条`;
  renderPeople();
  renderPending();
  renderEvents();
}

async function refresh() {
  try {
    const j = await api('/api/state');
    state.gallery = j.gallery || [];
    state.pending = j.pending || [];
    state.events = j.events || [];
    state.updated = j.updated || 0;
    render();
  } catch (e) {
    $('stats').textContent = '连接机器人失败，重试中…';
  }
}
$('upFiles').addEventListener('change', ev => uploadPhotos(ev.target.files));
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
        self.declare_parameter("rename_topic", "/face_id/rename")
        self.declare_parameter("enroll_photo_topic", "/face_id/enroll_photo")
        self.declare_parameter("enroll_result_topic", "/face_id/enroll_result")

        self.faces_dir = os.path.expanduser(
            str(self.get_parameter("faces_dir").value))
        self.port = int(self.get_parameter("port").value)
        self.bind_address = str(self.get_parameter("bind_address").value)
        self.state_path = os.path.join(self.faces_dir, "state.json")
        self.pending_dir = os.path.join(self.faces_dir, "pending")
        self.people_dir = os.path.join(self.faces_dir, "people")

        self.pub_assign = self.create_publisher(
            String, str(self.get_parameter("assign_topic").value), 10)
        self.pub_dismiss = self.create_publisher(
            String, str(self.get_parameter("dismiss_topic").value), 10)
        self.pub_forget = self.create_publisher(
            String, str(self.get_parameter("forget_topic").value), 10)
        self.pub_rename = self.create_publisher(
            String, str(self.get_parameter("rename_topic").value), 10)
        self.pub_photo = self.create_publisher(
            CompressedImage, str(self.get_parameter("enroll_photo_topic").value), 10)
        self._lock = threading.Lock()
        self._waiters = {}
        self._result_sub = self.create_subscription(
            String, str(self.get_parameter("enroll_result_topic").value),
            self._on_enroll_result, 10)

        handler = _make_handler(self)
        self.httpd = ThreadingHTTPServer((self.bind_address, self.port), handler)
        self.httpd.daemon_threads = True
        self._thread = threading.Thread(
            target=self.httpd.serve_forever, daemon=True, name="face_id_web")
        self._thread.start()
        self.get_logger().info(
            "🌐 人脸认领页面已启动: http://%s:%d/ (faces_dir=%s)" %
            (self.bind_address, self.port, self.faces_dir))

    def _on_enroll_result(self, msg):
        parts = str(msg.data).split("\t", 2)
        if len(parts) < 2:
            return
        req_id, status = parts[0], parts[1]
        text = parts[2] if len(parts) > 2 else ""
        with self._lock:
            slot = self._waiters.get(req_id)
        if slot is None:
            return
        slot["status"] = status
        slot["message"] = text
        slot["event"].set()

    def enroll_photo(self, name, jpeg_bytes, timeout=15.0):
        """发布照片给 face_retina_node 处理并等待结果；返回 (ok, message)"""
        req_id = uuid.uuid4().hex[:12]
        slot = {"event": threading.Event(), "status": "", "message": ""}
        with self._lock:
            self._waiters[req_id] = slot
        try:
            img = CompressedImage()
            img.format = "jpeg"
            img.header.frame_id = "%s\t%s" % (req_id, name)
            img.data = array("B", jpeg_bytes)
            with self._lock:
                self.pub_photo.publish(img)
            if not slot["event"].wait(timeout):
                return False, "机器人处理超时"
            ok = (slot["status"] == "ok")
            text = slot["message"] or ("登记成功" if ok else "登记失败")
            return ok, text
        finally:
            with self._lock:
                self._waiters.pop(req_id, None)

    def publish(self, kind, data):
        with self._lock:
            if kind == "assign":
                self.pub_assign.publish(String(data=data))
            elif kind == "dismiss":
                self.pub_dismiss.publish(String(data=data))
            elif kind == "forget":
                self.pub_forget.publish(String(data=data))
            elif kind == "rename":
                self.pub_rename.publish(String(data=data))


def _safe_name(name):
    return isinstance(name, str) and 0 < len(name) <= 64 and not re.search(r"[\x00-\x1f\x7f]", name)


def _make_handler(node):
    thumb_re = re.compile(r"^[A-Za-z0-9_.-]+$")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send(self, status, body, ctype="application/json; charset=utf-8"):
            if isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(body)
            except BrokenPipeError:
                pass

        def _json(self, status, obj):
            self._send(status, json.dumps(obj, ensure_ascii=False))

        def _serve_thumb(self, directory, name):
            if not thumb_re.match(name) or "/" in name or ".." in name:
                self._json(400, {"error": "bad name"})
                return
            fp = os.path.join(directory, name)
            if not os.path.isfile(fp):
                self._json(404, {"error": "not found"})
                return
            try:
                with open(fp, "rb") as f:
                    data = f.read()
            except OSError:
                self._json(404, {"error": "not found"})
                return
            self._send(200, data, "image/jpeg")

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
                    data = {"updated": 0, "gallery": [], "pending": [], "events": []}
                self._json(200, data)
                return
            if path.startswith("/thumbs/"):
                self._serve_thumb(node.pending_dir, path[len("/thumbs/"):])
                return
            if path.startswith("/people_thumbs/"):
                self._serve_thumb(node.people_dir, path[len("/people_thumbs/"):])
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
            max_len = 10 * 1024 * 1024 if path == "/api/enroll_photo" else 8192
            if ln <= 0 or ln > max_len:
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
                elif path == "/api/rename":
                    old = str(body.get("old", "")).strip()
                    new = str(body.get("new", "")).strip()
                    if not _safe_name(old) or not _safe_name(new):
                        self._json(400, {"error": "姓名不合法"})
                        return
                    node.publish("rename", old + "\t" + new)
                    self._json(200, {"ok": True})
                elif path == "/api/enroll_photo":
                    name = str(body.get("name", "")).strip()
                    if not _safe_name(name):
                        self._json(400, {"error": "姓名不合法"})
                        return
                    img_b64 = body.get("image", "")
                    if not isinstance(img_b64, str) or not img_b64:
                        self._json(400, {"error": "缺少图片"})
                        return
                    if img_b64.startswith("data:") and "," in img_b64:
                        img_b64 = img_b64.split(",", 1)[1]
                    try:
                        jpeg = base64.b64decode(img_b64, validate=True)
                    except Exception:
                        self._json(400, {"error": "图片编码错误"})
                        return
                    if not jpeg:
                        self._json(400, {"error": "图片为空"})
                        return
                    if len(jpeg) > 6 * 1024 * 1024:
                        self._json(400, {"error": "图片过大（压缩后应小于 6MB）"})
                        return
                    ok, msg_text = node.enroll_photo(name, jpeg)
                    if ok:
                        self._json(200, {"ok": True, "message": msg_text})
                    else:
                        self._json(400, {"error": msg_text})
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

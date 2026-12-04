import json
import os
import subprocess
import tempfile
import threading
from urllib.parse import urlsplit

import requests
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

ALLOWED_EXPR = [
    "idle", "happy", "sad", "surprised", "angry", "confused",
    "sleep", "loading", "listening", "seek", "speaking",
]

TOOLS = [
    {
        "type": "function",
        "function": {
            "name": "look_at_person",
            "description": "抬头看向说话的人，并保持视线跟随一段时间",
            "parameters": {
                "type": "object",
                "properties": {
                    "look_seconds": {"type": "integer", "description": "保持跟随的秒数，默认60"}
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "set_cat_mode",
            "description": "打开或关闭自动找猫巡逻模式",
            "parameters": {
                "type": "object",
                "properties": {"enabled": {"type": "boolean"}},
                "required": ["enabled"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "go_sleep",
            "description": "停止跟踪和巡逻，回到睡姿进入睡眠",
            "parameters": {"type": "object", "properties": {}},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "set_expression",
            "description": "切换屏幕表情",
            "parameters": {
                "type": "object",
                "properties": {"name": {"type": "string", "enum": ALLOWED_EXPR}},
                "required": ["name"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "say",
            "description": "用扬声器语音回复用户（简短口语）",
            "parameters": {
                "type": "object",
                "properties": {"text": {"type": "string"}},
                "required": ["text"],
            },
        },
    },
]

SYSTEM_PROMPT = (
    "你是桌面机器人\"工友\"，有一只 4 轴机械臂和一块表情屏。"
    "用户说的话来自语音识别，可能有错别字，请按意图理解。"
    "你只能通过提供的工具执行动作；需要回应时调用 say，内容口语化、简短（不超过30字）。"
    "没有合适动作时，直接 say 礼貌回应。"
)


class VoiceRouter(Node):
    """LLM 意图路由 + 动作执行器：/voice/user_intent → DeepSeek tool calling → ROS 话题/HA TTS"""

    def __init__(self):
        super().__init__("voice_router")

        self.declare_parameter("ds_key_file", os.path.expanduser("~/secrets/ds.api"))
        self.declare_parameter("ds_url", "https://api.deepseek.com/chat/completions")
        self.declare_parameter("model", "deepseek-flash")
        self.declare_parameter("llm_timeout_s", 15.0)
        self.declare_parameter("ha_url", "http://homeassistant.local:8123/")
        self.declare_parameter("ha_token_file", os.path.expanduser("~/secrets/ha.token"))
        self.declare_parameter("tts_platform", "cloud")
        self.declare_parameter("tts_language", "zh-CN")
        # HA Cloud TTS 真实取值格式：<Voice>Neural||<style>（"Yunxia (cheerful)" 只是 UI 显示名）
        self.declare_parameter("tts_voice", "YunxiaNeural||cheerful")
        self.declare_parameter("player", "paplay")  # paplay(走 pulse) 或 aplay
        self.declare_parameter("aplay_device", "default")

        self.ds_url = str(self.get_parameter("ds_url").value)
        self.model = str(self.get_parameter("model").value)
        self.llm_timeout_s = float(self.get_parameter("llm_timeout_s").value)
        self.ha_url = str(self.get_parameter("ha_url").value).rstrip("/")
        self.tts_platform = str(self.get_parameter("tts_platform").value)
        self.tts_language = str(self.get_parameter("tts_language").value)
        self.tts_voice = str(self.get_parameter("tts_voice").value)
        self.player = str(self.get_parameter("player").value)
        self.aplay_device = str(self.get_parameter("aplay_device").value)

        self.ds_key = self._read_secret("ds_key_file")
        self.ha_token = self._read_secret("ha_token_file")

        self.sub_intent = self.create_subscription(
            String, "/voice/user_intent", self.on_intent, 10)
        self.pub_track = self.create_publisher(Bool, "/robot/is_tracking_person", 10)
        self.pub_cat = self.create_publisher(Bool, "/robot/cat_mode", 10)
        self.pub_expr = self.create_publisher(String, "/robot/expression", 10)
        self.pub_reply = self.create_publisher(String, "/voice/reply", 10)

        self._busy = threading.Lock()
        self.get_logger().info(f"🧠 voice_router 就绪 (model={self.model})")

    def _read_secret(self, param_name: str) -> str:
        path = str(self.get_parameter(param_name).value)
        try:
            with open(path, "r", encoding="utf-8") as f:
                return f.read().strip()
        except OSError as e:
            self.get_logger().error(f"读取密钥失败 {path}: {e}")
            raise

    # ---------- LLM ----------
    def _llm(self, text: str):
        payload = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": text[:500]},
            ],
            "tools": TOOLS,
            "tool_choice": "auto",
            "temperature": 0.3,
            "max_tokens": 300,
        }
        headers = {"Authorization": f"Bearer {self.ds_key}", "Content-Type": "application/json"}
        resp = requests.post(self.ds_url, headers=headers, json=payload, timeout=self.llm_timeout_s)
        resp.raise_for_status()
        return resp.json()["choices"][0]["message"]

    # ---------- 执行器 ----------
    def on_intent(self, msg: String):
        text = (msg.data or "").strip()
        if not text:
            return
        if not self._busy.acquire(blocking=False):
            self.get_logger().warn("上一条指令仍在处理，忽略本条")
            return
        try:
            self._handle(text)
        finally:
            self._busy.release()

    def _handle(self, text: str):
        self.get_logger().info(f"📥 意图: {text}")
        try:
            reply = self._llm(text)
        except Exception as e:
            self.get_logger().error(f"LLM 调用失败: {e}")
            self._expr("confused")
            return

        calls = reply.get("tool_calls") or []
        if not calls:
            content = (reply.get("content") or "").strip()
            if content:
                self.get_logger().info(f"💬 {content}")
                out = String()
                out.data = content
                self.pub_reply.publish(out)
                self._say(content)
            else:
                self._expr("confused")
            return

        for call in calls:
            fn = call.get("function", {})
            name = fn.get("name", "")
            try:
                args = json.loads(fn.get("arguments") or "{}")
            except ValueError:
                args = {}
            self.get_logger().info(f"⚙️ 执行 {name} {args}")
            try:
                self._execute(name, args)
            except Exception as e:
                self.get_logger().error(f"执行 {name} 失败: {e}")

    def _execute(self, name: str, args: dict):
        if name == "look_at_person":
            m = Bool()
            m.data = True
            self.pub_track.publish(m)
            self._expr("listening")
        elif name == "set_cat_mode":
            m = Bool()
            m.data = bool(args.get("enabled", False))
            self.pub_cat.publish(m)
        elif name == "go_sleep":
            for pub, val in ((self.pub_track, False), (self.pub_cat, False)):
                m = Bool()
                m.data = val
                pub.publish(m)
            self._expr("sleep")
        elif name == "set_expression":
            self._expr(str(args.get("name", "idle")))
        elif name == "say":
            self._say(str(args.get("text", ""))[:120])
        else:
            self.get_logger().warn(f"未知动作: {name}")

    def _expr(self, name: str):
        if name not in ALLOWED_EXPR:
            return
        m = String()
        m.data = name
        self.pub_expr.publish(m)

    # ---------- TTS ----------
    def _say(self, text: str):
        if not text:
            return
        t = threading.Thread(target=self._say_worker, args=(text,), daemon=True)
        t.start()

    def _say_worker(self, text: str):
        # 播放期间切说话表情，并每 0.4s 续发一次，压过 gaze 的 10s 表情心跳
        self._expr("speaking")
        stop = threading.Event()

        def _keep(stop_event=stop):
            while not stop_event.wait(0.4):
                self._expr("speaking")

        threading.Thread(target=_keep, daemon=True).start()
        try:
            self._say_worker_body(text)
        finally:
            stop.set()

    def _say_worker_body(self, text: str):
        headers = {"Authorization": f"Bearer {self.ha_token}", "Content-Type": "application/json"}
        try:
            r = requests.post(
                f"{self.ha_url}/api/tts_get_url",
                headers=headers,
                json={
                    "platform": self.tts_platform,
                    "message": text,
                    "language": self.tts_language,
                    "options": {"voice": self.tts_voice},
                },
                timeout=10.0,
            )
            r.raise_for_status()
            url = r.json().get("url", "")
            if not url:
                self.get_logger().error(f"TTS 无 url 返回: {r.text[:200]}")
                return
            # HA 经反向代理访问时会返回内网 url（机器人在外网不可达），统一改走公网入口
            parts = urlsplit(url)
            fetch_url = f"{self.ha_url}{parts.path}"
            if parts.query:
                fetch_url += f"?{parts.query}"
            audio = requests.get(fetch_url, headers={"Authorization": f"Bearer {self.ha_token}"}, timeout=10.0)
            audio.raise_for_status()
        except Exception as e:
            self.get_logger().error(f"TTS 请求失败: {e}")
            self._expr("confused")
            return

        with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
            f.write(audio.content)
            src = f.name
        wav = src + ".wav"
        env = dict(os.environ)
        env.setdefault("XDG_RUNTIME_DIR", "/run/user/1000")
        env.setdefault("PULSE_SERVER", "unix:/run/user/1000/pulse/native")
        ok = False
        try:
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", src, "-ar", "16000", "-ac", "1", wav],
                           check=True, timeout=10)
            if self.player == "aplay":
                cmd = ["aplay", "-q", "-D", self.aplay_device, wav]
            else:
                cmd = ["paplay", wav]
            subprocess.run(cmd, check=True, timeout=30, env=env)
            ok = True
        except Exception as e:
            self.get_logger().error(f"播放失败: {e}")
        finally:
            for p in (src, wav):
                try:
                    os.unlink(p)
                except OSError:
                    pass
        self._expr("listening" if ok else "confused")


def main(args=None):
    rclpy.init(args=args)
    node = VoiceRouter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

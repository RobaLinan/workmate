#!/usr/bin/env python3
"""本地 TTS 缓存播放

Home Assistant TTS 合成一次后，把**原始音频**（HA Cloud TTS 返回 mp3）直接缓存在本地
（默认 ~/.workmate_tts_cache/<sha1>.<ext>，旁附 .txt 便于排查对应文本）。
后续相同文本（同音色/平台/语言）直接播本地缓存，不再访问网络。

播放默认用 ffplay 直接播原始音频（不需要 ffmpeg 转 wav 的转码步骤）；
也兼容旧缓存里的 .wav 文件；player 仍可选 paplay/aplay（仅适合 wav）。
"""
import hashlib
import os
import subprocess
from urllib.parse import urlsplit

import requests

AUDIO_EXTS = {".mp3", ".wav", ".ogg", ".opus", ".flac", ".aac", ".m4a", ".mka", ".webm"}


def cache_key(text, platform, language, voice):
    raw = "%s|%s|%s|%s" % (platform, language, voice, text)
    return hashlib.sha1(raw.encode("utf-8")).hexdigest()


def _find_cached(cache_dir, key):
    """在缓存目录里找该 key 的音频文件（忽略 .txt 与临时文件）"""
    try:
        names = os.listdir(cache_dir)
    except OSError:
        return None
    for fn in names:
        if not fn.startswith(key + "."):
            continue
        if fn.endswith(".txt") or ".tmp." in fn:
            continue
        fp = os.path.join(cache_dir, fn)
        try:
            if os.path.isfile(fp) and os.path.getsize(fp) > 0:
                return fp
        except OSError:
            pass
    return None


def ensure_cached_audio(text, *, ha_url, ha_token, platform="cloud", language="zh-CN",
                        voice="YunxiaNeural||cheerful", cache_dir="~/.workmate_tts_cache",
                        timeout=10.0):
    """返回 (audio_path, from_cache)。缓存未命中时向 HA TTS 请求合成，原样保存音频文件。"""
    cache_dir = os.path.expanduser(cache_dir)
    os.makedirs(cache_dir, exist_ok=True)
    key = cache_key(text, platform, language, voice)
    cached = _find_cached(cache_dir, key)
    if cached:
        return cached, True

    base_url = ha_url.rstrip("/")
    headers = {"Authorization": "Bearer %s" % ha_token, "Content-Type": "application/json"}
    r = requests.post(
        "%s/api/tts_get_url" % base_url,
        headers=headers,
        json={
            "platform": platform,
            "message": text,
            "language": language,
            "options": {"voice": voice},
        },
        timeout=timeout,
    )
    r.raise_for_status()
    url = r.json().get("url", "")
    if not url:
        raise RuntimeError("TTS 无 url 返回: %s" % r.text[:200])
    # HA 经反向代理访问时会返回内网 url，统一改走配置的入口
    parts = urlsplit(url)
    fetch_url = "%s%s" % (base_url, parts.path)
    if parts.query:
        fetch_url += "?" + parts.query
    audio = requests.get(fetch_url, headers={"Authorization": "Bearer %s" % ha_token},
                         timeout=timeout)
    audio.raise_for_status()
    if not audio.content:
        raise RuntimeError("TTS 音频为空")

    ext = os.path.splitext(parts.path)[1].lower()
    if ext not in AUDIO_EXTS:
        ext = ".mp3"
    audio_path = os.path.join(cache_dir, key + ext)
    tmp_path = audio_path + ".tmp.%d" % os.getpid()
    with open(tmp_path, "wb") as f:
        f.write(audio.content)
    os.replace(tmp_path, audio_path)
    try:
        with open(os.path.join(cache_dir, key + ".txt"), "w", encoding="utf-8") as f:
            f.write(text)
    except OSError:
        pass
    return audio_path, False


def play_audio(audio_path, *, player="ffplay", aplay_device="default", timeout=30.0):
    env = dict(os.environ)
    env.setdefault("XDG_RUNTIME_DIR", "/run/user/%d" % os.getuid())
    env.setdefault("PULSE_SERVER", "unix:/run/user/%d/pulse/native" % os.getuid())
    if player == "aplay":
        cmd = ["aplay", "-q", "-D", aplay_device, audio_path]
    elif player == "paplay":
        cmd = ["paplay", audio_path]
    else:  # ffplay：直接解码播放原始音频（mp3 等），不需要转码
        cmd = ["ffplay", "-nodisp", "-autoexit", "-loglevel", "error", audio_path]
    subprocess.run(cmd, check=True, timeout=timeout, env=env,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def speak_cached(text, *, ha_url, ha_token, platform="cloud", language="zh-CN",
                 voice="YunxiaNeural||cheerful", player="ffplay", aplay_device="default",
                 cache_dir="~/.workmate_tts_cache", logger=None):
    """阻塞播放一段语音；返回 (ok, from_cache)"""
    from_cache = False
    try:
        audio_path, from_cache = ensure_cached_audio(
            text, ha_url=ha_url, ha_token=ha_token, platform=platform,
            language=language, voice=voice, cache_dir=cache_dir)
        play_audio(audio_path, player=player, aplay_device=aplay_device)
        if logger is not None:
            logger.info("%s: %s" % ("播放语音（缓存命中）" if from_cache else "播放语音（新合成已缓存）", text))
        return True, from_cache
    except Exception as e:
        if logger is not None:
            logger.error("语音播放失败: %s" % e)
        return False, from_cache

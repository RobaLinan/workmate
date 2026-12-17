#!/usr/bin/env python3
"""本地 TTS 缓存播放

Home Assistant TTS 合成一次后，把音频转成 16k 单声道 wav 缓存在本地
（默认 ~/.workmate_tts_cache/<sha1>.wav，旁附 .txt 便于排查对应文本）。
后续相同文本（同音色/平台/语言）直接播放本地缓存，不再访问网络与 ffmpeg。
"""
import hashlib
import os
import shutil
import subprocess
import tempfile
from urllib.parse import urlsplit

import requests


def cache_key(text, platform, language, voice):
    raw = "%s|%s|%s|%s" % (platform, language, voice, text)
    return hashlib.sha1(raw.encode("utf-8")).hexdigest()


def ensure_cached_wav(text, *, ha_url, ha_token, platform="cloud", language="zh-CN",
                      voice="YunxiaNeural||cheerful", cache_dir="~/.workmate_tts_cache",
                      timeout=10.0):
    """返回 (wav_path, from_cache)。缓存未命中时向 HA TTS 请求合成并落盘缓存。"""
    cache_dir = os.path.expanduser(cache_dir)
    os.makedirs(cache_dir, exist_ok=True)
    key = cache_key(text, platform, language, voice)
    wav = os.path.join(cache_dir, key + ".wav")
    if os.path.isfile(wav) and os.path.getsize(wav) > 44:
        return wav, True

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

    with tempfile.TemporaryDirectory() as td:
        src = os.path.join(td, "src.bin")
        tmpwav = os.path.join(td, "out.wav")
        with open(src, "wb") as f:
            f.write(audio.content)
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-i", src, "-ar", "16000", "-ac", "1", tmpwav],
            check=True, timeout=15)
        tmp_cache = wav + ".tmp.%d" % os.getpid()
        shutil.copyfile(tmpwav, tmp_cache)
        os.replace(tmp_cache, wav)
    try:
        with open(os.path.join(cache_dir, key + ".txt"), "w", encoding="utf-8") as f:
            f.write(text)
    except OSError:
        pass
    return wav, False


def play_wav(wav_path, *, player="paplay", aplay_device="default", timeout=30.0):
    env = dict(os.environ)
    env.setdefault("XDG_RUNTIME_DIR", "/run/user/%d" % os.getuid())
    env.setdefault("PULSE_SERVER", "unix:/run/user/%d/pulse/native" % os.getuid())
    if player == "aplay":
        cmd = ["aplay", "-q", "-D", aplay_device, wav_path]
    else:
        cmd = ["paplay", wav_path]
    subprocess.run(cmd, check=True, timeout=timeout, env=env)


def speak_cached(text, *, ha_url, ha_token, platform="cloud", language="zh-CN",
                 voice="YunxiaNeural||cheerful", player="paplay", aplay_device="default",
                 cache_dir="~/.workmate_tts_cache", logger=None):
    """阻塞播放一段语音；返回 (ok, from_cache)"""
    from_cache = False
    try:
        wav, from_cache = ensure_cached_wav(
            text, ha_url=ha_url, ha_token=ha_token, platform=platform,
            language=language, voice=voice, cache_dir=cache_dir)
        play_wav(wav, player=player, aplay_device=aplay_device)
        if logger is not None:
            logger.info("%s: %s" % ("播放语音（缓存命中）" if from_cache else "播放语音（新合成已缓存）", text))
        return True, from_cache
    except Exception as e:
        if logger is not None:
            logger.error("语音播放失败: %s" % e)
        return False, from_cache

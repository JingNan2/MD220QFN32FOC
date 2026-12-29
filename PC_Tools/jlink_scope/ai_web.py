# -*- coding: utf-8 -*-
"""给 AI 用的 JLinkScope Web 命令行客户端（通过本机 HTTP 驱动已运行的 Web 示波器）。

用法：
  python ai_web.py ping
  python ai_web.py connect
  python ai_web.py <cmd> '<json_args>'
  python ai_web.py batch - << 'EOF'
    {"commands": [...]}
  EOF

常用指令：ping / connect / disconnect / load_symbols / set_channels / set_view /
start / stop / clear_wave / read / write / snapshot / arm_trigger / batch
（写变量 write 需网页顶栏 AI AUTO 调试开关处于开启状态）
"""
import json
import os
import sys
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ENDPOINT_FILE = os.path.join(HERE, ".web_endpoint.json")


def send(cmd, args=None, timeout=45.0):
    if not os.path.isfile(ENDPOINT_FILE):
        raise RuntimeError("未找到 Web 示波器端点文件（%s），请先运行 start_web_scope.bat 启动 Web 版。" % ENDPOINT_FILE)
    with open(ENDPOINT_FILE, "r", encoding="utf-8") as f:
        ep = json.load(f)
    url = ep.get("url") or ("http://127.0.0.1:%s" % ep["port"])
    req = urllib.request.Request(
        url.rstrip("/") + "/api/ai",
        data=json.dumps({"cmd": cmd, "args": args or {}}, ensure_ascii=False).encode("utf-8"),
        headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def main():
    argv = sys.argv[1:]
    if not argv or argv[0] in ("-h", "--help", "help"):
        print(__doc__)
        return 0
    cmd = argv[0]
    raw = argv[1] if len(argv) > 1 else None
    args = {}
    if raw == "-" or (raw is None and not sys.stdin.isatty()):
        txt = sys.stdin.read().strip()
        args = json.loads(txt) if txt else {}
    elif raw:
        if raw.startswith("@"):
            with open(raw[1:], "r", encoding="utf-8") as f:
                args = json.load(f)
        else:
            args = json.loads(raw)
    try:
        resp = send(cmd, args)
    except Exception as e:
        print(json.dumps({"ok": False, "error": "%s: %s" % (type(e).__name__, e)}, ensure_ascii=False, indent=2))
        return 2
    indent = None if "--compact" in argv else 2
    print(json.dumps(resp, ensure_ascii=False, indent=indent))
    return 0 if resp.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())

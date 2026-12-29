# -*- coding: utf-8 -*-
"""AI AUTO 调试客户端（供 AI / 命令行给已打开的 JLinkScope 界面发指令）。

用法：
  python ai_client.py ping
  python ai_client.py status
  python ai_client.py <cmd> '<json_args>'
  python ai_client.py <cmd> - < args.json        (从 stdin 读取 JSON 参数)
  python ai_client.py batch - << 'EOF'
    {"commands": [{"cmd": "connect"}, ...]}
  EOF

可用指令（详细见 ai_bridge.py）：
  ping / connect / disconnect / load_symbols / set_channels / set_view /
  start / stop / clear_wave / read / write / snapshot / batch

示例：
  把转速放第1图，Id/Iq 放第2图，母线电压和 uq 放第3图，并立即开始：
  python ai_client.py batch - << 'EOF'
  {"commands":[
    {"cmd":"connect"},
    {"cmd":"set_channels","args":{
      "channels":[
        {"name":"g_spd.speed_fb_rpm","group":1},
        {"name":"g_il.iq","group":2},
        {"name":"g_il.id","group":2},
        {"name":"g_il.uq_q15","group":3},
        {"name":"g_board.udc_raw","group":4,"scale":0.007326,"unit":"V"}],
      "titles":{"1":"转速 rpm","2":"电流 A (Iq/Id)","3":"电压 uq","4":"母线电压 Udc (V)"},
      "window_s":2.0,"start":true}}
  ]}
  EOF
"""
import json
import os
import socket
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ENDPOINT_FILE = os.path.join(HERE, ".ai_bridge_endpoint.json")


def send(cmd, args=None, timeout=40.0):
    if not os.path.isfile(ENDPOINT_FILE):
        raise RuntimeError(
            "找不到 AI 端点文件（%s）。请先打开 JLinkScope 并勾选顶栏「AI AUTO 调试」，"
            "或用 start_jscope.bat --ai-auto 启动。" % ENDPOINT_FILE)
    with open(ENDPOINT_FILE, "r", encoding="utf-8") as f:
        ep = json.load(f)
    req = {"token": ep["token"], "cmd": cmd, "args": args or {}}
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(timeout)
    try:
        s.connect((ep.get("host", "127.0.0.1"), int(ep["port"])))
        s.sendall((json.dumps(req, ensure_ascii=False) + "\n").encode("utf-8"))
        buf = b""
        while not buf.endswith(b"\n"):
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
    finally:
        s.close()
    return json.loads(buf.decode("utf-8"))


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

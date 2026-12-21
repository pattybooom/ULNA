"""Tiny client for Fusion's local MCP server (Streamable HTTP).
usage: fmcp.py list | fmcp.py call <tool> <json-args-file-or-json>"""
import json, sys, os, urllib.request
URL = "http://127.0.0.1:27182/mcp"
SF = os.path.join(os.path.dirname(__file__), ".fmcp_session")

def post(body, sid=None):
    req = urllib.request.Request(URL, data=json.dumps(body).encode(), method="POST",
          headers={"Content-Type": "application/json", "Accept": "application/json, text/event-stream",
                   **({"MCP-Session-Id": sid} if sid else {})})
    with urllib.request.urlopen(req, timeout=600) as r:
        txt = r.read().decode()
        sid2 = r.headers.get("MCP-Session-Id") or sid
    if txt.startswith("event:") or txt.startswith("data:"):
        txt = "\n".join(l[5:] for l in txt.splitlines() if l.startswith("data:"))
    return (json.loads(txt) if txt.strip() else None), sid2

def session():
    if os.path.exists(SF):
        return open(SF).read().strip()
    res, sid = post({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-06-18",
                     "capabilities": {}, "clientInfo": {"name": "claude-code", "version": "1"}}})
    post({"jsonrpc": "2.0", "method": "notifications/initialized"}, sid)
    open(SF, "w").write(sid)
    return sid

def rpc(method, params):
    sid = session()
    try:
        res, _ = post({"jsonrpc": "2.0", "id": 2, "method": method, "params": params}, sid)
    except urllib.error.HTTPError as e:
        if e.code in (400, 404):
            os.remove(SF); sid = session()
            res, _ = post({"jsonrpc": "2.0", "id": 2, "method": method, "params": params}, sid)
        else:
            raise
    return res

if __name__ == "__main__":
    if sys.argv[1] == "list":
        r = rpc("tools/list", {})
        for t in r["result"]["tools"]:
            print("=" * 80); print(t["name"]); print(t.get("description", "")); print(json.dumps(t.get("inputSchema", {}), indent=1))
    else:
        a = sys.argv[3]
        args = json.load(open(a)) if os.path.exists(a) else json.loads(a)
        r = rpc("tools/call", {"name": sys.argv[2], "arguments": args})
        if "result" in r:
            for i, c in enumerate(r["result"].get("content", [])):
                if c.get("type") == "image" or "base64Data" in str(c)[:200]:
                    import base64
                    data = c.get("data") or c.get("base64Data")
                    out = os.environ.get("FMCP_IMG", "/tmp/fmcp.png")
                    open(out, "wb").write(base64.b64decode(data)); print("image ->", out)
                else:
                    t = c.get("text", str(c))
                    if '"base64Data"' in t:
                        import base64, re
                        j = json.loads(t); d = j.get("base64Data") or j.get("data")
                        out = os.environ.get("FMCP_IMG", "/tmp/fmcp.png")
                        open(out, "wb").write(base64.b64decode(d)); print("image ->", out)
                    else:
                        print(t)
            if r["result"].get("isError"): print("[isError]")
        else:
            print(json.dumps(r, indent=1))

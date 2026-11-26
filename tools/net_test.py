"""Telnet and WebSocket check. Sends only read-only commands (?, $I, $G, $CCSTAT); no motion, no settings.
Usage: net_test.py <ip> [--seconds N]
"""
import argparse, base64, os, re, socket, struct, sys, time

ap = argparse.ArgumentParser()
ap.add_argument("ip")
ap.add_argument("--telnet-port", type=int, default=23)
ap.add_argument("--ws-port", type=int, default=80)
ap.add_argument("--seconds", type=float, default=30, help="status report flood duration")
a = ap.parse_args()
fails = 0


def check(name, ok, detail=""):
    global fails
    fails += not ok
    print(("PASS " if ok else "FAIL ") + name + (f"  {detail}" if detail else ""), flush=True)


def recv_until(sock, pred, timeout=3):
    sock.settimeout(0.05)
    data, end = b"", time.time() + timeout
    while time.time() < end and not pred(data):
        try:
            d = sock.recv(65536)
            if not d:
                break
            data += d
        except socket.timeout:
            pass
    return data


# ---- Telnet (raw TCP)
t0 = time.time()
tel = socket.create_connection((a.ip, a.telnet_port), timeout=5)
check("telnet connect", True, f"{(time.time() - t0) * 1000:.0f} ms")
recv_until(tel, lambda d: False, 1)
tel.sendall(b"?")
r = recv_until(tel, lambda d: b">" in d)
check("telnet ?", b"<" in r and b">" in r, r.decode(errors="replace").strip()[:90])
tel.sendall(b"$I\n")
r = recv_until(tel, lambda d: b"ok" in d)
check("telnet $I", b"[IP:" in r and b"ok" in r, re.search(rb"\[IP:[^\]]*\]", r).group(0).decode() if b"[IP:" in r else "")
tel.sendall(b"$G\n")
r = recv_until(tel, lambda d: b"ok" in d)
check("telnet $G", b"[GC:" in r)
tel.sendall(b"$CCSTAT\n")
recv_until(tel, lambda d: b"ok" in d)  # reset the maximums

n, t0, rtt = 0, time.time(), []
while time.time() - t0 < a.seconds:
    s = time.time()
    tel.sendall(b"?")
    r = recv_until(tel, lambda d: b">" in d, 1)
    if b">" in r:
        n += 1
        rtt.append((time.time() - s) * 1000)
check(f"telnet {a.seconds:.0f} s status flood", n > a.seconds * 20,
      f"{n} reports, round trip median {sorted(rtt)[len(rtt) // 2]:.1f} ms, max {max(rtt):.1f} ms" if rtt else "")
tel.sendall(b"$CCSTAT\n")
r = recv_until(tel, lambda d: b"ok" in d).decode(errors="replace")
m = re.search(r"LIB us=(\d+)\|GAP us=(\d+)\|MISS=(\d+)", r)
print("  during flood:", m.group(0) if m else r.strip())

# ---- WebSocket
ws = socket.create_connection((a.ip, a.ws_port), timeout=5)
key = base64.b64encode(os.urandom(16)).decode()
ws.sendall((f"GET / HTTP/1.1\r\nHost: {a.ip}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Protocol: arduino\r\n\r\n").encode())
r = recv_until(ws, lambda d: b"\r\n\r\n" in d)
check("websocket handshake", r.startswith(b"HTTP/1.1 101"), r.split(b"\r\n")[0].decode(errors="replace"))


def ws_send(text):
    p = text.encode()
    mask = os.urandom(4)
    hdr = bytes([0x81, 0x80 | len(p)]) if len(p) < 126 else bytes([0x81, 0xFE]) + struct.pack(">H", len(p))
    ws.sendall(hdr + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(p)))


def ws_payloads(data):
    out = b""
    while len(data) >= 2:
        n, i = data[1] & 0x7F, 2
        if n == 126:
            n, i = struct.unpack(">H", data[2:4])[0], 4
        out += data[i:i + n]
        data = data[i + n:]
    return out


ws_send("?")
r = ws_payloads(recv_until(ws, lambda d: b">" in ws_payloads(d)))
check("websocket ?", b"<" in r, r.decode(errors="replace").strip()[:90])
ws_send("$I\n")
r = ws_payloads(recv_until(ws, lambda d: b"ok" in ws_payloads(d)))
check("websocket $I", b"[IP:" in r and b"ok" in r)
ws.close()
tel.close()
print("FAILED" if fails else "OK")
sys.exit(1 if fails else 0)

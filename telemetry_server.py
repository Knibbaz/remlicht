#!/usr/bin/env python3
"""
Live telemetry server: puts telemetry_monitor.py's stream on your phone.

Why this exists
    The Mac holds the BLE link, so it has to ride along with the bike. But you
    cannot read a laptop in a backpack, and you certainly cannot press keys on
    it. This serves a page your phone can open over the hotspot, which then
    does three things the laptop cannot:

      - shows the live chart on the handlebars
      - reports GPS speed back, which is the only measurement in this whole
        project that does not come out of the accelerometer being tested
      - offers press-and-hold marking, because a browser has keyup events and
        a terminal does not

    Data therefore flows BOTH ways: telemetry out over Server-Sent Events, and
    marks plus GPS back in over POST, where telemetry_monitor.py writes them
    into the same CSV as everything else.

Network setup (iPhone)
    1. Turn on Personal Hotspot on the phone.
    2. Join it from the Mac. Both are now on 172.20.10.x with the phone as
       gateway -- no router or internet needed, which is the point: this has to
       work on a road with no wifi.
    3. Start telemetry_monitor.py. It prints the https:// URL to open.

    Start the monitor AFTER joining the hotspot. The certificate is issued for
    the addresses the Mac holds at startup, and iOS rejects a certificate whose
    subjectAltName does not list the address you typed.

Why HTTPS, and the one-time trust step
    navigator.geolocation only exists in a secure context. Over plain http on
    a LAN address Safari does not prompt for permission -- it refuses, and no
    amount of settings-fiddling changes that. So this runs a small local CA and
    serves TLS from a certificate it signs.

    INSTALL THE CA ONCE, on each phone:
      1. Open https://<addr>:8443/ca.crt in SAFARI (not Bluefy -- only Safari
         hands a profile to Settings). Safari will warn about the certificate
         on the way in; tap "Show Details" -> "visit this website".
      2. Settings -> Profile Downloaded -> Install.
      3. Settings -> General -> About -> Certificate Trust Settings, and switch
         on "Remlicht Telemetry CA".

    After that every browser on the phone loads the page with no warning, and
    the CA survives changing hotspots -- only the server certificate is
    reissued when your address changes, and it is signed by the CA you already
    trust.

    Skipping the install and clicking through Safari's warning does work IN
    SAFARI, but only there. An app that embeds WKWebView -- Bluefy, notably --
    has no interstitial to click through and just fails to load the page with
    no useful error. If Bluefy will not open the page, this is why.

    It also matters for GPS: a geolocation grant is per-origin and does not
    survive an untrusted certificate, so without the install you re-grant
    permission on every visit.

Exposure
    This binds to every interface, with no authentication, and anything on the
    same network can read your telemetry and post fake marks into your CSV. On
    a personal hotspot that is you and nothing else. Do not run it on a cafe
    network and walk away.
"""

import json
import os
import queue
import re
import socket
import ssl
import subprocess
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
PAGE_PATH = HERE / "telemetry_live.html"
# Kept next to the recordings rather than in a temp dir: a certificate that
# changes every run is a certificate the phone has to be re-told to trust every
# run, which defeats the whole "install it once" route above.
TLS_DIR = Path("telemetry") / ".tls"

# Rolling backlog handed to a client the moment it connects, so a phone that
# joins mid-session sees a populated chart instead of an empty one that fills
# in over the next half minute.
BACKLOG = 600          # ~60 s at 10 Hz
# Per-client queue depth. A phone that has locked its screen stops reading;
# without a bound the queue would grow until the Mac ran out of memory. At this
# depth a client that falls more than ~30 s behind is dropped instead.
CLIENT_QUEUE_MAX = 300


def lan_addresses():
    """Every IPv4 address this machine currently answers on, loopback last.

    ifconfig rather than a hostname lookup: on macOS the hostname often
    resolves to nothing useful, and on a hotspot it resolves to nothing at all.
    """
    found = []
    try:
        out = subprocess.run(["ifconfig"], capture_output=True, text=True, timeout=5).stdout
        for m in re.finditer(r"inet (\d+\.\d+\.\d+\.\d+)", out):
            ip = m.group(1)
            if ip != "127.0.0.1" and ip not in found:
                found.append(ip)
    except (OSError, subprocess.SubprocessError):
        pass

    if not found:
        # Fallback: ask the routing table which source address it would pick.
        # connect() on UDP sends nothing, so this works without a reachable
        # peer -- but it fails outright when there is no route at all.
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.connect(("8.8.8.8", 53))
                found.append(s.getsockname()[0])
            finally:
                s.close()
        except OSError:
            pass

    found.append("127.0.0.1")
    return found


def _openssl(*args):
    subprocess.run(["openssl", *args], check=True, capture_output=True)


def ensure_ca():
    """The local certificate authority, generated once and then left alone.

    Deliberately separate from the server certificate, and deliberately NOT
    keyed on the machine's addresses. Installing and trusting a certificate on
    iOS is a five-step trip through Settings; doing that again every time the
    hotspot hands out a different subnet is not a workflow anyone sustains. The
    CA outlives every address change, and only the server certificate below is
    reissued.
    """
    TLS_DIR.mkdir(parents=True, exist_ok=True)
    ca_cert, ca_key = TLS_DIR / "ca.crt", TLS_DIR / "ca.key"
    if ca_cert.exists() and ca_key.exists():
        return ca_cert, ca_key
    _openssl("req", "-x509", "-newkey", "rsa:2048", "-sha256",
             "-days", "3650", "-nodes",
             "-keyout", str(ca_key), "-out", str(ca_cert),
             "-subj", "/CN=Remlicht Telemetry CA",
             "-addext", "basicConstraints=critical,CA:TRUE,pathlen:0",
             "-addext", "keyUsage=critical,keyCertSign,cRLSign")
    os.chmod(ca_key, 0o600)
    return ca_cert, ca_key


def ensure_cert(addresses):
    """Server certificate for `addresses`, signed by the local CA.

    WHY A CHAIN AND NOT ONE SELF-SIGNED CERTIFICATE. The obvious thing -- one
    `openssl req -x509` covering the addresses -- produces a certificate that
    is both CA:TRUE and the server's own leaf. Safari papers over that with its
    "visit this website anyway" interstitial, so it looks like it works. Any
    other client does not: an app embedding WKWebView (Bluefy, for one) gets a
    TLS failure with no interstitial to click through and simply refuses to
    load the page. iOS requires the leaf to be CA:FALSE with a real issuer
    above it, and trusting the mixed certificate does not change that.

    Every other iOS 13+ requirement is met here too, and each of them fails the
    same silent way: subjectAltName present (CN is ignored outright),
    extendedKeyUsage naming serverAuth, RSA 2048, SHA-256, and a lifetime
    under the 825-day ceiling.

    The address set is part of the filename, so joining a different hotspot
    mints a new leaf rather than silently serving one that names the old
    subnet. The CA it is signed by does not change, so the phone keeps
    trusting it without another trip through Settings.
    """
    ca_cert, ca_key = ensure_ca()

    tag = "-".join(sorted(addresses)).replace(".", "_")
    # Long address lists would blow past the filesystem's name limit; the hash
    # keeps it bounded while staying stable for a given set.
    if len(tag) > 60:
        tag = f"{len(addresses)}-{abs(hash(tag)) % (10 ** 12):012d}"
    chain = TLS_DIR / f"chain-{tag}.pem"
    key = TLS_DIR / f"key-{tag}.pem"
    if chain.exists() and key.exists():
        return chain, key, ca_cert

    san = ",".join([f"IP:{a}" for a in addresses] + ["DNS:localhost"])
    csr = TLS_DIR / f"req-{tag}.csr"
    leaf = TLS_DIR / f"leaf-{tag}.crt"
    ext = TLS_DIR / f"ext-{tag}.cnf"
    ext.write_text(
        "basicConstraints=critical,CA:FALSE\n"
        "keyUsage=critical,digitalSignature,keyEncipherment\n"
        "extendedKeyUsage=serverAuth\n"
        f"subjectAltName={san}\n"
    )
    try:
        _openssl("req", "-new", "-newkey", "rsa:2048", "-nodes",
                 "-keyout", str(key), "-out", str(csr),
                 "-subj", "/CN=remlicht-telemetry")
        _openssl("x509", "-req", "-in", str(csr), "-sha256",
                 "-CA", str(ca_cert), "-CAkey", str(ca_key), "-CAcreateserial",
                 # Comfortably under the 825-day ceiling iOS enforces on server
                 # certificates; anything longer is rejected on sight.
                 "-days", "397", "-extfile", str(ext), "-out", str(leaf))
        # Leaf first, issuer after: the order TLS requires when presenting a
        # chain, and getting it backwards fails only on strict clients.
        chain.write_text(leaf.read_text() + ca_cert.read_text())
    finally:
        for tmp in (csr, ext, leaf):
            tmp.unlink(missing_ok=True)
    os.chmod(key, 0o600)
    return chain, key, ca_cert


class LiveServer:
    """Fans telemetry out over SSE and takes marks and GPS fixes back in.

    Threading: the HTTP side runs in its own threads, the BLE side in the
    asyncio loop. publish() is called from the loop, on_event from HTTP
    threads. Everything crossing that line goes through a lock or a Queue --
    the CSV writer in particular is NOT thread-safe, so the callback given to
    on_event has to do its own locking.
    """

    def __init__(self, port=8443, on_event=None):
        self.port = port
        self.on_event = on_event or (lambda kind, payload: None)
        self._clients = []                 # list[queue.Queue]
        self._lock = threading.Lock()
        self._backlog = []
        self._httpd = None
        self._thread = None
        self.urls = []

    # ---- outbound ----

    def publish(self, event):
        """Hand one event to every connected browser. Never blocks the caller."""
        line = json.dumps(event, separators=(",", ":"))
        with self._lock:
            self._backlog.append(line)
            if len(self._backlog) > BACKLOG:
                del self._backlog[:-BACKLOG]
            dead = []
            for q in self._clients:
                try:
                    q.put_nowait(line)
                except queue.Full:
                    # A client this far behind is not going to catch up; drop it
                    # and let the browser's EventSource reconnect on its own.
                    dead.append(q)
            for q in dead:
                self._clients.remove(q)

    def _subscribe(self):
        q = queue.Queue(maxsize=CLIENT_QUEUE_MAX)
        with self._lock:
            backlog = list(self._backlog)
            self._clients.append(q)
        return q, backlog

    def _unsubscribe(self, q):
        with self._lock:
            if q in self._clients:
                self._clients.remove(q)

    # ---- lifecycle ----

    def start(self):
        if not PAGE_PATH.exists():
            raise FileNotFoundError(f"{PAGE_PATH} ontbreekt")

        addresses = lan_addresses()
        chain, key, ca_cert = ensure_cert(addresses)

        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *args):
                pass  # the telemetry stream is the interesting output, not this

            def _send(self, code, body=b"", ctype="text/plain; charset=utf-8", extra=None):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                for k, v in (extra or {}).items():
                    self.send_header(k, v)
                self.end_headers()
                if body:
                    self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    self._send(200, PAGE_PATH.read_bytes(), "text/html; charset=utf-8")
                elif path in ("/ca.crt", "/cert.pem"):
                    # The CA, so the phone can install and trust it once and
                    # keep trusting every server certificate issued afterwards.
                    # Public material only -- never a private key.
                    #
                    # application/x-x509-ca-cert with a .crt filename is what
                    # makes iOS offer the "configuration profile" flow. Served
                    # inline rather than as an attachment: a Content-Disposition
                    # attachment header sends iOS down the Files-app route
                    # instead, where the profile never gets installed.
                    self._send(200, ca_cert.read_bytes(),
                               "application/x-x509-ca-cert",
                               {"Content-Disposition": "inline; filename=remlicht-ca.crt"})
                elif path == "/stream":
                    self._stream()
                else:
                    self._send(404, b"not found")

            def _stream(self):
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache, no-store")
                self.send_header("Connection", "keep-alive")
                # Chunked would need framing we do not want to hand-roll; SSE is
                # an open-ended body, so drop to HTTP/1.0 semantics and let the
                # connection close define the end.
                self.protocol_version = "HTTP/1.0"
                self.end_headers()

                q, backlog = server._subscribe()
                try:
                    for line in backlog:
                        self.wfile.write(f"data: {line}\n\n".encode())
                    self.wfile.flush()
                    while True:
                        try:
                            line = q.get(timeout=15)
                        except queue.Empty:
                            # Comment frame: keeps the hotspot's NAT from
                            # reaping an idle connection, and lets us notice a
                            # phone that vanished.
                            self.wfile.write(b": keepalive\n\n")
                            self.wfile.flush()
                            continue
                        self.wfile.write(f"data: {line}\n\n".encode())
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    server._unsubscribe(q)

            def do_POST(self):
                path = self.path.split("?")[0]
                if path not in ("/mark", "/gps"):
                    self._send(404, b"not found")
                    return
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    # A body this large is not a GPS fix or a mark; refuse it
                    # rather than read an unbounded amount into memory.
                    if n > 64 * 1024:
                        self._send(413, b"too large")
                        return
                    payload = json.loads(self.rfile.read(n) or b"{}")
                    if not isinstance(payload, dict):
                        raise ValueError("expected an object")
                except (ValueError, json.JSONDecodeError) as e:
                    self._send(400, str(e).encode())
                    return
                try:
                    server.on_event(path.lstrip("/"), payload)
                except ValueError as e:
                    # The handler rejected the contents -- that is the client's
                    # mistake, not ours, and 500 would send the page hunting
                    # for a server fault that does not exist.
                    self._send(400, str(e).encode())
                    return
                except Exception as e:  # a bad mark must not kill the server
                    self._send(500, str(e).encode())
                    return
                self._send(204)

        self._httpd = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        self._httpd.daemon_threads = True
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(certfile=str(chain), keyfile=str(key))
        self._httpd.socket = ctx.wrap_socket(self._httpd.socket, server_side=True)

        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()

        self.urls = [f"https://{a}:{self.port}/" for a in addresses]
        return self.urls

    def stop(self):
        if self._httpd:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None

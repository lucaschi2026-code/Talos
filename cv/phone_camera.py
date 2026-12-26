"""Use a phone as the camera: it opens a web page on this laptop, and the page sends pictures back.

Nothing is installed on the phone. Safari only allows the camera on an https page, so this makes
its own certificate (kept in cv/.phone_cert, never committed); Safari warns about it once.
Pictures go straight from the phone to this laptop over the local network. The address has a random
key in it, so other devices on the Wi-Fi can't send pictures.
"""

import json
import secrets
import shutil
import socket
import ssl
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

CERT_DIR = Path(__file__).resolve().parent / ".phone_cert"
PORT = 8443
MAX_BYTES = 12_000_000

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Talos camera</title><style>
body{margin:0;background:#111;color:#fff;font:18px -apple-system,sans-serif;text-align:center}
video{width:100%;max-height:72vh;background:#000}
button{font-size:24px;padding:14px 30px;margin:12px;border:0;border-radius:12px;background:#2a7;color:#fff}
#s{font-size:22px;padding:8px;min-height:30px}</style></head><body>
<video id="v" playsinline muted autoplay></video><div id="s">Turn the phone sideways, then tap Start.</div>
<button id="b">Start camera</button>
<script>
const v=document.getElementById('v'),s=document.getElementById('s'),b=document.getElementById('b');
const c=document.createElement('canvas');let on=false,lock=null;
const say=t=>{s.textContent=t};
async function awake(){try{lock=await navigator.wakeLock.request('screen')}catch(e){}}
document.addEventListener('visibilitychange',()=>{if(on&&document.visibilityState==='visible')awake()});
b.onclick=async()=>{
  try{
    v.srcObject=await navigator.mediaDevices.getUserMedia({audio:false,video:{facingMode:'environment',
      width:{ideal:1920},height:{ideal:1080}}});
    await v.play();
  }catch(e){say('Camera problem: '+e.message);return}
  b.style.display='none';awake();if(!on){on=true;loop()}
};
async function loop(){
  while(true){
    const t=performance.now();
    try{
      if(v.videoWidth&&document.visibilityState==='visible'){
        c.width=v.videoWidth;c.height=v.videoHeight;c.getContext('2d').drawImage(v,0,0);
        const blob=await new Promise(r=>c.toBlob(r,'image/jpeg',0.88));
        const r=await fetch(location.pathname.replace(/\\/$/,'')+'/frame',{method:'POST',body:blob});
        say(r.ok?(await r.json()).status:'The laptop refused the picture.');
      }
    }catch(e){say('Lost the laptop. Is the program still running?');await new Promise(r=>setTimeout(r,1000))}
    await new Promise(r=>setTimeout(r,Math.max(10,120-(performance.now()-t))));
  }
}
</script></body></html>"""


def lan_address():
    """This laptop's address on the local network. Opens a socket but sends nothing."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            raise SystemExit("This laptop isn't on a network. Connect it to the same Wi-Fi as the phone.") from None


def find_openssl():
    for path in (shutil.which("openssl"), r"C:\Program Files\Git\mingw64\bin\openssl.exe",
                 r"C:\Program Files\Git\usr\bin\openssl.exe"):
        if path and Path(path).exists():
            return path
    raise SystemExit("Couldn't find openssl, which comes with Git for Windows. Install Git, then try again.")


def certificate(address, folder=CERT_DIR):
    """(cert, key) for this address. Reused while the address stays the same, so Safari only asks once."""
    cert, key, made_for = folder / "cert.pem", folder / "key.pem", folder / "address.txt"
    if cert.exists() and key.exists() and made_for.exists() and made_for.read_text() == address \
            and time.time() - cert.stat().st_mtime < 300 * 86400:
        return cert, key
    folder.mkdir(exist_ok=True)
    (folder / ".gitignore").write_text("*\n")
    done = subprocess.run([find_openssl(), "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "365",
                           "-subj", "/CN=Talos camera", "-addext", f"subjectAltName=IP:{address}",
                           "-addext", "extendedKeyUsage=serverAuth", "-keyout", str(key), "-out", str(cert)],
                          capture_output=True, text=True)
    if done.returncode:
        raise SystemExit(f"openssl couldn't make a certificate:\n{done.stderr}")
    made_for.write_text(address)
    return cert, key


class _Server(ThreadingHTTPServer):
    daemon_threads = True

    def finish_request(self, request, client_address):
        # The TLS handshake runs here, in the connection's own thread, so a slow phone can't block others
        request.settimeout(20)
        with self.tls.wrap_socket(request, server_side=True) as secure:
            self.RequestHandlerClass(secure, client_address, self)

    def handle_error(self, request, client_address):
        pass            # phones drop connections all the time; the viewer shows when pictures stop


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def reply(self, code, body, kind):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.rstrip("/") == "/" + self.server.camera.key:
            self.reply(200, PAGE.encode(), "text/html; charset=utf-8")
        else:
            self.reply(404, b"not found", "text/plain")

    def do_POST(self):
        size = int(self.headers.get("Content-Length") or 0)
        if self.path != f"/{self.server.camera.key}/frame" or not 0 < size <= MAX_BYTES:
            self.close_connection = True
            self.rfile.read(max(0, min(size, 65536)))   # closing with it unread can lose the reply
            self.reply(404, b"not found", "text/plain")
            return
        self.server.camera.put(self.rfile.read(size))
        self.reply(200, json.dumps({"status": self.server.camera.status}).encode(), "application/json")


class PhoneCamera:
    """`with PhoneCamera() as cam:` then show cam.url (or cam.qr()) and call cam.read()."""

    def __init__(self, address=None, port=PORT, cert_dir=CERT_DIR):
        self.address = address or lan_address()
        self.status = "Connected."          # shown on the phone
        self._jpeg, self._time, self._number = None, 0.0, 0
        self._lock = threading.Lock()
        try:
            self.server = _Server((self.address, port), _Handler)
        except OSError as e:
            raise SystemExit(f"Couldn't open port {port}: {e}. Is this program already running?") from None
        self.server.camera = self
        self.server.tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        self.server.tls.load_cert_chain(*certificate(self.address, cert_dir))
        # The key is kept, so a page still open on the phone carries on when the program restarts
        kept = Path(cert_dir) / "page_key.txt"
        if not kept.exists():
            kept.write_text(secrets.token_urlsafe(9))
        self.key = kept.read_text().strip()
        self.url = f"https://{self.address}:{self.server.server_address[1]}/{self.key}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.server.shutdown()
        self.server.server_close()

    def put(self, jpeg):
        with self._lock:
            self._jpeg, self._time, self._number = jpeg, time.monotonic(), self._number + 1

    def age(self):
        """Seconds since the last picture, or None if there hasn't been one."""
        return time.monotonic() - self._time if self._number else None

    def read(self, after=0):
        """(picture, its number) if one newer than `after` has come in, else (None, after)."""
        with self._lock:
            jpeg, number = self._jpeg, self._number
        if number <= after:
            return None, after
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR), number

    def qr(self, size=420):
        code = cv2.QRCodeEncoder.create().encode(self.url)
        code = cv2.copyMakeBorder(code, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        n = size // code.shape[0]           # whole pixels per square: uneven ones sometimes can't be read
        code = cv2.resize(code, None, fx=n, fy=n, interpolation=cv2.INTER_NEAREST)
        spare = size - code.shape[0]
        code = cv2.copyMakeBorder(code, spare // 2, spare - spare // 2, spare // 2, spare - spare // 2,
                                  cv2.BORDER_CONSTANT, value=255)
        return cv2.cvtColor(code, cv2.COLOR_GRAY2BGR)

"""
Mobile Web Audio Broadcaster.
Lightweight SSE (Server-Sent Events) server that streams voice announcements
to connected mobile browsers using the Web Speech API for real-time robotic
voice alerts on the user's phone.

Uses only Python stdlib (http.server + threading) — zero external dependencies.
"""

from __future__ import annotations
import json
import logging
import queue
import socket
import threading
import time
from http.server import HTTPServer, BaseHTTPRequestHandler
from typing import List, Optional

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Global broadcast bus: list of per-client queues
# ---------------------------------------------------------------------------
_client_queues: List[queue.Queue] = []
_client_queues_lock = threading.Lock()


def broadcast_announcement(text: str) -> None:
    """Push an announcement to all connected SSE clients."""
    payload = json.dumps({"text": text, "ts": time.time()})
    with _client_queues_lock:
        dead: List[queue.Queue] = []
        for q in _client_queues:
            try:
                q.put_nowait(payload)
            except queue.Full:
                dead.append(q)
        for q in dead:
            _client_queues.remove(q)


def _register_client() -> queue.Queue:
    q: queue.Queue = queue.Queue(maxsize=200)
    with _client_queues_lock:
        _client_queues.append(q)
    return q


def _unregister_client(q: queue.Queue) -> None:
    with _client_queues_lock:
        try:
            _client_queues.remove(q)
        except ValueError:
            pass


# ---------------------------------------------------------------------------
# Mobile HTML page — premium dark glassmorphism UI with Web Speech API
# ---------------------------------------------------------------------------
MOBILE_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<title>UAV-X Voice Alerts</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=JetBrains+Mono:wght@400;600;700&family=Inter:wght@400;500;600;700&display=swap" rel="stylesheet">
<style>
*,*::before,*::after{box-sizing:border-box;margin:0;padding:0}
:root{
  --bg:#0a0e17;--card:rgba(16,22,36,0.85);--border:rgba(0,212,255,0.15);
  --cyan:#00d4ff;--green:#00ff9d;--amber:#ffbe0b;--red:#ff3a5e;
  --text:#e0e6f0;--muted:#6b7a99;
}
html,body{height:100%;overflow:hidden}
body{
  font-family:'Inter',system-ui,sans-serif;background:var(--bg);color:var(--text);
  display:flex;flex-direction:column;align-items:center;
  background-image:
    radial-gradient(ellipse 60% 40% at 50% 0%,rgba(0,212,255,0.08),transparent),
    radial-gradient(ellipse 50% 50% at 80% 100%,rgba(0,255,157,0.05),transparent);
}

/* Header */
.header{
  width:100%;padding:20px 16px 12px;text-align:center;
  border-bottom:1px solid var(--border);
  background:linear-gradient(180deg,rgba(0,212,255,0.06) 0%,transparent 100%);
}
.header h1{
  font-family:'JetBrains Mono',monospace;font-size:1.1rem;font-weight:700;
  letter-spacing:2px;text-transform:uppercase;
  background:linear-gradient(135deg,var(--cyan),var(--green));
  -webkit-background-clip:text;-webkit-text-fill-color:transparent;
}
.header .subtitle{font-size:0.7rem;color:var(--muted);margin-top:4px;letter-spacing:1px}

/* Status bar */
.status-bar{
  display:flex;align-items:center;gap:8px;padding:8px 16px;width:100%;
  font-family:'JetBrains Mono',monospace;font-size:0.7rem;color:var(--muted);
}
.status-dot{width:8px;height:8px;border-radius:50%;background:var(--red);flex-shrink:0}
.status-dot.active{background:var(--green);box-shadow:0 0 8px var(--green);animation:pulse 2s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:0.5}}

/* Control Toolbar */
.control-toolbar{
  display:flex;gap:12px;width:100%;max-width:440px;padding:8px 16px;
}
.test-voice-btn, .mini-activate-btn{
  flex:1;padding:12px 16px;border-radius:12px;
  font-family:'JetBrains Mono',monospace;font-size:0.8rem;font-weight:700;
  letter-spacing:1px;text-transform:uppercase;cursor:pointer;
  transition:all 0.25s ease;
}
.test-voice-btn{
  background:linear-gradient(135deg,rgba(0,212,255,0.15),rgba(0,212,255,0.05));
  border:1.5px solid var(--cyan);color:var(--cyan);
  box-shadow:0 0 15px rgba(0,212,255,0.15);
}
.test-voice-btn:hover{
  background:linear-gradient(135deg,rgba(0,212,255,0.3),rgba(0,212,255,0.15));
  box-shadow:0 0 25px rgba(0,212,255,0.35);transform:translateY(-1px);
}
.test-voice-btn:active{transform:translateY(0)}
.mini-activate-btn{
  background:rgba(255,58,94,0.1);border:1.5px solid var(--red);color:var(--red);
}
.mini-activate-btn.active{
  background:rgba(0,255,157,0.1);border:1.5px solid var(--green);color:var(--green);
}

/* Activation Overlay */
.activation-overlay{
  position:fixed;inset:0;z-index:999;
  display:flex;flex-direction:column;align-items:center;justify-content:center;
  background:rgba(10,14,23,0.92);
  backdrop-filter:blur(16px);-webkit-backdrop-filter:blur(16px);
  padding:24px;text-align:center;
  transition:opacity 0.35s ease,visibility 0.35s ease;
}
.activation-overlay.hidden{
  opacity:0;visibility:hidden;pointer-events:none;
}
.overlay-card{
  max-width:420px;width:100%;
  background:rgba(16,22,36,0.96);
  border:1.5px solid rgba(0,212,255,0.3);
  border-radius:22px;padding:34px 24px;
  box-shadow:0 0 50px rgba(0,212,255,0.18),inset 0 1px 0 rgba(255,255,255,0.06);
  display:flex;flex-direction:column;align-items:center;gap:18px;
}
.overlay-icon{
  font-size:3.2rem;
  filter:drop-shadow(0 0 16px rgba(0,212,255,0.6));
}
.overlay-title{
  font-family:'JetBrains Mono',monospace;font-size:1.15rem;font-weight:700;
  color:var(--text);letter-spacing:1px;
}
.overlay-desc{
  font-size:0.85rem;color:var(--muted);line-height:1.5;
}
.overlay-activate-btn{
  width:100%;padding:18px 24px;
  border:2px solid var(--cyan);border-radius:14px;
  background:linear-gradient(135deg,rgba(0,212,255,0.22),rgba(0,255,157,0.15));
  color:var(--cyan);font-family:'JetBrains Mono',monospace;font-size:0.95rem;
  font-weight:700;letter-spacing:1.5px;text-transform:uppercase;
  cursor:pointer;transition:all 0.3s ease;
  box-shadow:0 0 30px rgba(0,212,255,0.25);
}
.overlay-activate-btn:hover{
  background:linear-gradient(135deg,rgba(0,212,255,0.35),rgba(0,255,157,0.25));
  box-shadow:0 0 45px rgba(0,212,255,0.45);transform:translateY(-2px);
}
.overlay-activate-btn:active{transform:translateY(0)}

/* Log container */
.log-container{
  flex:1;width:100%;overflow-y:auto;padding:8px 12px 80px;
  -webkit-overflow-scrolling:touch;
}
.log-entry{
  display:flex;gap:10px;align-items:flex-start;
  padding:10px 12px;margin-bottom:6px;
  border-radius:10px;border:1px solid var(--border);
  background:var(--card);
  backdrop-filter:blur(12px);-webkit-backdrop-filter:blur(12px);
  animation:slideIn 0.35s cubic-bezier(0.22,1,0.36,1);
}
@keyframes slideIn{from{opacity:0;transform:translateY(12px)}to{opacity:1;transform:translateY(0)}}
.log-entry .icon{
  flex-shrink:0;width:28px;height:28px;border-radius:8px;
  display:flex;align-items:center;justify-content:center;font-size:0.85rem;
  background:rgba(0,212,255,0.1);border:1px solid rgba(0,212,255,0.2);
}
.log-entry .content{flex:1;min-width:0}
.log-entry .text{
  font-family:'JetBrains Mono',monospace;font-size:0.82rem;font-weight:600;
  color:var(--text);line-height:1.35;word-break:break-word;
}
.log-entry .time{font-size:0.65rem;color:var(--muted);margin-top:3px}

/* Speaking indicator */
.speaking-indicator{
  display:none;position:fixed;bottom:20px;left:50%;transform:translateX(-50%);
  padding:8px 20px;border-radius:20px;
  background:rgba(0,212,255,0.15);border:1px solid var(--cyan);
  backdrop-filter:blur(10px);
  font-family:'JetBrains Mono',monospace;font-size:0.7rem;color:var(--cyan);
  letter-spacing:1px;z-index:100;
}
.speaking-indicator.active{display:flex;align-items:center;gap:8px}
.speaking-indicator .bars{display:flex;gap:2px;align-items:center}
.speaking-indicator .bar{
  width:3px;background:var(--cyan);border-radius:2px;
  animation:barAnim 0.8s ease-in-out infinite;
}
.speaking-indicator .bar:nth-child(1){height:8px;animation-delay:0s}
.speaking-indicator .bar:nth-child(2){height:14px;animation-delay:0.15s}
.speaking-indicator .bar:nth-child(3){height:10px;animation-delay:0.3s}
.speaking-indicator .bar:nth-child(4){height:16px;animation-delay:0.45s}
.speaking-indicator .bar:nth-child(5){height:8px;animation-delay:0.6s}
@keyframes barAnim{0%,100%{transform:scaleY(0.5)}50%{transform:scaleY(1.2)}}

/* Counter */
.counter{
  position:fixed;top:12px;right:12px;
  padding:4px 10px;border-radius:10px;
  background:rgba(0,212,255,0.1);border:1px solid var(--border);
  font-family:'JetBrains Mono',monospace;font-size:0.65rem;color:var(--muted);
  z-index:50;
}
</style>
</head>
<body>

<div class="activation-overlay" id="activationOverlay">
  <div class="overlay-card">
    <div class="overlay-icon">&#128266;</div>
    <div class="overlay-title">UAV-X AUDIO DISPATCH</div>
    <div class="overlay-desc">Browser autoplay policies require user activation before real-time flight annunciation audio can be synthesised.</div>
    <button class="overlay-activate-btn" id="activateBtn" onclick="activateAudio()">
      [ CLICK TO ACTIVATE AUDIO ]
    </button>
  </div>
</div>

<div class="header">
  <h1>&#9992; UAV-X Voice Alerts</h1>
  <div class="subtitle">Real-Time Mission Annunciator</div>
</div>

<div class="status-bar">
  <div class="status-dot" id="statusDot"></div>
  <span id="statusText">Disconnected</span>
</div>

<div class="control-toolbar">
  <button class="test-voice-btn" id="testVoiceBtn" onclick="testVoice()">
    [ TEST VOICE ]
  </button>
  <button class="mini-activate-btn" id="miniActivateBtn" onclick="activateAudio()">
    &#9889; AUDIO: OFF
  </button>
</div>

<div class="log-container" id="logContainer"></div>

<div class="speaking-indicator" id="speakingIndicator">
  <div class="bars"><div class="bar"></div><div class="bar"></div><div class="bar"></div><div class="bar"></div><div class="bar"></div></div>
  <span>SPEAKING</span>
</div>

<div class="counter" id="counter">0 alerts</div>

<script>
let activated = false;
let alertCount = 0;
let evtSource = null;

// Handle asynchronous voice loading
let voices = [];
function loadVoices() {
  if (typeof window !== 'undefined' && 'speechSynthesis' in window) {
    voices = window.speechSynthesis.getVoices();
    console.log("Loaded TTS voices:", voices.length);
  }
}
loadVoices();
if (typeof window !== 'undefined' && 'speechSynthesis' in window) {
  if (speechSynthesis.onvoiceschanged !== undefined) {
    speechSynthesis.onvoiceschanged = loadVoices;
  }
}

function getIcon(text) {
  const t = text.toLowerCase();
  if (t.includes('armed')) return '&#128296;';
  if (t.includes('ascending') || t.includes('takeoff') || t.includes('taking off')) return '&#128640;';
  if (t.includes('altitude')) return '&#128200;';
  if (t.includes('point of interest') || t.includes('poi')) return '&#128205;';
  if (t.includes('completed') || t.includes('returning') || t.includes('landing')) return '&#9989;';
  if (t.includes('mission')) return '&#127942;';
  return '&#128266;';
}

function addLogEntry(text) {
  const container = document.getElementById('logContainer');
  const now = new Date();
  const timeStr = now.toLocaleTimeString('en-IN', {hour:'2-digit',minute:'2-digit',second:'2-digit',hour12:false,timeZone:'Asia/Kolkata'});

  const entry = document.createElement('div');
  entry.className = 'log-entry';
  entry.innerHTML = `
    <div class="icon">${getIcon(text)}</div>
    <div class="content">
      <div class="text">${text}</div>
      <div class="time">${timeStr} IST</div>
    </div>
  `;
  container.prepend(entry);

  while (container.children.length > 50) container.removeChild(container.lastChild);

  alertCount++;
  document.getElementById('counter').textContent = alertCount + (alertCount === 1 ? ' alert' : ' alerts');
}

function activateAudio() {
  activated = true;

  // Execute silent wake-up utterance to unlock the audio context
  if ('speechSynthesis' in window) {
    window.speechSynthesis.cancel();
    const unlock = new SpeechSynthesisUtterance('');
    window.speechSynthesis.speak(unlock);
    loadVoices();
    if (speechSynthesis.onvoiceschanged !== undefined) {
      speechSynthesis.onvoiceschanged = loadVoices;
    }
  }

  const overlay = document.getElementById('activationOverlay');
  if (overlay) overlay.classList.add('hidden');

  const miniBtn = document.getElementById('miniActivateBtn');
  if (miniBtn) {
    miniBtn.classList.add('active');
    miniBtn.innerHTML = '&#9989; AUDIO: ACTIVE';
  }

  connectSSE();

  // Keep speechSynthesis alive on iOS/Chrome (prevents silence pausing)
  setInterval(() => {
    if ('speechSynthesis' in window && window.speechSynthesis.paused) {
      window.speechSynthesis.resume();
    }
  }, 5000);
}

function testVoice() {
  if (!activated) {
    activateAudio();
  }
  speak("Audio bridge verified");
}

function speak(text) {
  if (!('speechSynthesis' in window) || !activated) return;

  // Cancel pending stuck utterances
  window.speechSynthesis.cancel();

  const utterance = new SpeechSynthesisUtterance(text);
  utterance.rate = 1.05;
  utterance.pitch = 0.9;

  // Attach utterance to an active voice (fallback to default)
  if (voices.length > 0) {
    const preferred = voices.find(v => v.lang.startsWith('en') && (v.name.includes('Natural') || v.name.includes('Google') || v.name.includes('Samantha') || v.name.includes('Daniel') || v.name.includes('Alex'))) ||
                      voices.find(v => v.lang.startsWith('en')) ||
                      voices[0];
    if (preferred) utterance.voice = preferred;
  }

  const indicator = document.getElementById('speakingIndicator');
  utterance.onstart = () => { if (indicator) indicator.classList.add('active'); };
  utterance.onend = () => { if (indicator) indicator.classList.remove('active'); };
  utterance.onerror = (e) => {
    console.error("TTS error:", e);
    if (indicator) indicator.classList.remove('active');
  };

  window.speechSynthesis.speak(utterance);
}

function connectSSE() {
  if (evtSource) { try { evtSource.close(); } catch(e) {} }
  evtSource = new EventSource('/events');

  evtSource.onopen = () => {
    document.getElementById('statusDot').classList.add('active');
    document.getElementById('statusText').textContent = 'Connected — Listening for announcements';
  };

  evtSource.onmessage = (event) => {
    try {
      const data = JSON.parse(event.data);
      if (data && data.text) {
        addLogEntry(data.text);
        speak(data.text);
      }
    } catch(e) { console.error('Parse error', e); }
  };

  evtSource.onerror = () => {
    document.getElementById('statusDot').classList.remove('active');
    document.getElementById('statusText').textContent = 'Reconnecting...';
  };
}

// Auto-connect SSE on load to receive text log entries even before audio activation
connectSSE();
</script>
</body>
</html>"""


# ---------------------------------------------------------------------------
# HTTP Request Handler
# ---------------------------------------------------------------------------
class _MobileAudioHandler(BaseHTTPRequestHandler):
    """Handles / (HTML page) and /events (SSE stream)."""

    # Suppress default request logging
    def log_message(self, format, *args):
        pass

    def do_GET(self):
        if self.path == "/" or self.path == "/index.html":
            self._serve_html()
        elif self.path == "/events":
            self._serve_sse()
        elif self.path == "/health":
            self._serve_health()
        elif self.path.startswith("/say"):
            self._serve_say()
        else:
            self.send_error(404)

    def _serve_say(self):
        """Trigger a voice announcement via GET /say?text=Hello"""
        from urllib.parse import urlparse, parse_qs
        query = parse_qs(urlparse(self.path).query)
        text = query.get("text", [""])[0]
        if text:
            broadcast_announcement(text)
            body = json.dumps({"sent": text}).encode()
        else:
            body = json.dumps({"error": "missing ?text= parameter"}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _serve_html(self):
        content = MOBILE_HTML.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(content)

    def _serve_health(self):
        body = json.dumps({"status": "ok", "clients": len(_client_queues)}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _serve_sse(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()

        client_q = _register_client()
        try:
            # Initial keepalive comment
            self.wfile.write(b": connected\n\n")
            self.wfile.flush()

            while True:
                try:
                    payload = client_q.get(timeout=15.0)
                    self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                    self.wfile.flush()
                except queue.Empty:
                    # Send keepalive comment every 15s to prevent connection timeout
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            _unregister_client(client_q)


class _ThreadedHTTPServer(HTTPServer):
    """HTTPServer that handles each request in a new daemon thread."""
    daemon_threads = True
    allow_reuse_address = True

    def process_request(self, request, client_address):
        t = threading.Thread(target=self.process_request_thread, args=(request, client_address), daemon=True)
        t.start()

    def process_request_thread(self, request, client_address):
        try:
            self.finish_request(request, client_address)
        except Exception:
            self.handle_error(request, client_address)
        finally:
            self.shutdown_request(request)


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------
_server_instance: Optional[_ThreadedHTTPServer] = None
_server_thread: Optional[threading.Thread] = None


def start_mobile_audio_server(port: int = 8080) -> str:
    """
    Start the mobile audio broadcaster on 0.0.0.0:<port> in a background daemon thread.
    Returns the URL string to display to the user.
    """
    global _server_instance, _server_thread

    if _server_instance is not None:
        logger.info("[MobileAudio] Server already running.")
        return _get_url(port)

    try:
        _server_instance = _ThreadedHTTPServer(("0.0.0.0", port), _MobileAudioHandler)
    except OSError as e:
        logger.warning("[MobileAudio] Could not bind to port %d: %s", port, e)
        return ""

    _server_thread = threading.Thread(target=_server_instance.serve_forever, daemon=True, name="MobileAudioServer")
    _server_thread.start()

    url = _get_url(port)
    logger.info("[MobileAudio] ✦ Mobile Voice Alert server started on %s", url)
    return url


def stop_mobile_audio_server() -> None:
    """Gracefully shut down the mobile audio server."""
    global _server_instance, _server_thread
    if _server_instance:
        try:
            _server_instance.shutdown()
            _server_instance.server_close()
        except Exception:
            pass
        _server_instance = None
        _server_thread = None
        logger.info("[MobileAudio] Server stopped.")


def _get_url(port: int) -> str:
    """Return the public URL for mobile clients to connect to.

    The server binds on 0.0.0.0 and is reachable via the Azure VM's public IP.
    The private VNet IP (172.16.0.4) is NOT routable from external devices.
    """
    # Azure VM public IP (verified via ifconfig.me / ipinfo.io)
    return f"http://172.198.48.84:{port}"


if __name__ == "__main__":
    import argparse
    import signal

    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")
    parser = argparse.ArgumentParser(description="UAV-X Mobile Voice Alert Server")
    parser.add_argument("--port", type=int, default=8080, help="Port to listen on (default: 8080)")
    args = parser.parse_args()

    url = start_mobile_audio_server(port=args.port)
    print("\n" + "=" * 60)
    print("  UAV-X MOBILE VOICE ALERT SERVER ACTIVE")
    print("=" * 60)
    print(f"  Public Mobile URL: {url}")
    print(f"  Localhost URL:     http://localhost:{args.port}")
    print(f"  Test Audio Endpoint: http://localhost:{args.port}/say?text=Hello")
    print("=" * 60)
    print("Press Ctrl+C to stop.\n")

    stop_event = threading.Event()

    def _sigint_handler(sig, frame):
        print("\nStopping server...")
        stop_event.set()

    signal.signal(signal.SIGINT, _sigint_handler)
    try:
        stop_event.wait()
    finally:
        stop_mobile_audio_server()



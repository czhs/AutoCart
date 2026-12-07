"""Minimal order web page + REST stub (stdlib only, no ROS).

  GET  /                 order page (phone friendly)
  GET  /api/shelves      {"shelves": [...], "home": {...}}
  GET  /api/status       state machine status (+ last report)
  POST /api/order        {"items": [{"shelf_id": "A", "tag_id": 3, "name": "soup", "width": 0.05}]} -> 202 {"order_id"}
                         400 invalid, 409 busy
  POST /api/cancel       first cancel: stop picking and go home; second: stop where it is
  POST /api/resume       {"cliff_override": false} operator acknowledgement after a stop / cliff / fault; also
                         the "next phase" button in step_mode. cliff_override=true is only accepted with a token.

Shared token: if `token` is set, every /api/ POST needs header "X-AutoCart-Token: <token>" (or ?token=). A server on a
non-loopback address never runs without one (resolve_token generates it and the node prints the URL).
The stop is software (DISARM / STOP) or unplugging the battery J1 (elec rev C9: no hardware e-stop); this page is not a
safety device.
"""
import ipaddress
import json
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from .order import OrderError, parse_order
from .state_machine import Busy

MAX_BODY = 16384

PAGE = """<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>AutoCart orders</title><style>
body{font-family:system-ui,sans-serif;margin:16px;max-width:640px;background:#fafafa;color:#222}
fieldset{border:1px solid #ccc;border-radius:8px;margin:8px 0;padding:8px}
button{font-size:1rem;padding:8px 14px;margin:4px 4px 4px 0;border-radius:6px;border:1px solid #888;background:#fff}
button.primary{background:#1d5fd1;color:#fff;border-color:#1d5fd1}button.warn{background:#c62828;color:#fff;border-color:#c62828}
input,select{font-size:1rem;padding:4px;margin:2px}pre{background:#fff;border:1px solid #ddd;padding:8px;overflow:auto;font-size:.8rem}
#state{font-weight:600;font-size:1.1rem}.paused{color:#c62828}
</style></head><body>
<h2>AutoCart</h2>
<div id="state">...</div>
<div id="hint" style="color:#c62828;font-weight:700;font-size:1.3rem"></div>
<fieldset><legend>New order</legend>
<div>Shelf <select id="shelf"></select> Tag id <input id="tag" type="number" min="0" max="586" value="0" style="width:5em">
Width (m) <input id="width" type="number" step="0.005" min="0" placeholder="opt" style="width:5em">
Name <input id="name" style="width:7em"></div>
<button onclick="addItem()">Add item</button><button onclick="items=[];draw()">Clear</button>
<ol id="items"></ol><button class="primary" onclick="send()">Submit order</button></fieldset>
<fieldset><legend>Operator</legend>
<button onclick="post('/api/resume',{cliff_override:false})">Resume / next step</button>
<button class="warn" onclick="post('/api/cancel',{})">Cancel order</button></fieldset>
<div id="msg"></div><h3>Items</h3><pre id="res"></pre><h3>Events</h3><pre id="ev"></pre>
<script>
let items=[];const tok=new URLSearchParams(location.search).get('token')||'';
function hdr(){return {'Content-Type':'application/json','X-AutoCart-Token':tok}}
function draw(){document.getElementById('items').innerHTML=items.map(i=>`<li>${i.name||''} tag ${i.tag_id} @ ${i.shelf_id}${i.width?' '+i.width+' m':''}</li>`).join('')}
function addItem(){const w=parseFloat(document.getElementById('width').value);
 const it={shelf_id:document.getElementById('shelf').value,tag_id:parseInt(document.getElementById('tag').value)};
 if(!isNaN(w)&&w>0)it.width=w;const n=document.getElementById('name').value;if(n)it.name=n;items.push(it);draw()}
async function post(u,b){const r=await fetch(u,{method:'POST',headers:hdr(),body:JSON.stringify(b)});
 const j=await r.json().catch(()=>({}));document.getElementById('msg').textContent=r.status+' '+JSON.stringify(j);return r}
async function send(){if(!items.length)return;const r=await post('/api/order',{items});if(r.status==202){items=[];draw()}}
async function poll(){try{const s=await (await fetch('/api/status')).json();
 const st=document.getElementById('state');st.textContent=`${s.state} ${s.order_id||''} item ${s.item_index} ${s.phase||''} | safety ${s.safety} ${s.safety_reasons.join(',')}`+(s.state=='PAUSED'?` | PAUSED: ${s.pause_reason}${s.needs_operator?' - press Resume when safe':''}`:'');
 st.className=s.state=='PAUSED'?'paused':'';
 document.getElementById('hint').textContent=s.operator_hint||'';
 const its=s.items.length?s.items:(s.last_report?s.last_report.items:[]);
 document.getElementById('res').textContent=its.map(i=>`${i.index} ${i.name} ${i.status} ${i.reason||''} ${i.detail||''}`).join('\\n')+(s.last_report&&!s.items.length?'':'');
 document.getElementById('ev').textContent=s.events.slice().reverse().map(e=>`${e.t} ${e.level} ${e.msg}`).join('\\n')}catch(e){}
 setTimeout(poll,1000)}
fetch('/api/shelves').then(r=>r.json()).then(j=>{document.getElementById('shelf').innerHTML=j.shelves.map(s=>`<option>${s}</option>`).join('')});
poll();
</script></body></html>"""


class MissionController:
    """Glue between the web handler and the state machine: validates, then runs each order in a worker thread."""

    def __init__(self, sm, shelf_map, on_report=None):
        self.sm = sm
        self.shelf_map = shelf_map
        self.on_report = on_report or (lambda report: None)
        self._thread = None

    def submit(self, data):
        order = parse_order(data, self.shelf_map)          # raises OrderError
        validate = getattr(self.sm, 'validate_order', None)
        if validate is not None:
            validate(order)                                # module rules (SO-100 R5 item rule): raises OrderError
        self.sm.try_start(order)                           # raises Busy

        def work():
            report = self.sm.run_order(order)
            self.on_report(report)
        self._thread = threading.Thread(target=work, name='mission-order', daemon=True)
        self._thread.start()
        return order

    def join(self, timeout=None):
        if self._thread is not None:
            self._thread.join(timeout)


def make_handler(ctrl: MissionController, token=''):
    class Handler(BaseHTTPRequestHandler):
        server_version = 'AutoCartMission/1.0'

        def log_message(self, fmt, *args):     # keep the console quiet
            pass

        def _send(self, code, obj, ctype='application/json'):
            body = obj.encode() if isinstance(obj, str) else json.dumps(obj).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _auth(self):
            if not token:
                return True
            q = parse_qs(urlparse(self.path).query)
            return self.headers.get('X-AutoCart-Token') == token or q.get('token', [''])[0] == token

        def do_GET(self):  # noqa: N802
            path = urlparse(self.path).path
            if path in ('/', '/index.html'):
                return self._send(200, PAGE, 'text/html; charset=utf-8')
            if path == '/api/status':
                return self._send(200, ctrl.sm.status())
            if path == '/api/shelves':
                h = ctrl.shelf_map.home
                return self._send(200, dict(shelves=sorted(ctrl.shelf_map.shelves),
                                            home=dict(x=h.x, y=h.y, yaw=h.yaw)))
            return self._send(404, dict(error='not found'))

        def do_POST(self):  # noqa: N802
            path = urlparse(self.path).path
            if not self._auth():
                return self._send(403, dict(error='bad token'))
            try:
                n = int(self.headers.get('Content-Length') or 0)
            except ValueError:
                n = -1
            if n < 0 or n > MAX_BODY:
                return self._send(413, dict(error='body too large'))
            raw = self.rfile.read(n) if n else b'{}'
            try:
                data = json.loads(raw.decode('utf-8') or '{}')
            except (ValueError, UnicodeDecodeError):
                return self._send(400, dict(error='invalid JSON'))
            if path == '/api/order':
                try:
                    order = ctrl.submit(data)
                except OrderError as e:
                    return self._send(400, dict(error=str(e)))
                except Busy as e:
                    return self._send(409, dict(error=str(e)))
                return self._send(202, dict(order_id=order.order_id, items=len(order.items)))
            if path == '/api/cancel':
                if not ctrl.sm.busy:
                    return self._send(409, dict(error='no active order'))
                ctrl.sm.cancel()
                return self._send(200, dict(ok=True))
            if path == '/api/resume':
                cliff = bool(isinstance(data, dict) and data.get('cliff_override'))
                if cliff and not token:
                    return self._send(403, dict(error='cliff_override needs a web_token'))
                ctrl.sm.resume(cliff_override=cliff)
                return self._send(200, dict(ok=True))
            return self._send(404, dict(error='not found'))
    return Handler


def is_loopback(host):
    if host in ('localhost', ''):
        return host == 'localhost'
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def resolve_token(host, token):
    """(token, generated): a non-loopback server always gets a token (anyone on the hotspot could otherwise POST an
    order, which arms and drives the robot)."""
    if token or is_loopback(host):
        return token, False
    return secrets.token_urlsafe(6), True


def start_server(ctrl, host='127.0.0.1', port=8080, token=''):
    if not token and not is_loopback(host):
        raise ValueError('refusing to serve the order page on %s without a token (see resolve_token)' % host)
    srv = ThreadingHTTPServer((host, port), make_handler(ctrl, token))
    srv.daemon_threads = True
    th = threading.Thread(target=srv.serve_forever, name='mission-web', daemon=True)
    th.start()
    return srv

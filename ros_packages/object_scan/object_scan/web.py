"""The page that guides the person: live picture with the object outlined, the steps, what to do now, the
numbers so far and a few buttons. Served by the scan itself (stdlib only), in Cerebra's colours.

GET /            the page
GET /state       the guide's state (JSON)
GET /frame.jpg   the latest camera picture with the object outlined
POST /action     {"name": "capture" | "retake" | "skip" | "finish" | "restart" | "name", "value": ...}
"""

from __future__ import annotations

import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

VENDOR = Path(__file__).resolve().parent / "vendor"     # three.js for the 3-D view, so no internet is needed

PAGE = """<!doctype html><html lang=en><head><meta charset=utf-8>
<meta name=viewport content="width=device-width,initial-scale=1"><title>pib object scan</title>
<style>
:root{--bg:#041939;--panel:rgba(27,43,68,.94);--pink:#e10072;--blue:#0094df;--text:#dfe5ee;--dim:#9aa7b8;
--good:#8ee6bd;--warn:#f2b54a}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);
font:16px/1.45 "Titillium Web",system-ui,sans-serif}
header{padding:18px 24px 6px}h1{margin:0;font-size:26px}header p{margin:4px 0 0;color:var(--dim)}
main{display:grid;grid-template-columns:minmax(0,1.6fr) minmax(300px,1fr);gap:18px;padding:12px 24px 24px}
@media(max-width:900px){main{grid-template-columns:1fr}}
.panel{background:var(--panel);padding:18px;border-left:3px solid var(--pink)}
img{width:100%;display:block;background:#000;min-height:200px}
ol{list-style:none;padding:0;margin:0 0 14px;display:flex;flex-wrap:wrap;gap:6px}
ol li{padding:5px 10px;background:rgba(4,25,57,.7);color:var(--dim);font-size:14px}
ol li.done{color:var(--good)}ol li.now{background:var(--pink);color:#fff;font-weight:600}
.msg{font-size:20px;font-weight:600;margin:6px 0 8px}.warn{color:var(--warn);min-height:1.4em}
table{width:100%;border-collapse:collapse;margin:10px 0}td{padding:5px 0;border-bottom:1px solid rgba(255,255,255,.08)}
td:last-child{text-align:right;font-variant-numeric:tabular-nums}
button{font:inherit;padding:9px 16px;margin:4px 6px 0 0;border:1px solid var(--blue);background:transparent;
color:var(--blue);cursor:pointer}button.primary{background:var(--pink);border-color:var(--pink);color:#fff}
input{font:inherit;padding:8px 10px;background:rgba(4,25,57,.85);border:1px solid rgba(255,255,255,.2);color:#fff;width:100%}
.bar{height:6px;background:rgba(4,25,57,.9);margin:8px 0}.bar div{height:100%;background:var(--pink);width:0}
code{color:var(--good);word-break:break-all}
</style></head><body>
<header><h1>Object scan</h1><p>The OAK-D Lite measures the object while you turn it. Nothing on pib moves.</p></header>
<main><section class=panel><img id=frame alt="camera picture"></section>
<section class=panel>
<label for=name>Object name</label><input id=name onchange="act('name',this.value)">
<ol id=steps></ol><div class=msg id=msg></div><div class=warn id=warn></div>
<div class=bar><div id=bar></div></div>
<table id=nums></table>
<div><button class=primary onclick="act('capture')">Capture now</button><button onclick="act('retake')">Undo last view</button>
<button onclick="act('finish')">Finish with these views</button><button onclick="act('skip')">Skip noise</button>
<button onclick="act('restart')">Start over</button></div>
<div id=result></div></section></main>
<section class=panel id=viewer hidden style="margin:0 24px 24px">
<div style="display:flex;gap:12px;align-items:center;flex-wrap:wrap">
<h2 style="margin:0;font-size:20px;flex:1">The object in 3D</h2>
<button onclick="show('both')">Both</button><button onclick="show('mesh')">Scanned mesh</button>
<button onclick="show('shape')">Measured shape</button></div>
<p style="color:var(--dim);margin:6px 0 10px">Drag to turn, scroll to zoom. The scanned mesh is the surface each view saw;
the measured shape is the clean box or cylinder with the measured size. Both are in the folder as .glb files.</p>
<div id=three style="height:460px;background:#0d1117"></div></section>
<script type=importmap>{"imports":{"three":"./vendor/three/three.module.js","three/addons/":"./vendor/three/addons/"}}</script>
<script type=module>
import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
let scene, models = {}, started = false;
window.show = (which) => { if (!started) return;
  models.mesh && (models.mesh.visible = which !== 'shape');
  if (models.shape) { models.shape.visible = which !== 'mesh';
    models.shape.traverse(o => { if (o.material) { o.material.transparent = which === 'both'; o.material.opacity = which === 'both' ? 0.35 : 1; }}); } };
window.showModels = async (files) => {
  if (started) return; started = true;
  document.getElementById('viewer').hidden = false;
  const el = document.getElementById('three');
  const r = new THREE.WebGLRenderer({antialias: true}); r.setPixelRatio(Math.min(devicePixelRatio, 2));
  r.setSize(el.clientWidth, el.clientHeight); r.outputColorSpace = THREE.SRGBColorSpace;
  r.toneMapping = THREE.ACESFilmicToneMapping; el.appendChild(r.domElement);
  scene = new THREE.Scene(); scene.background = new THREE.Color(0x0d1117);
  const cam = new THREE.PerspectiveCamera(40, el.clientWidth / el.clientHeight, 0.001, 10);
  cam.position.set(0.18, 0.16, 0.22);
  const ctl = new OrbitControls(cam, r.domElement); ctl.target.set(0, 0.03, 0); ctl.enableDamping = true;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x2b3138, 1.4));
  const key = new THREE.DirectionalLight(0xffffff, 2); key.position.set(0.3, 0.6, 0.4); scene.add(key);
  scene.add(new THREE.GridHelper(0.4, 40, 0x3d434d, 0x21262d));
  const loader = new GLTFLoader();
  for (const [k, f] of Object.entries(files)) {
    try { const g = await loader.loadAsync('result/' + f + '?' + Date.now()); models[k] = g.scene; scene.add(g.scene); }
    catch (e) { console.warn(f, e); } }
  const box = new THREE.Box3().setFromObject(scene.children.at(-1) || scene);
  const size = box.getSize(new THREE.Vector3()).length() || 0.1; const c = box.getCenter(new THREE.Vector3());
  ctl.target.copy(c); cam.position.copy(c).add(new THREE.Vector3(1, 0.8, 1.2).multiplyScalar(size));
  window.show('both');
  (function loop() { requestAnimationFrame(loop); ctl.update(); r.render(scene, cam); })();
};
</script>
<script>
const LABEL={table:"Table",place:"Place",turn:"Turn",noise:"Noise",save:"Save"};
let named=false;
async function act(name,value){await fetch('action',{method:'POST',headers:{'Content-Type':'application/json'},
 body:JSON.stringify({name,value})});poll();}
function row(k,v){return `<tr><td>${k}</td><td>${v}</td></tr>`}
async function poll(){
 try{const s=await (await fetch('state')).json();
 if(!named){document.getElementById('name').value=s.name;named=true}
 const idx=s.steps.indexOf(s.step);
 document.getElementById('steps').innerHTML=s.steps.map((x,i)=>`<li class="${i<idx||s.step==='done'?'done':(i===idx?'now':'')}">${i+1} · ${LABEL[x]}</li>`).join('');
 document.getElementById('msg').textContent=s.message;document.getElementById('warn').textContent=s.warning||'';
 const total=1+s.views_needed+s.noise_spots.length;const got=(s.plane?1:0)+s.views+(s.step==='noise'||s.step==='save'||s.step==='done'?s.noise_spot:0);
 document.getElementById('bar').style.width=(s.step==='done'?100:Math.round(100*got/total))+'%';
 let t='';if(s.plane)t+=row('Camera above the table',(s.plane.height_m*100).toFixed(1)+' cm, tilted '+Math.round(s.plane.tilt_deg)+'°');
 t+=row('Views saved',s.views+' of '+s.views_needed);
 if(s.live){t+=row('Now ('+s.live.shape+')','height '+s.live.height+' mm · '+(s.live.shape==='cylinder'?'⌀ '+s.live.diameter:s.live.length+' × '+s.live.width)+' mm')}
 document.getElementById('nums').innerHTML=t;
 if(s.result){const r=s.result;document.getElementById('result').innerHTML='<p>'+r.shape+': '+
  Object.entries(r).filter(([k])=>k.endsWith('_m')).map(([k,v])=>k.replace('_m','')+' '+v+' mm').join(', ')+
  (r.noise?'<br>scatter while still: '+JSON.stringify(r.noise):'')+'</p><p>Saved in <code>'+r.folder+'</code></p>';}
 if(s.step==='done'&&s.result&&window.showModels){const f={shape:'object.glb'};if(s.result.mesh)f.mesh='object_scan_mesh.glb';window.showModels(f);}
 }catch(e){document.getElementById('warn').textContent='The scan program is not answering.'}
 document.getElementById('frame').src='frame.jpg?'+Date.now();}
setInterval(poll,400);poll();
</script></body></html>"""


def serve(guide, host: str, port: int, tries: int = 10) -> ThreadingHTTPServer:
    class H(BaseHTTPRequestHandler):
        def _send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):  # noqa: N802
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                self._send(200, PAGE.encode(), "text/html; charset=utf-8")
            elif path == "/state":
                self._send(200, json.dumps(guide.state()).encode(), "application/json")
            elif path == "/frame.jpg" and guide.overlay_jpg:
                self._send(200, guide.overlay_jpg, "image/jpeg")
            elif path.startswith("/vendor/"):
                root = VENDOR.resolve()
                f = (root / path[len("/vendor/"):]).resolve()
                if root in f.parents and f.is_file():
                    self._send(200, f.read_bytes(), "text/javascript" if f.suffix == ".js" else "text/plain")
                else:
                    self._send(404, b"not found", "text/plain")
            elif path.startswith("/result/") and guide.out_dir:
                root = guide.out_dir.resolve()
                f = (root / path[len("/result/"):]).resolve()
                if root in f.parents and f.is_file():
                    ctype = {".glb": "model/gltf-binary", ".json": "application/json",
                             ".jpg": "image/jpeg"}.get(f.suffix, "application/octet-stream")
                    self._send(200, f.read_bytes(), ctype)
                else:
                    self._send(404, b"not found", "text/plain")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):  # noqa: N802
            if self.path.split("?")[0] != "/action":
                return self._send(404, b"not found", "text/plain")
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return self._send(400, b"bad json", "text/plain")
            state = guide.action(str(body.get("name", "")), body.get("value"))
            self._send(200, json.dumps(state).encode(), "application/json")

        def log_message(self, *a):
            pass

    last: OSError | None = None
    for p in range(port, port + max(1, int(tries))):       # the next free port if a scan page is still open
        try:
            srv = _Server((host, p), H)
            break
        except OSError as e:
            last = e
    else:
        raise last
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


class _Server(ThreadingHTTPServer):
    # on Windows SO_REUSEADDR lets a second server take a port that is still in use: two scans, one address
    allow_reuse_address = os.name != "nt"

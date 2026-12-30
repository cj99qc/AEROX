#!/usr/bin/env python3
"""Local browser console for issuing single-drone package missions."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json, re, subprocess, threading
from pathlib import Path
from uuid import uuid4
ROOT=Path(__file__).resolve().parents[1]
if __package__:
    from .pads import COORDS, LABELS, INVENTORY, package
else:
    from pads import COORDS, LABELS, INVENTORY, package
process=None; lock=threading.Lock()
PAGE='''<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>AEROX Mission Console</title><style>body{font:16px system-ui;background:#101820;color:#edf5f7;max-width:760px;margin:40px auto;padding:20px}h1{color:#56d5c1}textarea,input,button{font:inherit;padding:12px;border-radius:8px;border:1px solid #456;background:#182731;color:white}textarea{width:96%;height:76px}button{background:#007e78;cursor:pointer;margin:10px 6px 10px 0}pre{white-space:pre-wrap;background:#17242b;padding:14px;border-radius:8px;min-height:110px}.muted{color:#a8c0c7}</style><h1>AEROX · Mission Console</h1><p class="muted">Type or speak a task. Example: pick up a package at A, drop it at D, return home.</p><textarea id="task">Pick up package at A, deliver to D, return home</textarea><p>B–H use the package on the pad<br>'''+INVENTORY+'''</p><p>Home A only · Package dimensions cm (L × W × H) <input id="length" type="number" min="1" max="100" value="20"><input id="width" type="number" min="1" max="100" value="10"><input id="height" type="number" min="1" max="100" value="5"><p>Estimated mass <b id="mass">0.25 kg</b> · density 250 kg/m³ · limit 0.50 kg</p> <label><input id="physx" type="checkbox" checked> Isaac PhysX</label></p><button onclick="voice()">🎙 Speak</button><button onclick="submitTask()">Launch mission</button><pre id="out">Ready. Pads A–H available. One drone at a time.</pre><pre id="progress"></pre><script>function el(id){return document.getElementById(id)}function calc(){let v=Number(el('length').value)*Number(el('width').value)*Number(el('height').value)/1e6*250;el('mass').textContent=v.toFixed(3)+' kg'+(v>.5?' · TOO HEAVY':'')}['length','width','height'].forEach(id=>el(id).oninput=calc);calc();async function voice(){let R=window.SpeechRecognition||window.webkitSpeechRecognition;if(!R){out.textContent='Speech recognition unavailable. Type your task.';return}let r=new R();r.onresult=e=>task.value=e.results[0][0].transcript;r.onerror=e=>out.textContent='Microphone error: '+e.error;r.start()}async function submitTask(){out.textContent='Planning…';let r=await fetch('/mission',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({task:el('task').value,dimensions_cm:['length','width','height'].map(id=>Number(el(id).value)),physx:el('physx').checked})});out.textContent=(await r.json()).message}async function poll(){document.getElementById("progress").textContent=await (await fetch('/status')).text();setTimeout(poll,1800)}setTimeout(poll,1800)</script>'''
def plan(text):
    text = re.sub(r"\ba\s+(?:package|parcel|box)\b", "package", text.lower())
    pads = re.findall(r"\b([a-h])\b", text)
    if len(pads) == 3 and pads[-1] == "a" and "return" in text:
        pads.pop()
    if len(pads) != 2 or pads[0] == pads[1]:
        raise ValueError("Specify two different pads, e.g. pick up at A, deliver to D.")
    start, end = [LABELS.index(c.upper()) for c in pads]
    if end == 0:
        raise ValueError("A is reserved for automatic return. Choose delivery pad B through H.")
    return [0, end] if start == 0 else [0, start, end]


def status():
    with lock:
        if process is None:
            return "Ready."
        code = process.poll()
        lines = launch_log.read_text(errors="replace").splitlines()
        refusals = [line for line in lines if line.startswith("OVERWEIGHT ")]
        if refusals:
            return refusals[-1] + ("\nDocked at A." if code == 0 else "" if code is None else "\nReturn interrupted. See " + str(launch_log))
        if code is None:
            return "Starting or running Isaac Sim…"
        details = [line for line in lines if any(key in line for key in
                   ("Error:", "error:", "ABORTED", "COMPLETED", "Set ISAACSIM_PATH"))]
        return ("Mission completed" if code == 0 else f"Launch or mission failed (exit {code})") + "\n" + "\n".join((details or lines)[-4:]) + f"\nLog: {launch_log}"


class Handler(BaseHTTPRequestHandler):
 def log_message(self,*a): pass
 def do_GET(self):
  global process
  if self.path=='/':
   b=PAGE.encode(); self.send_response(200); self.send_header('Content-Type','text/html; charset=utf-8'); self.end_headers(); self.wfile.write(b); return
  if self.path=='/status':
   m=status()
   self.send_response(200); self.end_headers(); self.wfile.write(m.encode()); return
  self.send_error(404)
 def do_POST(self):
  global process, launch_log
  try:
   d=json.loads(self.rfile.read(int(self.headers.get('Content-Length','0')))); stops=plan(d['task']); raw=d.get('dimensions_cm',(20,10,5))
   if len(stops)==3:
    _,_,raw=package(COORDS[stops[1]],0,None)
   if not isinstance(raw,(list,tuple)) or len(raw)!=3 or any(v is None for v in raw): raise ValueError('Enter length, width, and height in centimetres.')
   dims=tuple(float(v) for v in raw); payload=(dims[0]*dims[1]*dims[2]/1e6)*250
   if len(dims)!=3 or any(v<=0 or v>100 for v in dims): raise ValueError('Each package dimension must be from 1 to 100 cm.')
   if len(stops)==2 and not 0<payload<=.5: raise ValueError(f'Weight check refused pickup. Estimated package mass is {payload:.3f} kg, over the 0.50 kg limit.')
   route=';'.join(f'{COORDS[i][0]},{COORDS[i][1]}' for i in stops); cmd=['bash','scripts/isaac.sh','single','--route',route]
   if len(stops)==2: cmd.extend(['--package-cm',','.join(str(v) for v in dims)])
   if d.get('physx'): cmd.append('--physx')
   with lock:
    if process is not None and process.poll() is None: raise ValueError('A mission is already running.')
    launch_log=ROOT/"artifacts"/"single"/f"launch-{uuid4().hex}.log"
    launch_log.parent.mkdir(parents=True,exist_ok=True)
    with launch_log.open("w") as log:
     process=subprocess.Popen(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
   m='Route '+' → '.join(LABELS[i] for i in stops+[0])+f' · size {dims} cm · estimated {payload:.3f} kg. Launched. Coordinates: '+', '.join(f'{LABELS[i]} {COORDS[i]}' for i in stops)
  except Exception as e: m='Could not launch: '+str(e)
  b=json.dumps({'message':m}).encode(); self.send_response(200); self.send_header('Content-Type','application/json'); self.end_headers(); self.wfile.write(b)
if __name__=='__main__':
 print('AEROX Mission Console at http://127.0.0.1:8765',flush=True); ThreadingHTTPServer(('127.0.0.1',8765),Handler).serve_forever()

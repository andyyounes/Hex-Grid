"""
Builds index.html: an interactive page with the hexagon grid, the no-go hexagons and
every route (tap a hexagon to plan A* to it). The matplotlib charts are in plot_results.py.

  python make_visuals.py     -> results.json, charts/ (one image per chart), index.html
"""

import copy
import json

import hex_path_planning as hp
import plot_results


HTML = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Hexagon path planning</title>
<style>
body{font-family:system-ui,-apple-system,sans-serif;margin:0;padding:16px;color:#111;background:#fff}
h1{font-size:20px;margin:0 0 4px} p{margin:4px 0 12px;color:#444;font-size:14px}
.wrap{display:flex;flex-wrap:wrap;gap:16px} svg{width:min(100%,640px);height:auto;border:1px solid #eee}
.side{flex:1;min-width:260px;font-size:14px} label{display:block;margin:6px 0;cursor:pointer}
table{border-collapse:collapse;margin-top:10px;font-size:13px} td,th{padding:3px 8px;border-bottom:1px solid #eee;text-align:right}
td:first-child,th:first-child{text-align:left} .sw{display:inline-block;width:14px;height:10px;margin-right:6px}
</style></head><body>
<h1>Hexagon path planning for agriculture</h1>
<p>Each hexagon centre is a drone stop. Grey hexagons are no-go zones. Tap a white hexagon to plan A* from the start to it.</p>
<div class="wrap"><svg id="map" viewBox="0 0 600 600"></svg>
<div class="side" id="side"></div></div>
<script>
const D = __DATA__;
const R = D.results, N = D.nodes, S = 600/D.params.field_size, rot = D.params.rotation*Math.PI/180;
const svg = document.getElementById('map'), side = document.getElementById('side');
const X = x => x*S, Y = y => 600 - y*S;
const ns = 'http://www.w3.org/2000/svg';
function el(tag, attrs, parent){const e=document.createElementNS(ns,tag);for(const k in attrs)e.setAttribute(k,attrs[k]);(parent||svg).appendChild(e);return e;}
function hex(cx,cy){let p=[];for(let k=0;k<6;k++){const t=k*Math.PI/3+rot;p.push(X(cx+0.98*D.params.radius*Math.cos(t))+','+Y(cy+0.98*D.params.radius*Math.sin(t)));}return p.join(' ');}
const nodeAt = {}; N.x.forEach((x,i)=>nodeAt[x.toFixed(3)+','+N.y[i].toFixed(3)]=i);
D.cells.x.forEach((x,i)=>{const y=D.cells.y[i], free=!D.cells.nogo[i];
  const h=el('polygon',{points:hex(x,y),fill:free?'#fff':'#888',stroke:'#c8c8c8'});
  const n=nodeAt[x.toFixed(3)+','+y.toFixed(3)];
  if(free&&n!==undefined){h.style.cursor='pointer';h.addEventListener('click',()=>tapPlan(n));}});
el('polyline',{points:D.fence.x.map((x,i)=>X(x)+','+Y(D.fence.y[i])).join(' ')+' '+X(D.fence.x[0])+','+Y(D.fence.y[0]),fill:'none',stroke:'#000','stroke-width':2});
const layers = {};
function line(path,color,w,name){const g=el('g',{});g.style.display='none';
  el('polyline',{points:path.map(n=>X(N.x[n])+','+Y(N.y[n])).join(' '),fill:'none',stroke:color,'stroke-width':w,'stroke-linejoin':'round','stroke-linecap':'round'},g);
  (layers[name]=layers[name]||[]).push(g);return g;}
const C = {"Dijkstra":"#e63946","A*":"#1d3557","D* Lite":"#f4a261","BFS":"#2a9d8f","Greedy best-first":"#9b5de5"};
const cov = R.coverage;
line(cov.best.route,'#7b2cbf',3,'Coverage tour (best)');
const fc=['#e63946','#2a9d8f','#1d3557','#f4a261','#9b5de5','#555'];
cov['Battery subzones (go around no-go)'].forEach((f,k)=>line(f.route,fc[k%6],3,'Battery subzones'));
for(const m of ['Dijkstra','BFS','A*','D* Lite','Greedy best-first'])line(R.point_to_point[m].path,C[m],{"Dijkstra":10,"BFS":7,"A*":5,"D* Lite":2,"Greedy best-first":3}[m],m);
line(R.replanning['D* Lite (repair)'].path,'#f4a261',5,'D* Lite repair after new no-go');
R.replanning.blocked.forEach(n=>{const g=el('polygon',{points:hex(N.x[n],N.y[n]),fill:'#222'});g.style.display='none';(layers['D* Lite repair after new no-go']).push(g);});
N.x.forEach((x,i)=>el('circle',{cx:X(x),cy:Y(N.y[i]),r:1.8,fill:'#000'}));
el('circle',{cx:X(N.x[R.field.start]),cy:Y(N.y[R.field.start]),r:7,fill:'#00aa00',stroke:'#fff','stroke-width':2});
el('circle',{cx:X(N.x[R.field.goal]),cy:Y(N.y[R.field.goal]),r:7,fill:'#000',stroke:'#fff','stroke-width':2});
const tapLayer = el('g',{});
let html='<b>Show</b>';
const swatch={"Coverage tour (best)":"#7b2cbf","Battery subzones":"#2a9d8f","D* Lite repair after new no-go":"#f4a261",...C};
for(const name in layers)html+=`<label><input type="checkbox" data-l="${name}" ${name==='Coverage tour (best)'?'checked':''}> <span class="sw" style="background:${swatch[name]}"></span>${name}</label>`;
const p2p=R.point_to_point, pl=R.placement;
html+=`<table><tr><th>Start to goal</th><th>length</th><th>opened</th></tr>`+['Dijkstra','A*','D* Lite','BFS','Greedy best-first'].map(m=>`<tr><td>${m}</td><td>${p2p[m].length.toFixed(1)}</td><td>${p2p[m].expanded}</td></tr>`).join('')+`</table>`;
html+=`<table><tr><th>Coverage (${cov.waypoints} hexagons)</th><th>length</th><th>repeats</th></tr>`+['Nearest neighbour','NN + 2-opt','NN + 2-opt + Or-opt','Boustrophedon (lawnmower)','Boustrophedon + 2-opt + Or-opt'].map(m=>`<tr><td>${m}</td><td>${cov[m].length.toFixed(1)}</td><td>${cov[m].revisits}</td></tr>`).join('')+`<tr><td>lower bound</td><td>${cov.lower_bound.toFixed(1)}</td><td>0</td></tr></table>`;
html+=`<table><tr><th>Grid placement</th><th>hexagons in one path</th></tr><tr><td>original</td><td>${pl.baseline.hexagons_in_one_path}</td></tr><tr><td>optimized</td><td>${pl.optimized.hexagons_in_one_path}</td></tr></table>`;
html+='<p id="tap"></p>';
side.innerHTML=html;
side.querySelectorAll('input').forEach(cb=>{const f=()=>layers[cb.dataset.l].forEach(g=>g.style.display=cb.checked?'':'none');cb.addEventListener('change',f);f();});
const adj=N.x.map(()=>[]);D.edges.forEach(([u,v])=>{const w=Math.hypot(N.x[u]-N.x[v],N.y[u]-N.y[v]);adj[u].push([v,w]);adj[v].push([u,w]);});
function tapPlan(goal){const s=R.field.start,h=n=>Math.hypot(N.x[n]-N.x[goal],N.y[n]-N.y[goal]);
  const g={[s]:0},prev={[s]:-1},done=new Set();let open=[[h(s),s]],opened=0;
  while(open.length){open.sort((a,b)=>a[0]-b[0]);const [,u]=open.shift();if(done.has(u))continue;done.add(u);opened++;if(u===goal)break;
    for(const [v,w] of adj[u]){const ng=g[u]+w;if(!done.has(v)&&(g[v]===undefined||ng<g[v])){g[v]=ng;prev[v]=u;open.push([ng+h(v),v]);}}}
  tapLayer.innerHTML='';if(g[goal]===undefined){document.getElementById('tap').textContent='No route to that hexagon.';return;}
  const path=[];for(let n=goal;n!==-1;n=prev[n])path.unshift(n);
  el('polyline',{points:path.map(n=>X(N.x[n])+','+Y(N.y[n])).join(' '),fill:'none',stroke:'#1d3557','stroke-width':4,'stroke-dasharray':'8 5'},tapLayer);
  document.getElementById('tap').textContent=`A* to the tapped hexagon: ${g[goal].toFixed(1)} long, ${opened} hexagons opened.`;}
</script></body></html>"""


def make_html(data, path="index.html"):
    slim = copy.deepcopy({"results": data["results"], "nodes": data["nodes"], "cells": data["cells"],
                          "edges": data["edges"], "fence": data["fence"], "params": data["params"]})
    for s in slim["results"]["placement"].get("searches", {}).values():
        s.pop("history", None)
    with open(path, "w") as f:
        f.write(HTML.replace("__DATA__", json.dumps(slim, default=int)))
    return path


if __name__ == "__main__":
    data, *_ = hp.run()
    hp.print_report(data)
    plot_results.plot_routes(data)
    plot_results.plot_comparison(data)
    print(make_html(data))

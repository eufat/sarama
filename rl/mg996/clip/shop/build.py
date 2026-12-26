# SPDX-License-Identifier: GPL-3.0-only
"""parts.json -> index.html, the shopping list with prices, shops and a tick for what is bought.

    python3 rl/mg996/clip/shop/build.py
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
d = json.loads((HERE / "parts.json").read_text())
ids = [i["id"] for g in d["groups"] for i in g["items"]]
assert len(ids) == len(set(ids))
for g in d["groups"]:
    for i in g["items"]:
        assert i["url"].startswith("https://") and i["price"] > 0 and i["qty"] >= 0, i["id"]
PAGE = r'''<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<title>Sarama shopping list</title>
<meta name="description" content="Shopping list for one Sarama robot dog with twelve MG996R servos: every part with quantity, price in rupiah, Tokopedia shop, how many were sold, rating, stock and a link. Tick what you have bought and the totals follow. A button copies the list as plain text for a chat. White page with one ruled table. Also known as bill of materials, BOM, parts list.">
<meta name="viewport" content="width=device-width,initial-scale=1">
<link href="https://fonts.googleapis.com/css2?family=Figtree:wght@400;600;800&display=swap" rel="stylesheet">
<style>
:root{color-scheme:light dark;--bg:light-dark(#fff,#121416);--ink:light-dark(#15171a,#f3f4f5);--soft:light-dark(#5b6068,#a9afb7);--line:light-dark(#dfe2e6,#30343a);--chip:light-dark(#f1f2f4,#1d2125);--click:light-dark(#c24600,#ff7a2b);--sun:#ffb912}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.5 Figtree,system-ui,sans-serif;overflow-x:clip}
main,.in{max-width:1240px;margin:auto;padding-inline:max(16px,4vw)}
h1{font-size:clamp(32px,5vw,52px);line-height:1.05;font-weight:800;margin:0 0 8px;letter-spacing:-.02em}
h2{font-size:22px;font-weight:800;margin:48px 0 4px}
p{margin:0 0 12px;max-width:68ch}
header{background:var(--sun);color:#15171a;padding-block:clamp(28px,4vw,48px)}
.sums{display:flex;flex-wrap:wrap;gap:12px 48px;margin:24px 0 0}
.sums b{display:block;font-size:clamp(26px,4vw,40px);line-height:1.1;font-weight:800;font-variant-numeric:tabular-nums}
.act{display:flex;flex-wrap:wrap;gap:8px 20px;align-items:center;margin-top:24px}
button{font:inherit;font-weight:600;min-height:44px;padding:0 20px;border-radius:22px;border:0;background:#15171a;color:#fff;cursor:pointer}
:focus-visible{outline:3px solid var(--click);outline-offset:2px}header :focus-visible{outline-color:#15171a}
.first{padding:20px 24px;background:var(--chip);border-radius:16px;margin-top:32px}.first p:last-child{margin:0}
table{width:100%;border-collapse:collapse}
th{font-weight:600;font-size:14px;color:var(--soft);text-align:start;padding:8px 16px 8px 0;border-bottom:1px solid var(--line)}
td{vertical-align:top;padding:14px 16px 14px 0;border-bottom:1px solid var(--line)}
td.n,th.n{text-align:end;white-space:nowrap;font-variant-numeric:tabular-nums}
td:first-child{width:36px}td small{display:block;font-size:14px;color:var(--soft)}td small.look{color:var(--click)}
td strong{font-weight:600}.q{width:90px}.e,.s{width:130px}.w{width:250px}
input{width:22px;height:22px;margin:1px 0 0;accent-color:var(--click);cursor:pointer}
a{color:var(--click);text-underline-offset:3px}
tr.got td>*{opacity:.45}tr.got td:first-child>*{opacity:1}
footer{color:var(--soft);padding-block:40px 64px;font-size:15px}
@media(max-width:760px){thead{display:none}tr{display:grid;grid-template-columns:36px 1fr auto;padding-block:14px;border-bottom:1px solid var(--line)}td{padding:0;border:0}td:nth-child(2){grid-column:2/4}.q,.e,.s,.w{width:auto}td.q{grid-column:2;text-align:start;padding-top:8px}td.e{display:none}td.s{grid-column:3;padding-top:8px;font-weight:600}td.w{grid-column:2/4;padding-top:4px}td.w a{margin-inline-end:8px}td.w small{display:inline}}
</style></head><body>
<header><div class="in"><h1>Everything for one Sarama</h1>
<p>Prices without postage, from the shop pages on CHECKED. Tick what you have.</p>
<div class="sums" aria-live="polite"><div><b id="need"></b>from the shops</div><div><b id="board"></b>main board, my estimate</div><div><b id="extra"></b>only if you need it</div></div>
<div class="act"><button id="copy">Copy for WhatsApp</button><span id="said" role="status"></span></div></div></header>
<main>
<div class="first"><p><strong>Buy these first:</strong> one servo, two metal discs, the screws, the hex key and one roll of PETG. Print the test plate and measure the servo before you order the rest.</p>
<p>The battery had 9 left. Ask that shop for an XT60 plug on it, or have somebody solder one on.</p></div>
<div id="list"></div>
<footer>“Sold”, rating and stock are what each page said that evening. They change, so look again before you pay. I ordered nothing and logged in nowhere.</footer>
</main>
<script id="data" type="application/json">DATA</script>
<script>{
const d=JSON.parse(document.getElementById('data').textContent),$=i=>document.getElementById(i),rp=n=>'Rp'+Math.round(n).toLocaleString('id-ID'),all=d.groups.flatMap(g=>g.items),E=s=>String(s).replace(/[&<>"']/g,c=>'&#'+c.charCodeAt(0)+';');
let got={};try{got=JSON.parse(localStorage.getItem('sarama-bought')||'{}')}catch(e){}
$('list').innerHTML=d.groups.map(g=>`<h2>${E(g.name)}</h2><table><thead><tr><th></th><th>Part</th><th class="n q">Quantity</th><th class="n e">Each</th><th class="n s">Together</th><th class="w">Shop</th></tr></thead><tbody>${g.items.map(i=>`<tr id="r-${i.id}"><td><input type="checkbox" id="t-${i.id}" aria-label="Bought: ${E(i.name)}" ${i.qty?'':'checked disabled'}></td><td><strong>${E(i.name)}</strong><small>${E(i.why)}${i.optional?'. Only if you need it':''}</small>${i.check?`<small class="look">${E(i.check)}</small>`:''}</td><td class="n q">${i.qty?'× '+i.qty:'you have it'}</td><td class="n e">${rp(i.price)}</td><td class="n s">${i.qty?(i.estimate?'about ':'')+rp(i.price*i.qty):'–'}</td><td class="w"><a href="${E(i.url)}">${E(i.shop)}</a><small>${[i.sold&&i.sold+' sold',i.rating&&'★ '+i.rating,i.stock&&(i.estimate?i.stock:i.stock+' in stock')].filter(Boolean).map(E).join(' · ')}</small></td></tr>`).join('')}</tbody></table>`).join('');
const sum=f=>all.filter(i=>f(i)&&!got[i.id]).reduce((a,i)=>a+i.price*i.qty,0);
function show(){for(const i of all){$('t-'+i.id).checked=!i.qty||!!got[i.id];$('r-'+i.id).className=!i.qty||got[i.id]?'got':''}
 $('need').textContent=rp(sum(i=>!i.optional&&!i.estimate));$('board').textContent=rp(sum(i=>i.estimate));$('extra').textContent=rp(sum(i=>i.optional))}
$('list').onchange=e=>{const i=e.target.id.slice(2);if(e.target.checked)got[i]=1;else delete got[i];try{localStorage.setItem('sarama-bought',JSON.stringify(got))}catch(x){}show()};
$('copy').onclick=async()=>{const row=i=>`${i.qty} x ${i.name}: ${i.estimate?'about ':''}${rp(i.price*i.qty)}\n${i.url}`,left=all.filter(i=>i.qty&&!got[i.id]);
 const t=`*Sarama shopping list* (${d.checked}, without postage)\n\n`+left.filter(i=>!i.optional).map(row).join('\n\n')+`\n\n*Together: ${rp(sum(i=>!i.optional))}*`+(left.some(i=>i.optional)?'\n\n*Only if you need it*\n\n'+left.filter(i=>i.optional).map(row).join('\n\n'):'');
 try{await navigator.clipboard.writeText(t);$('said').textContent='Copied'}catch(e){$('said').textContent='Your browser did not allow it'}};
show()}</script></body></html>
'''
(HERE / "index.html").write_text(PAGE.replace("CHECKED", d["checked"]).replace("DATA", json.dumps(d, ensure_ascii=False).replace("</", "<\\/")))
need = sum(i["price"] * i["qty"] for g in d["groups"] for i in g["items"] if not i.get("optional") and not i.get("estimate"))
print(len(ids), "parts,", need, "rupiah from the shops,", sum(i["price"] * i["qty"] for g in d["groups"] for i in g["items"] if i.get("optional")), "optional")

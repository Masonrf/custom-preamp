#pragma once

#include <Arduino.h>

namespace web_assets {

// Captive-portal Wi-Fi configuration page served in AP mode (GET /) and STA mode (GET /wifi).
static const char kWifiSetupHtml[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Preamp ESP32 — Wi-Fi Setup</title>
<style>
:root{--bg:#080B0F;--hdr:#0F151D;--card:#131B25;--brd:#243446;--trk:#1A2532;--em:#10B981;--cy:#06B6D4;--am:#F59E0B;--rd:#F43F5E;--tx:#E8F5F2;--mu:#7A96A8;--dk:#041812}
*{box-sizing:border-box}
body{margin:0;padding:18px;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;background:var(--bg);color:var(--tx);min-height:100vh;display:flex;align-items:center;justify-content:center}
.wrap{width:100%;max-width:440px;background:var(--card);border:1px solid var(--brd);border-radius:14px;padding:22px;box-shadow:0 18px 40px rgba(0,0,0,.45)}
.hdr{display:flex;align-items:center;justify-content:space-between;border-bottom:1px solid var(--brd);padding-bottom:12px;margin-bottom:16px}
h1{margin:0;font-size:18px;letter-spacing:.3px}
.badge{font-size:11px;font-weight:700;padding:3px 8px;border-radius:999px;background:#12342E;color:var(--em);border:1px solid var(--em)}
p.sub{margin:0 0 14px;font-size:13px;color:var(--mu);line-height:1.45}
label{display:block;font-size:12px;color:var(--mu);margin:12px 0 5px;font-weight:600;text-transform:uppercase;letter-spacing:.4px}
input{width:100%;padding:10px 12px;border-radius:8px;border:1px solid var(--brd);background:var(--bg);color:var(--tx);font-size:14px;outline:none}
input:focus{border-color:var(--em)}
.row{display:flex;gap:8px;margin-top:14px}
button{cursor:pointer;border-radius:8px;padding:10px 14px;font-size:14px;font-weight:600;border:1px solid var(--brd);background:var(--trk);color:var(--tx)}
button.pri{flex:1;background:var(--em);color:var(--dk);border-color:var(--em)}
button:disabled{opacity:.55;cursor:not-allowed}
.nets{margin-top:10px;max-height:190px;overflow-y:auto;border:1px solid var(--brd);border-radius:8px;background:var(--bg)}
.net{display:flex;align-items:center;justify-content:space-between;padding:9px 12px;border-bottom:1px solid var(--trk);cursor:pointer;font-size:13px}
.net:last-child{border-bottom:none}
.net:hover{background:var(--trk)}
.net small{color:var(--mu);font-family:ui-monospace,monospace}
.msg{margin-top:14px;padding:10px 12px;border-radius:8px;font-size:13px;display:none}
.msg.ok{display:block;background:#0E3E34;border:1px solid var(--em);color:var(--tx)}
.msg.err{display:block;background:#3B121F;border:1px solid var(--rd);color:var(--tx)}
.back{display:inline-block;margin-top:14px;font-size:12px;color:var(--cy);text-decoration:none}
</style>
</head>
<body>
<div class="wrap">
  <div class="hdr">
    <h1>Preamp Wi-Fi Setup</h1>
    <span class="badge" id="modeBadge">PORTAL</span>
  </div>
  <p class="sub">Select a 2.4 GHz Wi-Fi network or enter credentials manually. Once connected, access the preamp at <strong id="mdnsHint">http://mason-preamp.local</strong>.</p>
  <div style="display:flex;align-items:center;justify-content:space-between">
    <label style="margin:0">Available Networks</label>
    <button type="button" id="btnScan" style="padding:5px 10px;font-size:12px">Scan</button>
  </div>
  <div class="nets" id="netList"><div class="net"><small>Scanning nearby networks...</small></div></div>
  <form id="wifiForm">
    <label for="ssid">Wi-Fi SSID</label>
    <input id="ssid" name="ssid" maxlength="32" autocomplete="off" required placeholder="Network name">
    <label for="pass">Password</label>
    <input id="pass" name="password" type="password" maxlength="64" autocomplete="off" placeholder="Leave blank for open network">
    <label for="devName">Device Name / Hostname</label>
    <input id="devName" name="deviceName" maxlength="32" autocomplete="off" value="mason-preamp" placeholder="mason-preamp">
    <div class="row">
      <button type="submit" class="pri" id="btnSave">Save &amp; Connect</button>
    </div>
  </form>
  <div class="msg" id="statusMsg"></div>
  <a class="back" id="backLink" href="/" style="display:none">&larr; Return to Dashboard</a>
</div>
<script>
const $=id=>document.getElementById(id);
function showMsg(txt,ok){const m=$('statusMsg');m.textContent=txt;m.className='msg '+(ok?'ok':'err');}
async function scan(){
  const list=$('netList');
  $('btnScan').disabled=true;
  list.innerHTML='<div class="net"><small>Scanning...</small></div>';
  try{
    const r=await fetch('/api/wifi/scan');
    const d=await r.json();
    if(d.deviceName){$('devName').value=d.deviceName;$('mdnsHint').textContent='http://'+d.deviceName+'.local';}
    if(d.mode){$('modeBadge').textContent=d.mode.toUpperCase();$('backLink').style.display=(d.mode==='sta')?'inline-block':'none';}
    const arr=d.networks||[];
    if(!arr.length){list.innerHTML='<div class="net"><small>No networks found</small></div>';}
    else{
      list.innerHTML='';
      arr.forEach(n=>{
        const row=document.createElement('div');
        row.className='net';
        const name=document.createElement('span');
        name.textContent=n.ssid;
        const meta=document.createElement('small');
        meta.textContent=(n.open?'OPEN ':'LOCK ')+n.rssi+' dBm';
        row.appendChild(name);row.appendChild(meta);
        row.onclick=()=>{$('ssid').value=n.ssid;$('pass').focus();};
        list.appendChild(row);
      });
    }
  }catch(e){list.innerHTML='<div class="net"><small>Scan unavailable — enter SSID below</small></div>';}
  $('btnScan').disabled=false;
}
$('btnScan').onclick=scan;
$('devName').oninput=()=>{$('mdnsHint').textContent='http://'+($('devName').value.trim()||'mason-preamp')+'.local';};
$('wifiForm').onsubmit=async e=>{
  e.preventDefault();
  $('btnSave').disabled=true;
  showMsg('Saving credentials and reconnecting...',true);
  try{
    const r=await fetch('/api/wifi',{
      method:'POST',
      headers:{'Content-Type':'application/json'},
      body:JSON.stringify({ssid:$('ssid').value.trim(),password:$('pass').value,deviceName:$('devName').value.trim()})
    });
    const d=await r.json();
    if(r.ok&&d.ok){
      showMsg('Saved! Connecting to "'+d.ssid+'". Open http://'+d.deviceName+'.local once joined.',true);
    }else{
      showMsg(d.error||'Failed to save Wi-Fi credentials.',false);
      $('btnSave').disabled=false;
    }
  }catch(err){
    showMsg('Request sent. Switch back to your Wi-Fi network and open http://'+($('devName').value.trim()||'mason-preamp')+'.local',true);
  }
};
scan();
</script>
</body>
</html>)rawliteral";

// Main single-page Preamp ESP32 Control & Telemetry Dashboard served in STA mode (GET /).
static const char kWebAppHtml[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>mason-preamp — Control Console</title>
<style>
:root{
  --bg:#080B0F;--hdr:#0F151D;--card:#131B25;--hi:#12342E;--brd:#243446;--trk:#1A2532;
  --em:#10B981;--cy:#06B6D4;--bl:#38A5FF;--or:#FB923C;--am:#F59E0B;--rd:#F43F5E;
  --tx:#E8F5F2;--mu:#7A96A8;--dk:#041812;
}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--tx);font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;font-size:13px}
header{position:sticky;top:0;z-index:20;background:var(--hdr);border-bottom:1px solid var(--brd);padding:10px 16px;display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:10px}
.brand{display:flex;align-items:center;gap:10px}
.brand h1{margin:0;font-size:16px;font-weight:700;letter-spacing:.3px}
.dot{width:9px;height:9px;border-radius:50%;background:var(--am);display:inline-block}
.dot.ok{background:var(--em);box-shadow:0 0 8px var(--em)}
.dot.err{background:var(--rd)}
.badges{display:flex;flex-wrap:wrap;align-items:center;gap:6px}
.pill{font-size:11px;font-weight:700;padding:4px 9px;border-radius:6px;border:1px solid var(--brd);background:var(--card);color:var(--em);letter-spacing:.3px}
.pill.em{background:var(--em);color:var(--dk);border-color:var(--em)}
.pill.off{background:var(--card);color:var(--em);border-color:var(--brd)}
.pill.am{background:var(--am);color:var(--dk);border-color:var(--am)}
.pill.rd{background:var(--rd);color:var(--tx);border-color:var(--rd)}
.pill.mu{background:var(--trk);color:var(--mu);border-color:var(--brd)}
a.pill{text-decoration:none;color:var(--cy)}
main{max-width:1180px;margin:0 auto;padding:10px;display:grid;grid-template-columns:repeat(12,1fr);gap:10px}
.card{background:var(--card);border:1px solid var(--brd);border-radius:10px;padding:10px 12px;display:flex;flex-direction:column;gap:8px}
.card.compact{padding:8px 10px;gap:6px}
.top-mixer-row{grid-column:span 12;display:grid;grid-template-columns:1fr 4fr;gap:10px;align-items:stretch}
@media(max-width:960px){.top-mixer-row{grid-template-columns:1fr}}
.card-hdr{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:6px}
.card-title{font-size:12px;font-weight:700;text-transform:uppercase;letter-spacing:.6px;color:var(--mu)}
.col-12{grid-column:span 12}.col-9{grid-column:span 9}.col-8{grid-column:span 8}.col-7{grid-column:span 7}.col-6{grid-column:span 6}.col-5{grid-column:span 5}.col-4{grid-column:span 4}.col-3{grid-column:span 3}
@media(max-width:1024px){.col-9,.col-8,.col-7,.col-6,.col-5,.col-4,.col-3{grid-column:span 12}}

button,select,input[type=text]{font-family:inherit;border-radius:7px;border:1px solid var(--brd);background:var(--trk);color:var(--tx);padding:6px 11px;font-size:12px;font-weight:600}
button,select{cursor:pointer}
input[type=text]{font-weight:500;outline:none}
input[type=text]:focus{border-color:var(--em)}
button:hover{border-color:var(--em)}
button.active{background:var(--em);color:var(--dk);border-color:var(--em)}
button.danger{background:var(--rd);color:var(--tx);border-color:var(--rd)}
button.danger-outline{color:var(--rd);border-color:var(--rd);background:#251119}
button.danger-outline:hover{background:var(--rd);color:var(--tx)}
button.blue{color:var(--bl);border-color:var(--bl);background:#0C1E2E}
button.orange{color:var(--or);border-color:var(--or);background:#26180B}
button.flash{background:#22C55E;color:var(--dk);border-color:#22C55E}

input[type=range]{-webkit-appearance:none;appearance:none;width:100%;height:7px;border-radius:4px;background:var(--trk);outline:none;border:1px solid var(--brd)}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:16px;height:16px;border-radius:4px;background:var(--tx);border:2px solid var(--em);cursor:pointer}
input[type=range]::-moz-range-thumb{width:16px;height:16px;border-radius:4px;background:var(--tx);border:2px solid var(--em);cursor:pointer}

/* Center-referenced Pan slider: emerald strictly between center (0) and thumb */
.pan-wrap{position:relative;flex:1;height:22px;display:flex;align-items:center}
.pan-track{position:absolute;left:7px;right:7px;height:7px;background:var(--trk);border:1px solid var(--brd);border-radius:4px;overflow:hidden;pointer-events:none}
.pan-fill{position:absolute;top:0;bottom:0;left:50%;width:0%;background:var(--em);pointer-events:none}
.pan-center{position:absolute;left:50%;top:3px;bottom:3px;width:2px;margin-left:-1px;background:var(--mu);opacity:.55;pointer-events:none;border-radius:1px}
input[type=range].pan-range{position:relative;z-index:2;width:100%;height:22px;margin:0;background:transparent;border:none;cursor:pointer}
input[type=range].pan-range::-webkit-slider-runnable-track{background:transparent;height:7px;border:none}
input[type=range].pan-range::-moz-range-track{background:transparent;height:7px;border:none}
input[type=range].pan-range::-webkit-slider-thumb{-webkit-appearance:none;width:14px;height:16px;margin-top:-5px;border-radius:4px;background:var(--tx);border:2px solid var(--em);cursor:pointer}
input[type=range].pan-range::-moz-range-thumb{width:14px;height:16px;border-radius:4px;background:var(--tx);border:2px solid var(--em);cursor:pointer}

/* Vertical Volume Fader: emerald strictly between thumb and -inf (bottom) */
.vfader-box{display:flex;flex-direction:column;align-items:center;gap:4px}
.vfader-wrap{display:flex;align-items:stretch;gap:4px;height:118px}
.vfader-ticks{display:flex;flex-direction:column;justify-content:space-between;font-size:9px;color:var(--mu);font-family:ui-monospace,monospace;text-align:right;padding:3px 0;user-select:none}
.vfader{position:relative;width:24px;height:100%;cursor:ns-resize;touch-action:none;user-select:none;outline:none}
.vfader:focus-visible .vfader-thumb{box-shadow:0 0 0 2px var(--cy)}
.vfader-track{position:absolute;left:50%;top:7px;bottom:7px;width:7px;margin-left:-3.5px;background:var(--trk);border:1px solid var(--brd);border-radius:4px;overflow:hidden;pointer-events:none}
.vfader-fill{position:absolute;left:0;right:0;bottom:0;height:0%;background:var(--em);pointer-events:none}
.vfader-thumb{position:absolute;left:50%;bottom:7px;width:20px;height:12px;margin-left:-10px;margin-bottom:-6px;border-radius:3px;background:var(--tx);border:2px solid var(--em);box-shadow:0 2px 4px rgba(0,0,0,.55);pointer-events:none}
.vfader-thumb::after{content:"";position:absolute;left:3px;right:3px;top:50%;height:2px;margin-top:-1px;background:var(--dk);border-radius:1px;opacity:.65}

/* Vertical Segmented Peak-Hold VU Meters (matches LCD 3px/1px LED segments + 78% amber / 92% red) */
.vmeter-group{display:flex;align-items:stretch;gap:5px;height:118px;flex-shrink:0}
.vmeter-col{display:flex;flex-direction:column;align-items:center;gap:2px;width:30px;flex:0 0 30px}
.vmeter-bar{position:relative;width:30px;height:96px;background:var(--trk);border:1px solid var(--brd);border-radius:3px;overflow:hidden;flex-shrink:0}
.vmeter-bar::after{content:"";position:absolute;inset:0;z-index:2;pointer-events:none;background:repeating-linear-gradient(0deg,transparent 0px,transparent 3px,var(--bg) 3px,var(--bg) 4px)}
.vmeter-fill{position:absolute;left:1px;right:1px;bottom:0;height:0%;background:linear-gradient(0deg,#10B981 0%,#10B981 78%,#F59E0B 78%,#F59E0B 92%,#F43F5E 92%,#F43F5E 100%);background-size:100% 94px;background-position:bottom;transition:height 50ms linear}
.vmeter-peak{position:absolute;left:0;right:0;height:2px;z-index:3;background:var(--tx);bottom:0%;display:none}
.vmeter-ch{font-size:10px;color:var(--mu);font-weight:700;line-height:1}
.vmeter-val{font-size:9px;color:var(--mu);font-family:ui-monospace,monospace;font-variant-numeric:tabular-nums;width:30px;white-space:nowrap;text-align:center}

.mono{font-family:ui-monospace,SFMono-Regular,Consolas,monospace}
.mixer-grid{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}
@media(max-width:960px){.mixer-grid{grid-template-columns:repeat(2,1fr)}}
.strip{background:var(--hdr);border:1px solid var(--brd);border-radius:8px;padding:6px 7px;display:flex;flex-direction:column;gap:4px}
.strip-top{display:flex;align-items:center;justify-content:space-between;gap:4px}
.strip-name{font-weight:700;font-size:12px}
.strip-vol{text-align:center;font-family:ui-monospace,monospace;font-size:12px;font-weight:700;color:var(--em)}
.strip-vol.muted{color:var(--rd)}
.strip-vrow{display:flex;align-items:center;justify-content:center;gap:8px;padding:0}
.strip .field{gap:2px}
.strip>button{padding:4px 8px}

.tag{font-size:10px;font-weight:700;padding:2px 6px;border-radius:4px;background:var(--trk);color:var(--mu);border:1px solid var(--brd)}
.tag.live{background:var(--hi);color:var(--em);border-color:var(--em)}
.kv{display:flex;justify-content:space-between;align-items:center;font-size:11px;color:var(--mu)}
.kv strong{color:var(--tx);font-family:ui-monospace,monospace}

.pan-row{display:flex;align-items:center;gap:6px}
.pan-row button{padding:3px 7px;font-size:11px}

.btn-group{display:flex;flex-wrap:wrap;gap:5px}
canvas.plot{width:100%;height:176px;background:var(--bg);border:1px solid var(--brd);border-radius:8px;display:block}
canvas.spark{width:100%;height:68px;background:var(--bg);border:1px solid var(--brd);border-radius:7px;display:block}

.eq-bands{display:grid;grid-template-columns:repeat(10,1fr);gap:5px}
@media(max-width:720px){.eq-bands{grid-template-columns:repeat(5,1fr)}}
.eq-pill{padding:6px 2px;text-align:center;border-radius:7px;background:var(--hdr);border:1px solid var(--brd);cursor:pointer;display:flex;flex-direction:column;gap:2px}
.eq-pill.sel{background:var(--em);color:var(--dk);border-color:var(--em)}
.eq-pill.dis{opacity:.48}
.eq-pill .bnum{font-weight:700;font-size:11px}
.eq-pill .bfrq{font-size:10px;opacity:.85;font-family:ui-monospace,monospace}
.eq-pill .bgain{font-size:10px;font-family:ui-monospace,monospace}
.eq-editor{display:grid;grid-template-columns:repeat(5,1fr);gap:10px;background:var(--hdr);border:1px solid var(--brd);border-radius:9px;padding:10px;align-items:end}
@media(max-width:780px){.eq-editor{grid-template-columns:repeat(2,1fr)}}
.field{display:flex;flex-direction:column;gap:5px}
.field label{font-size:11px;color:var(--mu);display:flex;justify-content:space-between}
.field label strong{color:var(--tx);font-family:ui-monospace,monospace}

.ctrl-grid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
@media(max-width:640px){.ctrl-grid{grid-template-columns:1fr}}
.subbox{background:var(--hdr);border:1px solid var(--brd);border-radius:9px;padding:10px;display:flex;flex-direction:column;gap:8px}
.sig-grid{display:grid;grid-template-columns:repeat(2,1fr);gap:6px}
.sig{display:flex;align-items:center;justify-content:space-between;background:var(--bg);border:1px solid var(--brd);border-radius:6px;padding:6px 8px;font-size:11px}
.sig span{color:var(--mu)}
.sig b{font-family:ui-monospace,monospace}
.step-row{display:flex;align-items:center;justify-content:space-between;gap:8px}
.step-row strong{font-size:14px;font-family:ui-monospace,monospace}
.spark-grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
@media(max-width:520px){.spark-grid{grid-template-columns:1fr}}
.ota-row{display:flex;flex-direction:column;gap:5px;background:var(--bg);border:1px solid var(--brd);border-radius:7px;padding:8px}
.ota-lbl{font-size:11px;font-weight:700;color:var(--tx);display:flex;justify-content:space-between;align-items:center}
.ota-lbl small{font-weight:500;color:var(--mu);font-family:ui-monospace,monospace}
input[type=file].file-inp{flex:1;min-width:0;font-size:11px;color:var(--mu);background:var(--hdr);border:1px solid var(--brd);border-radius:6px;padding:4px 6px}
input[type=file].file-inp::file-selector-button{background:var(--trk);color:var(--tx);border:1px solid var(--brd);border-radius:5px;padding:3px 8px;margin-right:8px;cursor:pointer;font-size:11px;font-weight:600}
.ota-status-box{display:flex;flex-direction:column;gap:5px;background:var(--bg);border:1px solid var(--brd);border-radius:7px;padding:8px}
.ota-prog-track{width:100%;height:7px;background:var(--trk);border:1px solid var(--brd);border-radius:4px;overflow:hidden}
.ota-prog-fill{height:100%;width:0%;background:var(--em);transition:width 120ms linear}
.ota-prog-fill.cy{background:var(--cy)}
.ota-prog-fill.err{background:var(--rd)}
</style>
</head>
<body>
<header>
  <div class="brand">
    <span class="dot" id="wsDot"></span>
    <h1 id="devTitle">mason-preamp</h1>
    <span class="mono" style="color:var(--mu);font-size:11px" id="wsStatus">Connecting...</span>
  </div>
  <div class="badges">
    <span class="pill off" id="bdAmp">AMP OFF</span>
    <span class="pill" id="bdClip">AMP OKAY</span>
    <span class="pill" id="bdCodec">CODEC OKAY</span>
    <span class="pill mu" id="bdJack">JACK OPEN</span>
    <span class="pill mu" id="bdCool" style="display:none">COOLDOWN</span>
    <a class="pill" href="/wifi">Wi-Fi</a>
  </div>
</header>

<main>
  <!-- Top Mixer Row: Master Output + 4-Input Mixer (equal strip widths, compact) -->
  <div class="top-mixer-row">
    <section class="card compact">
      <div class="card-hdr">
        <span class="card-title">Master Output</span>
      </div>
      <div class="strip">
        <div class="strip-top"><span class="strip-name">Master</span><span class="tag" id="audioDetectLbl">IDLE</span></div>
        <div class="strip-vol" id="mstVolTxt">-20.0 dB</div>
        <div class="strip-vrow">
          <div class="vfader-wrap">
            <div class="vfader-ticks"><span>0</span><span>-20</span><span>-40</span><span>-60</span><span>-&infin;</span></div>
            <div class="vfader" id="slMstVol" tabindex="0" role="slider" aria-label="Master Volume" aria-valuemin="-80" aria-valuemax="0" aria-valuenow="-20">
              <div class="vfader-track"><div class="vfader-fill" id="slMstVolFill"></div></div>
              <div class="vfader-thumb" id="slMstVolThumb"></div>
            </div>
          </div>
          <div class="vmeter-group">
            <div class="vmeter-col"><div class="vmeter-bar"><div class="vmeter-fill" id="mf8"></div><div class="vmeter-peak" id="mp8"></div></div><span class="vmeter-ch">L</span><span class="vmeter-val" id="mv8">-inf</span></div>
            <div class="vmeter-col"><div class="vmeter-bar"><div class="vmeter-fill" id="mf9"></div><div class="vmeter-peak" id="mp9"></div></div><span class="vmeter-ch">R</span><span class="vmeter-val" id="mv9">-inf</span></div>
          </div>
        </div>
        <div class="field">
          <label><span>Pan</span><strong id="mstPanTxt">C</strong></label>
          <div class="pan-row">
            <div class="pan-wrap">
              <div class="pan-track"><div class="pan-fill" id="pfMst"></div></div>
              <div class="pan-center"></div>
              <input type="range" class="pan-range" id="slMstPan" min="-100" max="100" step="1" value="0">
            </div>
            <button id="btnMstPanC" title="Center">C</button>
          </div>
        </div>
        <button id="btnMstMute">MUTE</button>
      </div>
    </section>

    <section class="card compact">
      <div class="card-hdr">
        <span class="card-title">Input Mixer</span>
      </div>
      <div class="mixer-grid" id="mixerGrid"></div>
    </section>
  </div>

  <!-- Spectrum Analyzer (FFT) -->
  <section class="card col-12">
    <div class="card-hdr">
      <span class="card-title">Spectrum Analyzer</span>
      <div class="btn-group" id="fftSrcGroup">
        <button data-src="0">BT</button>
        <button data-src="1">ANA</button>
        <button data-src="2">USB</button>
        <button data-src="3">SPD</button>
        <button data-src="4" class="active">OUT</button>
      </div>
    </div>
    <canvas id="fftCanvas" class="plot" width="1140" height="210" style="height:210px"></canvas>
  </section>

  <!-- Parametric EQ (underneath Spectrum Analyzer) -->
  <section class="card col-12">
    <div class="card-hdr">
      <span class="card-title">Parametric EQ</span>
      <div class="btn-group">
        <span class="pill mu mono" id="eqPreGain">PRE-GAIN: -0.0 dB</span>
        <button id="btnEqFft" class="blue">FFT ON</button>
        <button id="btnEqBypass" class="orange">EQ ON</button>
        <button id="btnEqResetAll">Reset All</button>
      </div>
    </div>
    <canvas id="eqCanvas" class="plot" width="1140" height="190" style="height:190px"></canvas>
    <div class="eq-bands" id="eqBandStrip"></div>
    <div class="eq-editor">
      <div class="field">
        <label><span>Band <b id="edBandNum">1</b></span><button id="btnBandEn" style="padding:2px 8px;font-size:11px">ENABLED</button></label>
        <select id="edType">
          <option value="0">Peak</option>
          <option value="1">Low Shelf</option>
          <option value="2">High Shelf</option>
          <option value="3">Low Pass</option>
          <option value="4">High Pass</option>
          <option value="5">Notch</option>
          <option value="6">All Pass</option>
        </select>
      </div>
      <div class="field">
        <label><span>Frequency</span><strong id="edFreqTxt">1000 Hz</strong></label>
        <input type="range" id="edFreq" min="0" max="1000" step="1" value="566">
      </div>
      <div class="field">
        <label><span>Gain</span><strong id="edGainTxt">+0.0 dB</strong></label>
        <input type="range" id="edGain" min="-18" max="18" step="0.5" value="0">
      </div>
      <div class="field">
        <label><span>Q Factor</span><strong id="edQTxt">1.00</strong></label>
        <input type="range" id="edQ" min="0.1" max="10" step="0.05" value="1">
      </div>
      <div class="field">
        <label><span>Band Actions</span></label>
        <button id="btnBandReset">Reset Band</button>
      </div>
    </div>
  </section>

  <!-- Control / Status -->
  <section class="card col-12">
    <div class="card-hdr">
      <span class="card-title">Control / Status</span>
      <div class="btn-group">
        <button id="btnAmpReset" style="border-color:var(--em)">AMP RESET</button>
        <button id="btnResetAll" class="danger-outline">Reset All Settings</button>
      </div>
    </div>
    <div class="sig-grid">
      <div class="sig"><span>Amplifier State</span><b id="stAmp">AMP OFF</b></div>
      <div class="sig"><span>Clip / Over-Temp</span><b id="stClip">OKAY</b></div>
      <div class="sig"><span>Codec Error Latch</span><b id="stCodec">OKAY</b></div>
      <div class="sig"><span>Analog Jack</span><b id="stJack">OPEN</b></div>
      <div class="sig"><span>Auto-Reset Lockout</span><b id="stCool">IDLE</b></div>
      <div class="sig"><span>Audio Detect</span><b id="stAudio">NONE</b></div>
    </div>
    <div class="ctrl-grid">
      <div class="subbox">
        <div class="kv"><span>Audio &rarr; Amp ON Delay</span><strong id="ampOnTxt">0.5 s</strong></div>
        <div class="step-row">
          <button id="btnOnMinus">&minus;</button>
          <input type="range" id="slAmpOn" min="0" max="10000" step="100" value="500">
          <button id="btnOnPlus">+</button>
        </div>
      </div>
      <div class="subbox">
        <div class="kv"><span>No Audio &rarr; Amp OFF Delay</span><strong id="ampOffTxt">5 min</strong></div>
        <div class="step-row">
          <button id="btnOffMinus">&minus;</button>
          <input type="range" id="slAmpOff" min="0" max="15" step="1" value="8">
          <button id="btnOffPlus">+</button>
        </div>
      </div>
    </div>
    <div class="subbox">
      <div class="kv"><span>LCD Backlight Brightness</span><strong id="blTxt">50%</strong></div>
      <div class="pan-wrap">
        <div class="pan-track"><div class="pan-fill" id="pfBl" style="left:0;width:47.4%"></div></div>
        <input type="range" class="pan-range" id="slBl" min="5" max="100" step="1" value="50">
      </div>
    </div>
    <div class="subbox">
      <div class="kv"><span>Amplifier Name (Web UI, LCD, mDNS, USB &amp; Bluetooth)</span><strong id="devNameHint">mason-preamp.local</strong></div>
      <div class="pan-row">
        <input type="text" id="inpDevName" maxlength="32" placeholder="mason-preamp" style="flex:1">
        <button id="btnSaveName" style="border-color:var(--em);padding:6px 12px">Save Name</button>
      </div>
    </div>
    <div class="subbox">
      <div class="kv"><span>Firmware Update</span></div>
      <div class="ctrl-grid">
        <div class="ota-row">
          <div class="ota-lbl"><span>ESP32-Host Firmware</span><small id="otaHostMeta">--</small></div>
          <div class="pan-row">
            <input type="file" id="fileHostFw" accept=".bin" class="file-inp">
            <button id="btnOtaHost" style="border-color:var(--em);white-space:nowrap">Upload Host</button>
          </div>
        </div>
        <div class="ota-row">
          <div class="ota-lbl"><span>ESP32-BT Firmware</span><small id="otaBtMeta">--</small></div>
          <div class="pan-row">
            <input type="file" id="fileBtFw" accept=".bin" class="file-inp">
            <button id="btnOtaBt" style="border-color:var(--cy);white-space:nowrap">Upload BT</button>
          </div>
        </div>
      </div>
      <div class="ota-status-box">
        <div class="kv"><span>Firmware Update Status</span><strong id="otaStatusTxt">Ready</strong></div>
        <div class="ota-prog-track"><div class="ota-prog-fill" id="otaProgFill"></div></div>
      </div>
    </div>
  </section>

  <!-- System Monitor (underneath Control / Status) -->
  <section class="card col-12">
    <div class="card-hdr">
      <span class="card-title">System Monitor</span>
      <span class="mono" style="font-size:11px;color:var(--cy)" id="sysNetTxt">IP: --</span>
    </div>
    <div class="spark-grid">
      <div class="subbox">
        <div class="kv"><span style="color:var(--cy)">CPU0: <b id="cpu0Txt" style="color:var(--cy)">0%</b></span><span style="color:var(--em)">CPU1: <b id="cpu1Txt" style="color:var(--em)">0%</b></span></div>
        <canvas id="cpuCanvas" class="spark" width="520" height="80"></canvas>
      </div>
      <div class="subbox">
        <div class="kv"><span style="color:var(--am)">SRAM: <b id="sramPctTxt" style="color:var(--am)">0%</b></span><span style="color:var(--cy)">PSRAM: <b id="psramPctTxt" style="color:var(--cy)">0%</b></span></div>
        <canvas id="ramCanvas" class="spark" width="520" height="80"></canvas>
      </div>
    </div>
    <div class="sig-grid">
      <div class="sig"><span>SRAM Free / Total</span><b id="stHeap">--</b></div>
      <div class="sig"><span>PSRAM Free / Total</span><b id="stPsram">--</b></div>
      <div class="sig"><span>USB Audio</span><b id="stUsb">IDLE</b></div>
      <div class="sig"><span>S/PDIF Lock</span><b id="stSpdif">UNLOCK</b></div>
    </div>
  </section>
</main>

<script>
const $=id=>document.getElementById(id);
const IN_NAMES=['Bluetooth','Analog','USB Audio','S/PDIF'];
const FFT_NAMES=['BT','ANA','USB','SPD','OUT'];
const AMP_OFF_STEPS=[10,15,20,30,45,60,120,180,300,600,900,1200,1800,2700,3600,0];
const AMP_ON_STEPS=[0,100,200,300,400,500,600,700,800,900,1000,1500,2000,2500,3000,3500,4000,4500,5000,6000,7000,8000,9000,10000];

const st={
  rev:0, sampleRate:96000, totalSram:327680, totalPsram:8388608, freePsram:0,
  master:{vol:-20,pan:0,mute:false},
  inputs:[{vol:0,pan:0,mute:false},{vol:0,pan:0,mute:false},{vol:0,pan:0,mute:false},{vol:0,pan:0,mute:false}],
  fftSource:4, eqFftOverlay:true, backlight:50, ampOnDelayMs:500, ampOffDelaySec:300,
  eq:{bypass:false,preGainDb:0,bands:Array.from({length:10},(_,i)=>({en:true,t:i===0?1:(i===9?2:0),f:[31.5,63,125,250,500,1000,2000,4000,8000,16000][i],g:0,q:i===0||i===9?0.7:1,c:[0,0,1,1,0,0]}))},
  selBand:0, flags:0,
  fftBins:new Int8Array(32).fill(-100),
  fftPeak:new Float32Array(32).fill(-100),
  cpu0Hist:[], cpu1Hist:[], ramHist:[], psramHist:[],
  lastHistMs:0,
  usbMounted:false, usbStreaming:false, usbRate:96000, spdifLocked:false, spdifRate:0,
  audioDetected:false, audioSrcMask:0, lastRevReqMs:0
};

let ws=null, wsRetryMs=500, wsTimer=null;
const dragTimers={}, dragPayloads={}, editUntil={};
let activeControlId='';
document.addEventListener('pointerdown',e=>{if(e.target&&e.target.type==='range')activeControlId=e.target.id;});
document.addEventListener('pointerup',()=>{activeControlId='';});
document.addEventListener('pointercancel',()=>{activeControlId='';});
function markEdited(key){editUntil[key]=Date.now()+400;}
function isEditing(key,elId){return (elId&&activeControlId===elId)||(Date.now()<(editUntil[key]||0));}
function wsSend(obj){if(ws&&ws.readyState===1)ws.send(JSON.stringify(obj));}
function wsSendThrottled(key,obj,immediate){
  markEdited(key);
  if(immediate){
    if(dragTimers[key]){clearTimeout(dragTimers[key]);delete dragTimers[key];}
    delete dragPayloads[key];
    wsSend(obj);
    return;
  }
  dragPayloads[key]=obj;
  if(!dragTimers[key]){
    dragTimers[key]=setTimeout(()=>{
      delete dragTimers[key];
      const p=dragPayloads[key];
      delete dragPayloads[key];
      if(p)wsSend(p);
    },100);
  }
}
function fmtPan(p){return p===0?'C':(p<0?'L'+(-p):'R'+p);}
function fmtFreq(f){return f>=1000?(f>=10000?(f/1000).toFixed(1)+' kHz':(f/1000).toFixed(2)+' kHz'):Math.round(f)+' Hz';}
function fmtShortFreq(f){return f>=10000?Math.round(f/1000)+'k':(f>=1000?(f/1000).toFixed(1)+'k':Math.round(f)+'');}
function fmtOff(s){if(s===0)return 'Never';if(s<60)return s+' s';if(s%60===0)return (s/60)+' min';return Math.floor(s/60)+'m'+String(s%60).padStart(2,'0')+'s';}
function freqToSlider(f){return Math.round(Math.log10(Math.max(20,Math.min(20000,f))/20)/3*1000);}
function sliderToFreq(v){
  let f=20*Math.pow(10,(v/1000)*3);
  if(f>=1000)f=Math.round(f/10)*10;
  else if(f>=100)f=Math.round(f);
  else f=Math.round(f*2)/2;
  return Math.max(20,Math.min(20000,f));
}
function dbToPct(db){return Math.max(0,Math.min(100,((db+80)/80)*100));}

// Update custom vertical volume fader visual (emerald strictly between -inf bottom and thumb)
function setVfaderVisual(id,db){
  const el=$(id), fill=$(id+'Fill'), thumb=$(id+'Thumb');
  if(!el||!fill||!thumb)return;
  const pct=dbToPct(db);
  fill.style.height=pct.toFixed(2)+'%';
  thumb.style.bottom='calc(7px + (100% - 14px) * '+(pct/100).toFixed(4)+')';
  el.setAttribute('aria-valuenow',db.toFixed(1));
}

// Bind pointer, wheel, and keyboard interaction for a vertical volume fader (-80..0 dB, 0.5 dB step)
function bindVfader(id,getVal,onChange){
  const el=$(id);
  if(!el)return;
  const yToDb=clientY=>{
    const r=el.getBoundingClientRect();
    const top=r.top+7, usable=Math.max(1,r.height-14);
    const norm=Math.max(0,Math.min(1,1-(clientY-top)/usable));
    return Math.round((-80+norm*80)*2)/2;
  };
  let dragging=false;
  el.addEventListener('pointerdown',e=>{
    dragging=true; activeControlId=id;
    try{el.setPointerCapture(e.pointerId);}catch(_){}
    onChange(yToDb(e.clientY),false);
  });
  el.addEventListener('pointermove',e=>{
    if(!dragging)return;
    onChange(yToDb(e.clientY),false);
  });
  const endDrag=e=>{
    if(!dragging)return;
    dragging=false; activeControlId='';
    onChange(yToDb(e.clientY),true);
  };
  el.addEventListener('pointerup',endDrag);
  el.addEventListener('pointercancel',()=>{dragging=false;activeControlId='';});
  el.addEventListener('wheel',e=>{
    e.preventDefault();
    const cur=getVal();
    const next=Math.max(-80,Math.min(0,Math.round((cur+(e.deltaY<0?1:-1))*2)/2));
    onChange(next,true);
  },{passive:false});
  el.addEventListener('keydown',e=>{
    let step=0;
    if(e.key==='ArrowUp'||e.key==='ArrowRight')step=0.5;
    else if(e.key==='ArrowDown'||e.key==='ArrowLeft')step=-0.5;
    else if(e.key==='PageUp')step=3;
    else if(e.key==='PageDown')step=-3;
    else if(e.key==='Home'){e.preventDefault();onChange(-80,true);return;}
    else if(e.key==='End'){e.preventDefault();onChange(0,true);return;}
    else return;
    e.preventDefault();
    const next=Math.max(-80,Math.min(0,Math.round((getVal()+step)*2)/2));
    onChange(next,true);
  });
}

// Update center-referenced Pan slider emerald fill (strictly between center 0 and thumb)
function setPanFill(fillId,pan){
  const el=$(fillId);
  if(!el)return;
  const p=Math.max(-100,Math.min(100,pan||0));
  if(p>=0){el.style.left='50%';el.style.width=(p/2).toFixed(2)+'%';}
  else{el.style.left=(50+p/2).toFixed(2)+'%';el.style.width=(-p/2).toFixed(2)+'%';}
}

// Build 4-input vertical mixer strips once
(function buildMixer(){
  const g=$('mixerGrid');
  IN_NAMES.forEach((name,i)=>{
    const d=document.createElement('div');
    d.className='strip';
    d.innerHTML=`
      <div class="strip-top"><span class="strip-name">${name}</span><span class="tag" id="inTag${i}">--</span></div>
      <div class="strip-vol" id="inVolTxt${i}">0.0 dB</div>
      <div class="strip-vrow">
        <div class="vfader-wrap">
          <div class="vfader-ticks"><span>0</span><span>-20</span><span>-40</span><span>-60</span><span>-&infin;</span></div>
          <div class="vfader" id="inVol${i}" tabindex="0" role="slider" aria-label="${name} Volume" aria-valuemin="-80" aria-valuemax="0" aria-valuenow="0">
            <div class="vfader-track"><div class="vfader-fill" id="inVol${i}Fill"></div></div>
            <div class="vfader-thumb" id="inVol${i}Thumb"></div>
          </div>
        </div>
        <div class="vmeter-group">
          <div class="vmeter-col"><div class="vmeter-bar"><div class="vmeter-fill" id="mf${i*2}"></div><div class="vmeter-peak" id="mp${i*2}"></div></div><span class="vmeter-ch">L</span><span class="vmeter-val" id="mv${i*2}">-inf</span></div>
          <div class="vmeter-col"><div class="vmeter-bar"><div class="vmeter-fill" id="mf${i*2+1}"></div><div class="vmeter-peak" id="mp${i*2+1}"></div></div><span class="vmeter-ch">R</span><span class="vmeter-val" id="mv${i*2+1}">-inf</span></div>
        </div>
      </div>
      <div class="field">
        <label><span>Pan</span><strong id="inPanTxt${i}">C</strong></label>
        <div class="pan-row">
          <div class="pan-wrap">
            <div class="pan-track"><div class="pan-fill" id="pfIn${i}"></div></div>
            <div class="pan-center"></div>
            <input type="range" class="pan-range" id="inPan${i}" min="-100" max="100" step="1" value="0">
          </div>
          <button id="inPanC${i}">C</button>
        </div>
      </div>
      <button id="inMute${i}">MUTE</button>`;
    g.appendChild(d);

    bindVfader('inVol'+i,()=>st.inputs[i].vol,(v,immediate)=>{
      st.inputs[i].vol=v; st.inputs[i].mute=(v<=-80);
      renderMixerValues();
      wsSendThrottled('in'+i,{cmd:'input',idx:i,vol:v,pan:st.inputs[i].pan,mute:st.inputs[i].mute},immediate);
    });
    $('inPan'+i).oninput=e=>{
      let p=parseInt(e.target.value,10);
      if(Math.abs(p)<4)p=0;
      st.inputs[i].pan=p;
      renderMixerValues();
      wsSendThrottled('in'+i,{cmd:'input',idx:i,vol:st.inputs[i].vol,pan:p,mute:st.inputs[i].mute},false);
    };
    $('inPan'+i).onchange=()=>{
      wsSendThrottled('in'+i,{cmd:'input',idx:i,vol:st.inputs[i].vol,pan:st.inputs[i].pan,mute:st.inputs[i].mute},true);
    };
    $('inPanC'+i).onclick=()=>{
      st.inputs[i].pan=0; renderMixerValues();
      wsSendThrottled('in'+i,{cmd:'input',idx:i,vol:st.inputs[i].vol,pan:0,mute:st.inputs[i].mute},true);
    };
    $('inMute'+i).onclick=()=>{
      st.inputs[i].mute=!st.inputs[i].mute; renderMixerValues();
      wsSendThrottled('in'+i,{cmd:'input',idx:i,vol:st.inputs[i].vol,pan:st.inputs[i].pan,mute:st.inputs[i].mute},true);
    };
  });
})();

// Build 10-band EQ strip
(function buildEqStrip(){
  const s=$('eqBandStrip');
  for(let i=0;i<10;i++){
    const b=document.createElement('div');
    b.className='eq-pill'; b.id='eqP'+i;
    b.innerHTML=`<span class="bnum">B${i+1}</span><span class="bfrq" id="eqPf${i}"></span><span class="bgain" id="eqPg${i}"></span>`;
    b.onclick=()=>{st.selBand=i;renderEqControls();drawEqCanvas();};
    s.appendChild(b);
  }
})();

// Master controls
bindVfader('slMstVol',()=>st.master.vol,(v,immediate)=>{
  st.master.vol=v; st.master.mute=(v<=-80);
  renderMaster();
  wsSendThrottled('mst',{cmd:'master',vol:v,pan:st.master.pan,mute:st.master.mute},immediate);
});
$('slMstPan').oninput=e=>{
  let p=parseInt(e.target.value,10);
  if(Math.abs(p)<4)p=0;
  st.master.pan=p;
  renderMaster();
  wsSendThrottled('mst',{cmd:'master',vol:st.master.vol,pan:p,mute:st.master.mute},false);
};
$('slMstPan').onchange=()=>{wsSendThrottled('mst',{cmd:'master',vol:st.master.vol,pan:st.master.pan,mute:st.master.mute},true);};
$('btnMstPanC').onclick=()=>{st.master.pan=0;renderMaster();wsSendThrottled('mst',{cmd:'master',vol:st.master.vol,pan:0,mute:st.master.mute},true);};
$('btnMstMute').onclick=()=>{st.master.mute=!st.master.mute;renderMaster();wsSendThrottled('mst',{cmd:'master',vol:st.master.vol,pan:st.master.pan,mute:st.master.mute},true);};

// EQ controls
function sendSelBand(immediate){
  const idx=st.selBand, b=st.eq.bands[idx];
  wsSendThrottled('eq'+idx,{cmd:'eq_band',idx,en:b.en,t:b.t,f:b.f,g:b.g,q:b.q},!!immediate);
}
$('btnEqFft').onclick=()=>{st.eqFftOverlay=!st.eqFftOverlay;renderEqControls();drawEqCanvas();wsSend({cmd:'eq_fft_overlay',enabled:st.eqFftOverlay});};
$('btnEqBypass').onclick=()=>{st.eq.bypass=!st.eq.bypass;renderEqControls();drawEqCanvas();wsSend({cmd:'eq_bypass',bypass:st.eq.bypass});};
$('btnEqResetAll').onclick=()=>{wsSend({cmd:'eq_reset',idx:-1});};
$('btnBandReset').onclick=()=>{wsSend({cmd:'eq_reset',idx:st.selBand});};
$('btnBandEn').onclick=()=>{const b=st.eq.bands[st.selBand];b.en=!b.en;renderEqControls();sendSelBand(true);};
$('edType').onchange=e=>{const b=st.eq.bands[st.selBand];b.t=parseInt(e.target.value,10);renderEqControls();sendSelBand(true);};
$('edFreq').oninput=e=>{const b=st.eq.bands[st.selBand];b.f=sliderToFreq(parseInt(e.target.value,10));renderEqControls();sendSelBand(false);};
$('edFreq').onchange=()=>sendSelBand(true);
$('edGain').oninput=e=>{const b=st.eq.bands[st.selBand];b.g=parseFloat(e.target.value);renderEqControls();sendSelBand(false);};
$('edGain').onchange=()=>sendSelBand(true);
$('edQ').oninput=e=>{const b=st.eq.bands[st.selBand];b.q=parseFloat(e.target.value);renderEqControls();sendSelBand(false);};
$('edQ').onchange=()=>sendSelBand(true);

// FFT source pills
$('fftSrcGroup').querySelectorAll('button').forEach(btn=>{
  btn.onclick=()=>{
    const src=parseInt(btn.dataset.src,10);
    st.fftSource=src;
    st.fftBins.fill(-100); st.fftPeak.fill(-100);
    renderFftButtons();
    wsSend({cmd:'fft_source',source:src});
  };
});

// System & Standby controls
$('btnAmpReset').onclick=()=>{
  wsSend({cmd:'amp_reset'});
  const b=$('btnAmpReset'); b.classList.add('flash'); b.textContent='RESET SENT';
  setTimeout(()=>{b.classList.remove('flash');b.textContent='AMP RESET';},950);
};
$('btnResetAll').onclick=()=>{
  if(!confirm('Reset all audio, mixer, EQ, display, and auto-standby settings to factory defaults?\n\n(Wi-Fi credentials will be preserved.)'))return;
  wsSend({cmd:'reset_all'});
  const b=$('btnResetAll'); b.classList.add('flash'); b.textContent='SETTINGS RESET';
  setTimeout(()=>{b.classList.remove('flash');b.textContent='Reset All Settings';},1200);
};
let otaUploading=false;
function setOtaUi(state,pct,msg,target){
  const txt=$('otaStatusTxt'), fill=$('otaProgFill');
  if(!txt||!fill)return;
  txt.textContent=msg||'Ready';
  const p=Math.max(0,Math.min(100,Number(pct||0)));
  fill.style.width=p+'%';
  if(state==='error'){
    txt.style.color='var(--rd)';
    fill.className='ota-prog-fill err';
  }else if(state==='success'){
    txt.style.color='var(--em)';
    fill.className='ota-prog-fill';
  }else if(state==='busy'){
    txt.style.color=(target==='bt'||target==='device_name')?'var(--cy)':'var(--am)';
    fill.className='ota-prog-fill'+((target==='bt'||target==='device_name')?' cy':'');
  }else{
    txt.style.color='var(--mu)';
    fill.className='ota-prog-fill';
  }
}
function renderOtaState(o){
  if(!o)return;
  const hMeta=(o.hostVersion||'--')+(o.hostVariant?' ('+o.hostVariant+')':'');
  const bMeta=o.btVersion||'--';
  $('otaHostMeta').textContent=hMeta;
  $('otaBtMeta').textContent=bMeta;
  if(!otaUploading){
    setOtaUi(o.state,o.progress,o.message,o.target);
    const busy=(o.state==='busy')||!!o.reboot;
    $('btnOtaHost').disabled=busy;
    $('btnOtaBt').disabled=busy;
    $('btnSaveName').disabled=busy;
  }
}
function uploadFirmware(target){
  if(otaUploading)return;
  const inp=$(target==='host'?'fileHostFw':'fileBtFw');
  const file=inp&&inp.files&&inp.files[0];
  if(!file){setOtaUi('error',0,'Select a .bin firmware file first',target);return;}
  if(!file.name.toLowerCase().endsWith('.bin')){setOtaUi('error',0,'File must be a compiled .bin image',target);return;}
  const promptTxt=target==='host'
    ? ('Upload "'+file.name+'" ('+Math.round(file.size/1024)+' KB) to ESP32-Host?\n\nThe amplifier will safely mute during flashing and ESP32-Host will reboot automatically.')
    : ('Upload "'+file.name+'" ('+Math.round(file.size/1024)+' KB) to ESP32-BT?\n\nESP32-BT will reboot into firmware update mode and transfer over the BT serial bus.');
  if(!confirm(promptTxt))return;

  otaUploading=true;
  $('btnOtaHost').disabled=true;
  $('btnOtaBt').disabled=true;
  $('btnSaveName').disabled=true;
  setOtaUi('busy',1,(target==='bt'?'Rebooting ESP32-BT & starting transfer...':'Validating & flashing ESP32-Host...'),target);

  const xhr=new XMLHttpRequest();
  xhr.open('POST',target==='host'?'/api/ota/host':'/api/ota/bt',true);
  xhr.setRequestHeader('Content-Type','application/octet-stream');
  xhr.timeout=120000;
  xhr.upload.onprogress=e=>{
    if(!e.lengthComputable)return;
    const pct=Math.min(99,Math.round((e.loaded/e.total)*100));
    const lbl=target==='host'?'Flashing ESP32-Host':'Flashing ESP32-BT';
    setOtaUi('busy',pct,lbl+': '+pct+'% ('+Math.round(e.loaded/1024)+' / '+Math.round(e.total/1024)+' KB)',target);
  };
  const finish=(ok,msg,reboot)=>{
    otaUploading=false;
    $('btnOtaHost').disabled=false;
    $('btnOtaBt').disabled=false;
    $('btnSaveName').disabled=false;
    setOtaUi(ok?'success':'error',ok?100:0,msg,target);
    if(ok&&reboot){
      setTimeout(()=>setOtaUi('busy',100,'Waiting for ESP32-Host to reconnect...',target),1500);
    }
  };
  xhr.onload=()=>{
    let d=null;
    try{d=JSON.parse(xhr.responseText||'{}');}catch(_){}
    if(xhr.status>=200&&xhr.status<300&&d&&d.ok){
      if(d.ota)renderOtaState(d.ota);
      finish(true,d.message||'Firmware update complete!',!!d.reboot);
    }else{
      if(d&&d.ota)renderOtaState(d.ota);
      finish(false,(d&&d.message)||('Update failed (HTTP '+xhr.status+')'),false);
    }
  };
  xhr.onerror=()=>finish(false,'Network error during firmware upload',false);
  xhr.ontimeout=()=>finish(false,'Firmware upload timed out',false);
  xhr.send(file);
}
$('btnOtaHost').onclick=()=>uploadFirmware('host');
$('btnOtaBt').onclick=()=>uploadFirmware('bt');

function saveDevName(){
  const raw=($('inpDevName').value||'').trim();
  if(!raw)return;
  wsSend({cmd:'device_name',name:raw});
  setOtaUi('busy',25,'Updating device name to "'+raw+'"...','device_name');
  const b=$('btnSaveName'); b.classList.add('flash'); b.textContent='SAVING...';
  setTimeout(()=>{b.classList.remove('flash');b.textContent='Save Name';},1500);
}
$('btnSaveName').onclick=saveDevName;
$('inpDevName').addEventListener('keydown',e=>{if(e.key==='Enter'){e.preventDefault();saveDevName();}});
function setBlFill(pct){
  const el=$('pfBl');
  if(!el)return;
  const p=Math.max(5,Math.min(100,pct||50));
  el.style.left='0%';
  el.style.width=(((p-5)/95)*100).toFixed(2)+'%';
}
$('slBl').oninput=e=>{
  const pct=parseInt(e.target.value,10);
  st.backlight=pct; $('blTxt').textContent=pct+'%'; setBlFill(pct);
  wsSendThrottled('bl',{cmd:'backlight',pct},false);
};
$('slBl').onchange=()=>wsSendThrottled('bl',{cmd:'backlight',pct:st.backlight},true);
$('slAmpOn').oninput=e=>{
  st.ampOnDelayMs=parseInt(e.target.value,10);
  $('ampOnTxt').textContent=(st.ampOnDelayMs/1000).toFixed(1)+' s';
  wsSendThrottled('ampOn',{cmd:'amp_delays',onMs:st.ampOnDelayMs},false);
};
$('slAmpOn').onchange=()=>wsSendThrottled('ampOn',{cmd:'amp_delays',onMs:st.ampOnDelayMs},true);
function stepOn(dir){
  let best=0,diff=1e9;
  AMP_ON_STEPS.forEach((v,i)=>{const d=Math.abs(v-st.ampOnDelayMs);if(d<diff){diff=d;best=i;}});
  const next=AMP_ON_STEPS[Math.max(0,Math.min(AMP_ON_STEPS.length-1,best+dir))];
  st.ampOnDelayMs=next; $('slAmpOn').value=next; $('ampOnTxt').textContent=(next/1000).toFixed(1)+' s';
  wsSend({cmd:'amp_delays',onMs:next});
}
$('btnOnMinus').onclick=()=>stepOn(-1);
$('btnOnPlus').onclick=()=>stepOn(1);
function ampOffSecToIdx(sec){
  const exact=AMP_OFF_STEPS.indexOf(sec);
  if(exact>=0)return exact;
  let best=0,diff=1e9;
  for(let i=0;i<AMP_OFF_STEPS.length-1;i++){
    const d=Math.abs(AMP_OFF_STEPS[i]-sec);
    if(d<diff){diff=d;best=i;}
  }
  return best;
}
$('slAmpOff').oninput=e=>{
  const idx=Math.max(0,Math.min(AMP_OFF_STEPS.length-1,parseInt(e.target.value,10)));
  st.ampOffDelaySec=AMP_OFF_STEPS[idx];
  $('ampOffTxt').textContent=fmtOff(st.ampOffDelaySec);
  wsSendThrottled('ampOff',{cmd:'amp_delays',offSec:st.ampOffDelaySec},false);
};
$('slAmpOff').onchange=()=>wsSendThrottled('ampOff',{cmd:'amp_delays',offSec:st.ampOffDelaySec},true);
function stepOff(dir){
  const idx=ampOffSecToIdx(st.ampOffDelaySec);
  const nextIdx=Math.max(0,Math.min(AMP_OFF_STEPS.length-1,idx+dir));
  const next=AMP_OFF_STEPS[nextIdx];
  st.ampOffDelaySec=next; $('slAmpOff').value=nextIdx; $('ampOffTxt').textContent=fmtOff(next);
  wsSend({cmd:'amp_delays',offSec:next});
}
$('btnOffMinus').onclick=()=>stepOff(-1);
$('btnOffPlus').onclick=()=>stepOff(1);

function renderMaster(){
  const m=st.master;
  $('mstVolTxt').textContent=m.mute?'MUTED':m.vol.toFixed(1)+' dB';
  $('mstVolTxt').className='strip-vol'+(m.mute?' muted':'');
  setVfaderVisual('slMstVol',m.vol);
  $('slMstPan').value=m.pan;
  setPanFill('pfMst',m.pan);
  $('mstPanTxt').textContent=fmtPan(m.pan);
  const b=$('btnMstMute');
  b.textContent=m.mute?'MUTED':'MUTE';
  b.className=m.mute?'danger':'';
}
function updateInputBadges(){
  const jack=(st.flags&4)!==0;
  const tags=[
    {t:'LIVE',live:true},
    {t:jack?'JACK IN':'OPEN',live:jack},
    {t:st.usbStreaming?'STREAM':(st.usbMounted?'READY':'NO USB'),live:st.usbStreaming||st.usbMounted},
    {t:st.spdifLocked?'LOCKED':'UNLOCK',live:st.spdifLocked}
  ];
  tags.forEach((tgInfo,i)=>{
    const tg=$('inTag'+i);
    if(tg){tg.textContent=tgInfo.t; tg.className='tag'+(tgInfo.live?' live':'');}
  });
}
function renderMixerValues(){
  updateInputBadges();
  st.inputs.forEach((ch,i)=>{
    setVfaderVisual('inVol'+i,ch.vol);
    const vt=$('inVolTxt'+i);
    vt.textContent=ch.mute?'MUTED':ch.vol.toFixed(1)+' dB';
    vt.className='strip-vol'+(ch.mute?' muted':'');
    $('inPan'+i).value=ch.pan;
    setPanFill('pfIn'+i,ch.pan);
    $('inPanTxt'+i).textContent=fmtPan(ch.pan);
    const mb=$('inMute'+i); mb.textContent=ch.mute?'MUTED':'MUTE'; mb.className=ch.mute?'danger':'';
  });
}
function renderFftButtons(){
  $('fftSrcGroup').querySelectorAll('button').forEach(b=>{
    b.className=(parseInt(b.dataset.src,10)===st.fftSource)?'active':'';
  });
}
function renderEqControls(){
  $('eqPreGain').textContent='PRE-GAIN: -'+Number(st.eq.preGainDb||0).toFixed(1)+' dB';
  $('btnEqFft').textContent=st.eqFftOverlay?'FFT ON':'FFT OFF';
  $('btnEqFft').className=st.eqFftOverlay?'blue':'';
  $('btnEqBypass').textContent=st.eq.bypass?'EQ OFF':'EQ ON';
  $('btnEqBypass').className=st.eq.bypass?'':'orange';
  st.eq.bands.forEach((b,i)=>{
    const p=$('eqP'+i);
    p.className='eq-pill'+(i===st.selBand?' sel':'')+(!b.en?' dis':'');
    $('eqPf'+i).textContent=fmtShortFreq(b.f);
    $('eqPg'+i).textContent=(b.t<=2)?((b.g>=0?'+':'')+b.g.toFixed(1)):['','','','LP','HP','NT','AP'][b.t];
  });
  const b=st.eq.bands[st.selBand];
  $('edBandNum').textContent=st.selBand+1;
  $('btnBandEn').textContent=b.en?'ENABLED':'BYPASS';
  $('btnBandEn').className=b.en?'active':'';
  $('edType').value=String(b.t);
  $('edFreq').value=freqToSlider(b.f);
  $('edFreqTxt').textContent=fmtFreq(b.f);
  const useGain=b.t<=2;
  $('edGain').disabled=!useGain;
  $('edGain').value=b.g;
  $('edGainTxt').textContent=useGain?((b.g>=0?'+':'')+b.g.toFixed(1)+' dB'):'N/A';
  $('edQ').value=b.q;
  $('edQTxt').textContent=Number(b.q).toFixed(2);
}

function renderStatusFlags(){
  const f=st.flags;
  const fault=(f&1)!==0, clip=(f&2)!==0, jack=(f&4)!==0, codec=(f&8)!==0, cool=(f&64)!==0, inRst=(f&128)!==0;
  const bAmp=$('bdAmp');
  if(fault){bAmp.textContent='AMP FAULT!';bAmp.className='pill rd';$('stAmp').textContent='FAULT!';$('stAmp').style.color='var(--rd)';}
  else if(inRst){bAmp.textContent='AMP OFF';bAmp.className='pill off';$('stAmp').textContent='AMP OFF';$('stAmp').style.color='var(--em)';}
  else{bAmp.textContent='AMP ON';bAmp.className='pill em';$('stAmp').textContent='AMP ON';$('stAmp').style.color='var(--em)';}

  const bClip=$('bdClip');
  bClip.textContent=clip?'AMP CLIP/OTW!':'AMP OKAY';
  bClip.className=clip?'pill am':'pill';
  $('stClip').textContent=clip?'CLIP/OTW!':'OKAY';
  $('stClip').style.color=clip?'var(--am)':'var(--em)';

  const bCod=$('bdCodec');
  bCod.textContent=codec?'CODEC ERR!':'CODEC OKAY';
  bCod.className=codec?'pill rd':'pill';
  $('stCodec').textContent=codec?'CLOCK ERR!':'OKAY';
  $('stCodec').style.color=codec?'var(--rd)':'var(--em)';

  const bJk=$('bdJack');
  bJk.textContent=jack?'JACK IN':'JACK OPEN';
  bJk.className=jack?'pill':'pill mu';
  $('stJack').textContent=jack?'CONNECTED':'OPEN';
  $('stJack').style.color=jack?'var(--em)':'var(--mu)';

  $('bdCool').style.display=cool?'inline-block':'none';
  $('stCool').textContent=cool?'60s LOCKOUT':'IDLE';
  $('stCool').style.color=cool?'var(--am)':'var(--mu)';
  updateInputBadges();
}

// Exact Cytomic TPT SVF transfer function evaluated directly from firmware coefficients c=[active,g,k,m0,m1,m2]
function evalEqDb(freqHz){
  if(st.eq.bypass)return 0;
  const u=Math.tan(Math.PI*freqHz/(st.sampleRate||96000));
  let mag2=1;
  for(let i=0;i<10;i++){
    const c=st.eq.bands[i].c;
    if(!c||!c[0]||c[1]<=0)continue;
    const w=u/c[1], w2=w*w, om=1-w2, k=c[2], m0=c[3], m1=c[4], m2=c[5];
    const nr=m0*om+m2, ni=(m0*k+m1)*w, dr=om, di=k*w;
    const d2=dr*dr+di*di;
    if(d2>1e-30)mag2*=(nr*nr+ni*ni)/d2;
  }
  return mag2<=1e-12?-120:10*Math.log10(mag2);
}

function drawEqCanvas(){
  const cv=$('eqCanvas'), ctx=cv.getContext('2d'), W=cv.width, H=cv.height;
  const padL=36, padR=12, padT=14, padB=24, gw=W-padL-padR, gh=H-padT-padB;
  ctx.fillStyle='#080B0F'; ctx.fillRect(0,0,W,H);

  // Horizontal dB grid (+18..0..-18)
  ctx.font='10px ui-monospace,monospace';
  [-18,-12,-6,0,6,12,18].forEach(db=>{
    const y=padT+(1-(db+18)/36)*gh;
    ctx.strokeStyle=db===0?'#2E435A':'#16212E';
    ctx.beginPath(); ctx.moveTo(padL,y); ctx.lineTo(padL+gw,y); ctx.stroke();
    ctx.fillStyle='#7A96A8'; ctx.textAlign='right';
    ctx.fillText((db>0?'+':'')+db,padL-5,y+3);
  });
  // Log frequency vertical grid
  [20,50,100,200,500,1000,2000,5000,10000,20000].forEach(f=>{
    const x=padL+(Math.log10(f/20)/3)*gw;
    ctx.strokeStyle='#16212E';
    ctx.beginPath(); ctx.moveTo(x,padT); ctx.lineTo(x,padT+gh); ctx.stroke();
    ctx.fillStyle='#7A96A8'; ctx.textAlign='center';
    ctx.fillText(f>=1000?(f/1000)+'k':String(f),x,H-7);
  });

  // Optional live FFT overlay from precomputed 32-bin TelemetryPacket
  if(st.eqFftOverlay){
    const bw=gw/32;
    ctx.fillStyle='rgba(6,182,212,0.28)';
    for(let i=0;i<32;i++){
      const n=Math.max(0,Math.min(1,(st.fftBins[i]+100)/100));
      const bh=n*gh;
      if(bh>0.5)ctx.fillRect(padL+i*bw+1,padT+gh-bh,Math.max(2,bw-2),bh);
    }
  }

  // EQ response curve
  const zeroY=padT+gh/2;
  ctx.beginPath();
  for(let px=0;px<=gw;px+=2){
    const f=20*Math.pow(10,(px/gw)*3);
    const db=Math.max(-18,Math.min(18,evalEqDb(f)));
    const y=padT+(1-(db+18)/36)*gh;
    if(px===0)ctx.moveTo(padL+px,y); else ctx.lineTo(padL+px,y);
  }
  ctx.strokeStyle=st.eq.bypass?'#7A96A8':'#10B981';
  ctx.lineWidth=2.2; ctx.stroke();
  if(!st.eq.bypass){
    ctx.lineTo(padL+gw,zeroY); ctx.lineTo(padL,zeroY); ctx.closePath();
    ctx.fillStyle='rgba(16,185,129,0.14)'; ctx.fill();
  }
  ctx.lineWidth=1;

  // Band dots
  st.eq.bands.forEach((b,i)=>{
    const x=padL+(Math.log10(b.f/20)/3)*gw;
    const db=Math.max(-18,Math.min(18,evalEqDb(b.f)));
    const y=padT+(1-(db+18)/36)*gh;
    ctx.beginPath(); ctx.arc(x,y,i===st.selBand?5:3,0,Math.PI*2);
    ctx.fillStyle=i===st.selBand?'#E8F5F2':(b.c&&b.c[0]&&!st.eq.bypass?'#10B981':'#7A96A8');
    ctx.fill();
    if(i===st.selBand){ctx.strokeStyle='#10B981';ctx.lineWidth=2;ctx.stroke();ctx.lineWidth=1;}
  });
}

function drawFftCanvas(){
  const cv=$('fftCanvas'), ctx=cv.getContext('2d'), W=cv.width, H=cv.height;
  const padL=34, padR=10, padT=12, padB=24, gw=W-padL-padR, gh=H-padT-padB;
  ctx.fillStyle='#080B0F'; ctx.fillRect(0,0,W,H);
  ctx.font='10px ui-monospace,monospace';

  [0,-20,-40,-60,-80,-100].forEach(db=>{
    const y=padT+((-db)/100)*gh;
    ctx.strokeStyle='#16212E';
    ctx.beginPath(); ctx.moveTo(padL,y); ctx.lineTo(padL+gw,y); ctx.stroke();
    ctx.fillStyle='#7A96A8'; ctx.textAlign='right';
    ctx.fillText(String(db),padL-5,y+3);
  });
  [20,50,100,200,500,1000,2000,5000,10000,20000].forEach(f=>{
    const x=padL+(Math.log10(f/20)/3)*gw;
    ctx.strokeStyle='#16212E';
    ctx.beginPath(); ctx.moveTo(x,padT); ctx.lineTo(x,padT+gh); ctx.stroke();
    ctx.fillStyle='#7A96A8'; ctx.textAlign='center';
    ctx.fillText(f>=1000?(f/1000)+'k':String(f),x,H-7);
  });

  const bw=gw/32;
  for(let i=0;i<32;i++){
    const db=st.fftBins[i];
    st.fftPeak[i]=Math.max(db,st.fftPeak[i]-1.2);
    const n=Math.max(0,Math.min(1,(db+100)/100));
    const pn=Math.max(0,Math.min(1,(st.fftPeak[i]+100)/100));
    const bh=n*gh;
    if(bh>0.5){
      ctx.fillStyle='rgba(6,182,212,0.68)';
      ctx.fillRect(padL+i*bw+1,padT+gh-bh,Math.max(2,bw-2),bh);
    }
    if(pn>0.01){
      ctx.fillStyle='#E8F5F2';
      ctx.fillRect(padL+i*bw+1,padT+gh-pn*gh-1,Math.max(2,bw-2),2);
    }
  }
}

function drawSpark(id,s1,c1,fill1,s2,c2){
  const cv=$(id), ctx=cv.getContext('2d'), W=cv.width, H=cv.height;
  ctx.fillStyle='#080B0F'; ctx.fillRect(0,0,W,H);
  for(let r=1;r<=3;r++){ctx.strokeStyle='#16212E';ctx.beginPath();ctx.moveTo(0,(H*r)/4);ctx.lineTo(W,(H*r)/4);ctx.stroke();}
  const plot=(arr,col,fill)=>{
    if(arr.length<2)return;
    ctx.beginPath();
    arr.forEach((v,i)=>{
      const x=((60-arr.length+i)/59)*W;
      const y=H-(Math.max(0,Math.min(100,v))/100)*(H-4)-2;
      if(i===0)ctx.moveTo(x,y); else ctx.lineTo(x,y);
    });
    ctx.strokeStyle=col; ctx.lineWidth=1.8; ctx.stroke();
    if(fill){ctx.lineTo(W,H);ctx.lineTo(((60-arr.length)/59)*W,H);ctx.closePath();ctx.fillStyle=fill;ctx.fill();}
    ctx.lineWidth=1;
  };
  plot(s1,c1,fill1);
  if(s2)plot(s2,c2,null);
}

function calcPsramPct(){
  return (st.totalPsram>0&&st.freePsram<=st.totalPsram)
    ? Math.round(((st.totalPsram-st.freePsram)/st.totalPsram)*100) : 0;
}

function applyStateJson(d){
  st.rev=d.rev||0;
  if(d.deviceName){
    $('devTitle').textContent=d.deviceName;
    document.title=d.deviceName+' — Control Console';
    $('devNameHint').textContent=d.deviceName+'.local';
    if(document.activeElement!==$('inpDevName'))$('inpDevName').value=d.deviceName;
  }
  if(d.ip)$('sysNetTxt').textContent='IP: '+d.ip+(d.deviceName?' ('+d.deviceName+'.local)':'');
  if(d.sampleRate)st.sampleRate=d.sampleRate;
  if(d.totalSram)st.totalSram=d.totalSram;
  if(d.totalPsram)st.totalPsram=d.totalPsram;
  if(typeof d.freePsram==='number')st.freePsram=d.freePsram;
  st.usbMounted=!!d.usbMounted; st.usbStreaming=!!d.usbStreaming; st.usbRate=d.usbRate||96000;
  st.spdifLocked=!!d.spdifLocked; st.spdifRate=d.spdifRate||0;
  st.audioDetected=!!d.audioDetected; st.audioSrcMask=d.audioSrcMask||0;

  if(d.master&&!isEditing('mst','slMstVol')&&!isEditing('mst','slMstPan'))st.master=d.master;
  if(Array.isArray(d.inputs)&&d.inputs.length===4){
    for(let i=0;i<4;i++){
      if(!isEditing('in'+i,'inVol'+i)&&!isEditing('in'+i,'inPan'+i))st.inputs[i]=d.inputs[i];
    }
  }
  if(typeof d.fftSource==='number')st.fftSource=d.fftSource;
  if(typeof d.eqFftOverlay==='boolean')st.eqFftOverlay=d.eqFftOverlay;
  if(typeof d.backlight==='number'&&!isEditing('bl','slBl')){st.backlight=d.backlight;$('slBl').value=d.backlight;$('blTxt').textContent=d.backlight+'%';setBlFill(d.backlight);}
  if(typeof d.ampOnDelayMs==='number'&&!isEditing('ampOn','slAmpOn')){st.ampOnDelayMs=d.ampOnDelayMs;$('slAmpOn').value=d.ampOnDelayMs;$('ampOnTxt').textContent=(d.ampOnDelayMs/1000).toFixed(1)+' s';}
  if(typeof d.ampOffDelaySec==='number'&&!isEditing('ampOff','slAmpOff')){
    st.ampOffDelaySec=d.ampOffDelaySec;
    $('slAmpOff').value=ampOffSecToIdx(d.ampOffDelaySec);
    $('ampOffTxt').textContent=fmtOff(d.ampOffDelaySec);
  }
  if(d.eq&&Array.isArray(d.eq.bands)&&d.eq.bands.length===10){
    st.eq.bypass=!!d.eq.bypass;
    st.eq.preGainDb=Number(d.eq.preGainDb||0);
    for(let i=0;i<10;i++){
      const editingThis=(i===st.selBand)&&(isEditing('eq'+i,'edFreq')||isEditing('eq'+i,'edGain')||isEditing('eq'+i,'edQ'));
      if(editingThis){
        // Always adopt firmware's exact TPT SVF coefficients & pre-gain while preserving active slider thumb
        st.eq.bands[i].c=d.eq.bands[i].c;
      }else{
        st.eq.bands[i]=d.eq.bands[i];
      }
    }
  }

  $('psramPctTxt').textContent=calcPsramPct()+'%';
  $('stPsram').textContent=Math.round(st.freePsram/1024)+' / '+Math.round(st.totalPsram/1024)+' KB';
  $('stUsb').textContent=st.usbStreaming?('STREAM '+(st.usbRate/1000)+'k'):(st.usbMounted?'MOUNTED':'IDLE');
  $('stSpdif').textContent=st.spdifLocked?('LOCK '+(st.spdifRate/1000)+'k'):'UNLOCK';
  const adLbl=$('audioDetectLbl');
  if(adLbl){adLbl.textContent=st.audioDetected?'ACTIVE':'IDLE'; adLbl.className='tag'+(st.audioDetected?' live':'');}
  $('stAudio').textContent=st.audioDetected?('ACTIVE (0x'+st.audioSrcMask.toString(16).toUpperCase()+')'):'NONE';
  $('stAudio').style.color=st.audioDetected?'var(--em)':'var(--mu)';

  if(d.ota)renderOtaState(d.ota);

  renderMaster(); renderMixerValues(); renderFftButtons(); renderEqControls(); drawEqCanvas();
}

function applyBinaryTelemetry(buf){
  if(buf.byteLength!==64)return;
  const dv=new DataView(buf);
  if(dv.getUint8(0)!==0x50||dv.getUint8(1)!==1)return;

  const now=Date.now();
  const rev=dv.getUint16(2,true);
  if(rev!==st.rev&&rev!==0&&now-st.lastRevReqMs>600){st.lastRevReqMs=now;wsSend({cmd:'get_state'});}

  st.flags=dv.getUint8(4);
  const fftSrc=dv.getUint8(5);
  if(fftSrc!==st.fftSource&&fftSrc<=4){st.fftSource=fftSrc;renderFftButtons();}

  const c0=dv.getUint8(6), c1=dv.getUint8(7);
  const freeHeap=dv.getUint32(8,true);
  const sramPct=st.totalSram>0?Math.round(((st.totalSram-freeHeap)/st.totalSram)*100):0;
  const psramPct=calcPsramPct();

  $('cpu0Txt').textContent=c0+'%';
  $('cpu1Txt').textContent=c1+'%';
  $('sramPctTxt').textContent=sramPct+'%';
  $('psramPctTxt').textContent=psramPct+'%';
  $('stHeap').textContent=Math.round(freeHeap/1024)+' / '+Math.round(st.totalSram/1024)+' KB';

  if(now-st.lastHistMs>=950){
    st.lastHistMs=now;
    st.cpu0Hist.push(c0); if(st.cpu0Hist.length>60)st.cpu0Hist.shift();
    st.cpu1Hist.push(c1); if(st.cpu1Hist.length>60)st.cpu1Hist.shift();
    st.ramHist.push(sramPct); if(st.ramHist.length>60)st.ramHist.shift();
    st.psramHist.push(psramPct); if(st.psramHist.length>60)st.psramHist.shift();
    // Exact LCD UI sparkline colors: CPU1 emerald+fill & CPU0 cyan; SRAM amber+fill & PSRAM cyan
    drawSpark('cpuCanvas',st.cpu1Hist,'#10B981','rgba(16,185,129,0.22)',st.cpu0Hist,'#06B6D4');
    drawSpark('ramCanvas',st.ramHist,'#F59E0B','rgba(245,158,11,0.22)',st.psramHist,'#06B6D4');
  }

  for(let i=0;i<10;i++){
    const rms=dv.getInt8(12+i), pk=dv.getInt8(22+i);
    const fEl=$('mf'+i), pEl=$('mp'+i), vEl=$('mv'+i);
    if(fEl)fEl.style.height=dbToPct(rms).toFixed(1)+'%';
    if(pEl){
      const pp=dbToPct(pk);
      pEl.style.display=pp>1.5?'block':'none';
      pEl.style.bottom=Math.min(99,pp).toFixed(1)+'%';
    }
    if(vEl)vEl.textContent=pk<=-79.5?'-inf':(pk+'dB');
  }

  for(let b=0;b<32;b++)st.fftBins[b]=dv.getInt8(32+b);
  renderStatusFlags();
  drawFftCanvas();
  if(st.eqFftOverlay)drawEqCanvas();
}

function connectWs(){
  const proto=location.protocol==='https:'?'wss://':'ws://';
  $('wsDot').className='dot';
  $('wsStatus').textContent='Connecting...';
  ws=new WebSocket(proto+location.host+'/ws');
  ws.binaryType='arraybuffer';
  ws.onopen=()=>{
    wsRetryMs=500;
    $('wsDot').className='dot ok';
    $('wsStatus').textContent='Connected';
    wsSend({cmd:'get_state'});
  };
  ws.onmessage=ev=>{
    if(ev.data instanceof ArrayBuffer)applyBinaryTelemetry(ev.data);
    else if(typeof ev.data==='string'){
      try{const d=JSON.parse(ev.data);if(d.type==='state')applyStateJson(d);}catch(e){}
    }
  };
  ws.onerror=()=>{try{ws.close();}catch(e){}};
  ws.onclose=()=>{
    $('wsDot').className='dot err';
    $('wsStatus').textContent='Reconnecting in '+(wsRetryMs/1000).toFixed(1)+'s...';
    clearTimeout(wsTimer);
    wsTimer=setTimeout(connectWs,wsRetryMs);
    wsRetryMs=Math.min(8000,Math.round(wsRetryMs*1.7));
  };
}

renderMaster(); renderMixerValues(); renderFftButtons(); renderEqControls(); setBlFill(st.backlight); drawEqCanvas(); drawFftCanvas();
connectWs();
</script>
</body>
</html>)rawliteral";

}  // namespace web_assets

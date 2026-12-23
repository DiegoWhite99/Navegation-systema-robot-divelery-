// Núcleo de la consola: pedidos al robot, páginas, barra superior, avisos, diálogo y manejo manual.
'use strict';
const $ = id => document.getElementById(id);
const $$ = (sel, el = document) => [...el.querySelectorAll(sel)];
const esc = t => String(t ?? '').replace(/[&<>"']/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[c]));
const ic = (n, cls = '') => `<svg class="ic ${cls}"><use href="#i-${n}"/></svg>`;
const fmt = (v, dec = 0, suf = '') => v == null || Number.isNaN(+v) ? '—' : (+v).toFixed(dec) + suf;

const RD = {
  pagina: null, paginas: {}, oyentes: {},
  motores: null, consola: null, agente: null, estado: null, sinApi: false,
  on(evento, fn) { (this.oyentes[evento] ||= []).push(fn); },
  emitir(evento, dato) { (this.oyentes[evento] || []).forEach(fn => { try { fn(dato); } catch (e) { console.error(e); } }); },
};

// ------------------------------------------------------------------ pedidos
// GET si no hay datos; POST con JSON si los hay. Nunca lanza: los errores vuelven como {ok:false, error}.
async function pedir(url, datos) {
  try {
    const r = await fetch(url, datos === undefined ? {cache: 'no-store'}
      : {method: 'POST', cache: 'no-store', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(datos)});
    if (r.status === 401) { location.href = '/'; return {ok: false, error: 'La sesión venció.'}; }
    const tipo = r.headers.get('Content-Type') || '';
    if (tipo.includes('json')) {
      const j = await r.json();
      if (j && typeof j === 'object' && !Array.isArray(j) && r.status >= 400 && j.ok === undefined) j.ok = false;
      return j;
    }
    if (r.status === 404) return {ok: false, status: 404, error: 'El servicio de motores no conoce esta función: falta reiniciarlo (sudo systemctl restart robot-web).'};
    return {ok: r.ok, status: r.status, error: r.ok ? '' : `Error ${r.status}`};
  } catch (e) {
    return {ok: false, red: true, error: 'Sin conexión con el robot.'};
  }
}
// Órdenes que no esperan respuesta (manejo): salen aunque la página se cierre.
function enviar(url, datos) {
  fetch(url, {method: 'POST', keepalive: true, headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(datos || {})}).catch(() => {});
}

// ------------------------------------------------------------------ avisos y diálogo
function avisar(texto, nivel = '') {
  if (!texto) return;
  const d = document.createElement('div');
  d.className = 'aviso-t ' + nivel;
  d.textContent = texto;
  $('avisos').appendChild(d);
  setTimeout(() => { d.style.transition = 'opacity .3s'; d.style.opacity = '0'; setTimeout(() => d.remove(), 320); },
    nivel === 'mal' ? 6500 : 3800);
}
function confirmar({titulo, texto = '', si = 'Aceptar', no = 'Cancelar', peligro = false}) {
  return new Promise(listo => {
    $('dTitulo').textContent = titulo; $('dTexto').textContent = texto;
    $('dSi').textContent = si; $('dNo').textContent = no;
    $('dSi').className = 'btn ' + (peligro ? 'peligro' : 'primario');
    $('velo').hidden = false; $('dSi').focus();
    const fin = v => { $('velo').hidden = true; $('dSi').onclick = $('dNo').onclick = null; document.removeEventListener('keydown', tecla, true); listo(v); };
    const tecla = e => { if (e.key === 'Escape') { e.stopPropagation(); fin(false); } };
    document.addEventListener('keydown', tecla, true);
    $('dSi').onclick = () => fin(true); $('dNo').onclick = () => fin(false);
  });
}
function guia(id, nivel, texto) {
  const el = $(id); if (!el) return;
  el.className = 'guia' + (texto ? ' on ' + ({error: 'mal'}[nivel] || nivel || '') : '');
  el.textContent = texto || '';
}
function etiqueta(id, nivel, texto) { const el = $(id); if (el) { el.className = 'etiqueta ' + (nivel || ''); el.textContent = texto; } }
function pantallaCompleta(el) {
  if (document.fullscreenElement) document.exitFullscreen().catch(() => {});
  else (el || document.documentElement).requestFullscreen?.().catch(() => {});
}

// ------------------------------------------------------------------ páginas (#cockpit, #mapas/<base>…)
function registrar(id, pagina) { RD.paginas[id] = pagina; }
function irA(destino) {
  let [pg, ...resto] = String(destino || '').replace(/^#/, '').split('/');
  if (!RD.paginas[pg]) pg = 'cockpit';
  if (!RD.paginas[pg]) return;              // la página todavía está cargando: lo hace al terminar
  const arg = resto.join('/');
  if (RD.pagina && RD.pagina !== pg) RD.paginas[RD.pagina].salir?.();
  const nueva = RD.pagina !== pg;
  RD.pagina = pg;
  $$('.pagina').forEach(s => s.classList.toggle('on', s.id === 'pg-' + pg));
  $$('#menu a[data-pg]').forEach(a => a.classList.toggle('on', a.dataset.pg === pg));
  RD.paginas[pg].entrar?.(arg, nueva);
  pintarAlerta();
}
function fijarHash(h) { if (location.hash !== h) history.replaceState(null, '', h); }
addEventListener('hashchange', () => irA(location.hash));

// ------------------------------------------------------------------ barra superior
// El LIDAR todavía no está en el robot (prototipo solo con la cámara): lo que lo usa (mapeo 2D,
// Cámara + LIDAR, Explorar solo y el cuadro LIDAR) se ve con candado y «Próximamente».
// Cuando vuelva el LIDAR, poner false.
const LIDAR_PROXIMAMENTE = true;
const NIVEL_ENLACE = {ok: 'ok', lento: 'aviso', caido: 'mal'};
// Lo que dice el enlace con la ESP32 en palabras (los ms van en el título del chip y en Salud).
const FRASE_ENLACE = {ok: 'comunicación estable', lento: 'comunicación inestable', caido: 'sin comunicación'};
function pintarBarra() {
  const m = RD.motores, c = RD.consola, a = RD.agente;
  const e = m && m.enlace;
  let nivel = 'mal', texto = 'sin servicio de motores';
  if (m && !RD.sinApi) {
    if (!m.conectada) { nivel = 'aviso'; texto = 'ESP32 sin conexión'; }
    else if (e && e.estado === 'lento') { nivel = 'aviso'; texto = `comunicación inestable · máx ${e.vel_max} %`; }
    else if (e && e.estado === 'caido') { nivel = 'mal'; texto = 'sin comunicación con la ESP32'; }
    else { nivel = 'ok'; texto = a && a.vivo ? 'explorando solo' : c && c.mapeando ? 'mapeando' : Manejo.manejando ? 'manejando' : 'listo'; }
  }
  $('puntoRobot').className = 'punto ' + nivel;
  $('estadoRobot').textContent = texto;
  // enlace: p95 de las órdenes a la ESP32
  // por cable (USB aislado, ADuM3160) el chip lleva el ícono USB y dice «cable»; por WiFi, el de la WiFi
  const ce = $('chipEnlace'), cable = !!(m && m.transporte === 'cable');
  ce.querySelector('use').setAttribute('href', cable ? '#i-usb' : '#i-wifi');
  if (m && m.conectada && e) {
    const ms = e.p95_ms ?? e.ultimo_ms;
    ce.className = 'chip ' + (NIVEL_ENLACE[e.estado] || '');
    ce.querySelector('span').textContent = (FRASE_ENLACE[e.estado] || e.estado) + (cable ? ' · cable' : ' · WiFi');
    ce.title = (cable ? 'Enlace con la ESP32 por cable USB aislado: ' : 'Enlace con la ESP32 por WiFi: ') + (FRASE_ENLACE[e.estado] || e.estado) +
      (ms != null ? ` · ida y vuelta ${Math.round(ms)} ms` : '') +
      (e.p50_ms != null ? ` · mediana ${e.p50_ms} ms · p95 ${e.p95_ms} ms` : '') +
      (e.perdida_pct != null ? ` · pérdida ${e.perdida_pct} %` : '') + (e.firma && !cable ? ' · órdenes firmadas' : '');
  } else {
    ce.className = 'chip mal'; ce.querySelector('span').textContent = 'sin comunicación' + (cable ? ' · cable' : '');
    ce.title = (m && m.error) || 'La ESP32 no responde';
  }
  // mapeo
  const cm = $('chipMapeo');
  if (!c || !c.panel) { cm.className = 'chip'; cm.querySelector('span').textContent = 'sin mapeo'; cm.title = 'No hay quien mapee (servicio robot-mapeo apagado y panel cerrado).'; }
  else if (c.guardando) { cm.className = 'chip aviso'; cm.querySelector('span').textContent = 'guardando'; }
  else if (c.mapeando || c.preparando) {
    cm.className = 'chip acento';
    cm.querySelector('span').textContent = c.mapeando ? (c.area_m2 != null ? `${c.area_m2} m²` : 'mapeando') : 'preparando';
    cm.title = `Mapeando «${c.zona || ''}»`;
  } else { cm.className = 'chip'; cm.querySelector('span').textContent = 'mapa: listo'; cm.title = 'Listo para mapear'; }
}
function pintarAlerta() {
  const m = RD.motores, al = $('alerta');
  let texto = '', mal = false;
  if (RD.pagina === 'cockpit') {
    if (RD.sinApi) { texto = 'El servicio de motores (robot-web) no responde: en la Orin, «start_robot».'; mal = true; }
    else if (m && !m.conectada) texto = 'Motores sin conexión: ' + (m.error || (m.transporte === 'cable'
      ? 'revisa el cable USB, el aislador ADuM3160 y la batería de la ESP32'
      : 'revisa que la ESP32 tenga batería y esté en la WiFi')) + '. El manejo no moverá el robot.';
    else if (m && m.enlace && m.enlace.estado === 'caido') { texto = 'La ESP32 no responde a tiempo: las órdenes de movimiento se rechazan hasta que el enlace vuelva.'; mal = true; }
    else if (m && m.enlace && m.enlace.estado === 'lento') texto = `Enlace lento con la ESP32 (p95 ${m.enlace.p95_ms ?? '—'} ms, pérdida ${m.enlace.perdida_pct ?? '—'} %): velocidad limitada al ${m.enlace.vel_max} %.`;
  }
  al.textContent = texto;
  al.className = 'alerta' + (texto ? ' on' : '') + (mal ? ' mal' : '');
}

// ------------------------------------------------------------------ ciclos de lectura
function ciclo(fn, rapido, lento) {
  const vuelta = async () => {
    try { await fn(); } catch (e) { console.error(e); }
    setTimeout(vuelta, typeof rapido === 'function' ? rapido() : (document.hidden ? lento : rapido));
  };
  vuelta();
}
ciclo(async () => {
  const r = await pedir('/api/motores');
  RD.sinApi = !!(r.red || r.ok === false && r.error && !('conectada' in r));
  RD.motores = RD.sinApi ? null : r;
  pintarBarra(); pintarAlerta(); RD.emitir('motores', RD.motores);
}, 250, 2000);
ciclo(async () => {
  const r = await pedir('/api/consola');
  RD.consola = r && r.ok !== false ? r : null;
  pintarBarra(); RD.emitir('consola', RD.consola);
}, 700, 3000);
ciclo(async () => {
  const r = await pedir('/api/agente');
  RD.agente = r && r.ok !== false ? r : null;
  RD.emitir('agente', RD.agente);
}, () => document.hidden ? 3000 : (RD.pagina === 'cockpit' || (RD.agente && RD.agente.vivo) ? 300 : 1500));
ciclo(async () => {
  const r = await pedir('/sistema/estado');
  if (!r || r.ok === false) return;
  RD.estado = r;
  $('nombreRobot').textContent = r.nombre;
  document.title = r.nombre + ' · Consola';
  aplicarAcento(r.acento);
  $('chipOperadores').querySelector('span').textContent = r.operadores;
  $('chipOperadores').title = `${r.operadores} ${r.operadores === 1 ? 'persona conectada' : 'personas conectadas'} a la consola`;
  RD.emitir('estado', r);
}, 3000, 10000);
function aplicarAcento(color) {
  if (!/^#[0-9a-f]{6}$/i.test(color || '')) return;
  document.documentElement.style.setProperty('--acento', color);
  try { localStorage.setItem('rd_acento', color); } catch (e) {}
}

// ------------------------------------------------------------------ manejo manual (W A S D · Q E · espacio)
// Mientras haya una tecla o un botón apretado se reenvía la orden cada 100 ms (si deja de llegar, el
// robot frena solo en 0.35 s); al soltar, cambiar de ventana o perder el foco: STOP.
const Manejo = {
  teclas: new Set(), manejando: false,
  vel: +(localStorage.getItem('rd_vel') || 35),
  NOMBRES: {FWD: 'adelante', REV: 'atrás', LEFT: 'curva izq.', RIGHT: 'curva der.', ROTL: 'gira izq.', ROTR: 'gira der.'},
  direccion() {
    const t = this.teclas, w = t.has('w'), s = t.has('s'), a = t.has('a'), d = t.has('d'), q = t.has('q'), e = t.has('e');
    if (s && !w) return 'REV';
    if (q && !e) return 'ROTL';
    if (e && !q) return 'ROTR';
    if (a && !d) return 'LEFT';
    if (d && !a) return 'RIGHT';
    if (w) return 'FWD';
    return null;
  },
  pintar() { $$('.pad [data-k]').forEach(b => b.classList.toggle('on', this.teclas.has(b.dataset.k))); },
  // solo se maneja en el Cockpit y en el Simulador mientras sigue al robot real
  aqui() { return RD.pagina === 'cockpit' || (RD.pagina === 'simulador' && !!RD.simReal); },
  parar(motivo) {
    this.teclas.clear(); this.pintar();
    const estaba = this.manejando; this.manejando = false;
    enviar('/api/parar');
    RD.emitir('parar', motivo || (estaba ? 'soltó' : 'stop'));
  },
  ponerVel(v) {
    this.vel = v; try { localStorage.setItem('rd_vel', v); } catch (e) {}
    $$('#perfil [data-vel], #simPerfil [data-vel]').forEach(b => b.classList.toggle('on', +b.dataset.vel === v));
    RD.emitir('vel', v);
  },
};
setInterval(() => {
  const dir = Manejo.direccion();
  if (dir) { Manejo.manejando = true; enviar('/api/manejar', {dir, vel: Manejo.vel}); RD.emitir('manejo', dir); }
  else if (Manejo.manejando) Manejo.parar('soltó');
}, 100);
// botones de un pad: mantener apretado (mouse o dedo)
function atarPad(id) {
  $$(`#${id} [data-k]`).forEach(el => {
    const k = el.dataset.k;
    if (k === 'stop') { el.addEventListener('click', () => Manejo.parar('estop')); return; }
    el.addEventListener('pointerdown', e => { if (el.disabled) return; el.setPointerCapture(e.pointerId); Manejo.teclas.add(k); Manejo.pintar(); });
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(t => el.addEventListener(t, () => { Manejo.teclas.delete(k); Manejo.pintar(); }));
  });
}
const TECLAS = {w: 'w', a: 'a', s: 's', d: 'd', q: 'q', e: 'e', arrowup: 'w', arrowleft: 'a', arrowdown: 's', arrowright: 'd'};
const escribiendo = el => el && (el.tagName === 'INPUT' || el.tagName === 'TEXTAREA' || el.isContentEditable);
addEventListener('keydown', e => {
  if (escribiendo(e.target) || e.ctrlKey || e.metaKey || e.altKey || !$('velo').hidden) return;
  const k = (e.key || '').toLowerCase();
  if (k === ' ') { Manejo.parar('estop'); e.preventDefault(); return; }
  if (!Manejo.aqui()) return;
  if (TECLAS[k]) { Manejo.teclas.add(TECLAS[k]); Manejo.pintar(); e.preventDefault(); }
  else if (k === '1' || k === '2' || k === '3' || k === '4') Manejo.ponerVel({1: 20, 2: 35, 3: 50, 4: 80}[k]);
});
addEventListener('keyup', e => { const k = TECLAS[(e.key || '').toLowerCase()]; if (k) { Manejo.teclas.delete(k); Manejo.pintar(); } });
addEventListener('blur', () => { if (Manejo.manejando || Manejo.teclas.size) Manejo.parar('foco'); });
document.addEventListener('visibilitychange', () => { if (document.hidden && (Manejo.manejando || Manejo.teclas.size)) Manejo.parar('foco'); });

// ------------------------------------------------------------------ arranque
$('bSalir').addEventListener('click', async () => {
  if (await confirmar({titulo: 'Cerrar sesión', texto: 'Este navegador tendrá que volver a poner la clave. El robot sigue igual.', si: 'Cerrar sesión'}))
    location.href = '/salir';
});
document.addEventListener('DOMContentLoaded', () => irA(location.hash || '#cockpit'));

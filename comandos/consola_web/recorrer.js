// Recorrer solo un mapa guardado: lugares y rutas (/sistema/recorrer), y la misión que maneja el robot (/api/mision,
// navegacion/mision.py). Mientras el permiso es de esta página, late cada 0.5 s; oculta o cerrada → el robot se detiene.
// Espacio, STOP o cualquier mando de una persona también le quitan el control (lo hace robot_web).
'use strict';
const Mision = {
  mio: false, tPedido: 0, est: null,
  FASES: {UBICAR: 'Ubicándose', RUTA: 'En camino', PAUSA: 'Pausa', FIN: 'Terminó'},
  activa() { return !!(this.est && this.est.activa); },
  async cargar() {
    const e = await pedir('/api/mision');
    if (!e || e.permitido === undefined) return;
    this.est = e;
    if (this.mio && !e.permitido && Date.now() - this.tPedido > 1500) this.mio = false;
    RD.emitir('mision', e);
  },
  async empezar(d, cuantas) {
    if (!await confirmar({titulo: `¿Recorrer ${cuantas}?`, si: 'Empezar',
      texto: 'El robot REAL se mueve solo: primero gira para ubicarse en el mapa y luego sigue la ruta. Debe estar en el piso, dentro de ese mapa. ' +
        'La cámara no ve escaleras hacia abajo ni vidrios: tápalos y acompáñalo. Espacio, STOP o cerrar esta página lo detienen.'})) return false;
    this.tPedido = Date.now();
    const r = await pedir('/sistema/mision', d);
    this.mio = !!r.ok; this.tPedido = Date.now();
    avisar(r.ok ? r.texto : (r.error || 'No se pudo empezar.'), r.ok ? 'ok' : 'mal');
    this.cargar(); return !!r.ok;
  },
  async tomar(accion) {
    this.tPedido = Date.now();
    const r = await pedir('/api/mision', {accion});
    this.mio = accion === 'tomar' && !!r.ok; this.tPedido = Date.now();
    this.cargar(); return r;
  },
  detener() { return this.tomar('detener'); },
  // línea de estado de la misión, la misma en Mapas, Asistente y Simulador
  resumen(e = this.est) {
    if (!e || !e.activa) return e && e.texto && Date.now() / 1000 - (e.t || 0) < 600 ? e.texto : '';
    return `${this.FASES[e.fase] || ''} · ${e.texto || ''}` + (e.fase === 'RUTA' && e.destino ? ` → ${e.destino}${e.queda_m != null ? `, faltan ${e.queda_m} m` : ''}` : '') +
      ` · parada ${e.parada} de ${e.paradas}${e.veces > 1 ? `, vuelta ${e.vuelta} de ${e.veces}` : ''}`;
  },
};
setInterval(() => {
  if (!Mision.mio || document.hidden) return;
  const enviado = Date.now();
  pedir('/api/agente/latido', {}).then(r => { if (r && r.ok === false && enviado > Mision.tPedido + 500) Mision.mio = false; });
}, 500);
setInterval(() => {
  if (document.hidden || !(Mision.mio || Mision.activa() || ['mapas', 'asistente', 'simulador'].includes(RD.pagina))) return;
  Mision.cargar();
}, 1000);
RD.on('parar', () => { Mision.mio = false; setTimeout(() => Mision.cargar(), 300); });
RD.on('manejo', () => { Mision.mio = false; });

(function () {
  let base = null, datos = null, modo = null, nueva = [], pose = null, arrastre = null, capa = null;
  const cv = $('cvGuardado');
  const mapa3d = () => !!base && base.startsWith('mapa3d_');

  RD.on('mapa', async b => {
    base = b; datos = null; modo = null; nueva = []; pose = null; pintar();
    if (!mapa3d()) return;
    const r = await pedir('/sistema/recorrer/' + b);
    if (b === base) { datos = r; pintar(); MapaVisor.redibujar(); }
  });
  async function cambiar(d) {
    const r = await pedir('/sistema/recorrer', {...d, base});
    avisar(r.ok ? r.texto : (r.error || 'No se pudo.'), r.ok ? 'ok' : 'mal');
    if (r.ok) { datos = r; pintar(); MapaVisor.redibujar(); MapaVisor.recargar(); }
    return r.ok;
  }
  function ponerModo(m) {
    modo = modo === m ? null : m; nueva = [];
    if (modo) MapaVisor.plano();
    pintar(); MapaVisor.redibujar();
  }
  const AYUDA = {lugar: 'Toca en el plano el punto donde quieres el lugar.', pose: 'Arrastra en el plano: empieza donde está el robot y suelta hacia donde mira.',
    ruta: 'Toca los lugares en el orden de la ruta (en el plano o en la lista).'};

  function pintar() {
    const caja = $('recorrer'); caja.hidden = !mapa3d();
    if (caja.hidden) return;
    const c = $('recCuerpo');
    if (!datos) { c.innerHTML = '<div class="vacio-txt">Cargando rutas…</div>'; return; }
    if (!datos.ok || !datos.listo) { c.innerHTML = `<div class="vacio-txt">${esc(datos.error || 'A este mapa le falta el plano de navegación: usa «Medir y calificar».')}</div>`; return; }
    const antes = $('recDestino') ? [$('recDestino').value, $('recVeces').value, $('recVuelta').checked] : null;
    c.innerHTML = `
      <select class="campo" id="recDestino" aria-label="Ruta o lugar">
        ${datos.rutas.length ? `<optgroup label="Rutas">${datos.rutas.map(r => `<option>${esc(r.nombre)}</option>`).join('')}</optgroup>` : ''}
        ${datos.lugares.length ? `<optgroup label="Lugares">${datos.lugares.map(l => `<option>${esc(l.nombre)}</option>`).join('')}</optgroup>` : ''}</select>
      <div class="rec-fila"><label><input type="checkbox" id="recVuelta" checked> Ida y vuelta</label>
        <label>Veces <input class="campo" type="number" id="recVeces" min="1" max="20" value="1"></label></div>
      <button class="btn primario ancho" id="recEmpezar" ${datos.rutas.length || datos.lugares.length ? '' : 'disabled'}>${ic('play')}<span>Recorrer</span></button>
      <p class="nota" id="recModo">${modo ? AYUDA[modo] : pose ? 'Marcaste dónde está el robot: se usa en la próxima salida.' : ''}</p>
      ${modo === 'ruta' ? `<p class="rec-ruta">${nueva.length ? nueva.map(esc).join(' → ') : '—'}</p>
        <div class="rec-fila"><input class="campo" id="recNombre" maxlength="40" placeholder="Nombre de la ruta"><button class="btn chico primario" id="recGuardar" ${nueva.length > 1 ? '' : 'disabled'}>Guardar</button></div>` : ''}
      <div class="botones izq"><button class="btn chico ${modo === 'lugar' ? 'on' : ''}" data-rmodo="lugar">${ic('pin')}Añadir lugar</button>
        <button class="btn chico ${modo === 'ruta' ? 'on' : ''}" data-rmodo="ruta">${ic('unir')}Nueva ruta</button>
        <button class="btn chico ${modo === 'pose' ? 'on' : ''}" data-rmodo="pose">${ic('brujula')}Estoy aquí</button></div>
      <div class="lista">${datos.rutas.filter(r => !r.auto).map(r => `<div class="item">${ic('unir')}<div class="n"><b>${esc(r.nombre)}</b><small>${r.paradas.map(p => esc(p.nombre)).join(' → ')}</small></div>
          <button class="icono-btn" data-qruta="${esc(r.nombre)}" title="Quitar la ruta">${ic('basura')}</button></div>`).join('')}
        ${datos.lugares.map(l => `<div class="item ${modo === 'ruta' ? 'clic' : ''}" data-lugar="${esc(l.nombre)}">${ic('pin')}<div class="n"><b>${esc(l.nombre)}</b>${l.auto ? '<small>automático</small>' : ''}</div>
          ${l.auto ? '' : `<button class="icono-btn" data-qlugar="${esc(l.nombre)}" title="Quitar el lugar">${ic('basura')}</button>`}</div>`).join('')}</div>`;
    if (antes) {
      if ([...$('recDestino').options].some(o => o.value === antes[0])) $('recDestino').value = antes[0];
      $('recVeces').value = antes[1]; $('recVuelta').checked = antes[2];
    }
    $('recEmpezar').addEventListener('click', async () => {
      const destino = $('recDestino').value, veces = Math.max(1, Math.min(20, +$('recVeces').value || 1)), ida_vuelta = $('recVuelta').checked;
      if (await Mision.empezar({base, destino, veces, ida_vuelta, pose}, `«${destino}»${ida_vuelta ? ' ida y vuelta' : ''}${veces > 1 ? `, ${veces} veces` : ''}`)) { pose = null; MapaVisor.plano(); pintar(); }
    });
    c.querySelectorAll('[data-rmodo]').forEach(b => b.addEventListener('click', () => ponerModo(b.dataset.rmodo)));
    c.querySelectorAll('[data-qlugar]').forEach(b => b.addEventListener('click', e => { e.stopPropagation(); cambiar({accion: 'quitar_lugar', nombre: b.dataset.qlugar}); }));
    c.querySelectorAll('[data-qruta]').forEach(b => b.addEventListener('click', () => cambiar({accion: 'quitar_ruta', nombre: b.dataset.qruta})));
    if (modo === 'ruta') c.querySelectorAll('[data-lugar]').forEach(d => d.addEventListener('click', () => sumar(d.dataset.lugar)));
    if ($('recGuardar')) $('recGuardar').addEventListener('click', async () => {
      if (await cambiar({accion: 'ruta', nombre: $('recNombre').value, paradas: nueva})) { modo = null; nueva = []; pintar(); MapaVisor.redibujar(); }
    });
    pintarMision();
  }
  function sumar(nombre) {
    if (nueva[nueva.length - 1] === nombre) return;
    const n = $('recNombre').value; nueva.push(nombre); pintar(); $('recNombre').value = n; MapaVisor.redibujar();
  }
  function pintarMision() {
    const e = Mision.est, t = Mision.resumen(e), activa = Mision.activa();
    etiqueta('eMision', activa ? 'ok' : '', activa ? 'recorriendo' : 'quieto');
    guia('recEstado', activa ? 'info' : e && e.bien ? 'ok' : t ? 'aviso' : '', t);
    $('recParar').hidden = !(activa || Mision.mio);
    if ($('recEmpezar')) $('recEmpezar').hidden = activa || Mision.mio;
  }
  RD.on('mision', () => { if (RD.pagina === 'mapas') { pintarMision(); if (Mision.activa() && Mision.est.base === base) MapaVisor.redibujar(); } });
  $('recParar').addEventListener('click', () => { Mision.detener(); avisar('Deteniendo…'); });

  // ---- encima del plano: lugares automáticos, ruta nueva, camino que sigue y robot
  RD.on('plano', d => {
    capa = d;
    if (!mapa3d() || !datos || !datos.ok) return;
    const {g, aPx} = d, lin = (ps, color, ancho, raya) => {
      if (ps.length < 2) return;
      g.strokeStyle = color; g.lineWidth = ancho; g.setLineDash(raya || []); g.lineJoin = 'round'; g.beginPath();
      ps.forEach((p, i) => { const [x, y] = aPx(p[0], p[1]); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); g.setLineDash([]);
    };
    const flecha = (x, y, grados, color) => {
      const [px, py] = aPx(x, y); g.save(); g.translate(px, py); g.rotate(-grados * Math.PI / 180);
      g.fillStyle = color; g.strokeStyle = '#fff'; g.lineWidth = 2; g.beginPath(); g.moveTo(13, 0); g.lineTo(-9, 8); g.lineTo(-5, 0); g.lineTo(-9, -8); g.closePath(); g.fill(); g.stroke(); g.restore();
    };
    datos.lugares.filter(l => l.auto).forEach(l => {
      const [x, y] = aPx(l.x, l.y); g.fillStyle = '#38bdf8'; g.beginPath(); g.arc(x, y, 6, 0, 7); g.fill();
      g.font = '600 12px "RD Sans",system-ui'; g.textAlign = 'center'; g.lineWidth = 3.5; g.strokeStyle = 'rgba(20,16,32,.85)'; g.strokeText(l.nombre, x, y - 11); g.fillStyle = '#d6f1ff'; g.fillText(l.nombre, x, y - 11);
    });
    if (modo === 'ruta') lin(nueva.map(n => datos.lugares.find(l => l.nombre === n)).map(l => [l.x, l.y]), '#a78bfa', 3, [7, 5]);
    if (arrastre) flecha(arrastre.x, arrastre.y, arrastre.yaw, '#f59e0b'); else if (pose) flecha(pose.x, pose.y, pose.yaw, '#f59e0b');
    const e = Mision.est;
    if (Mision.activa() && e.base === base) {
      lin(e.camino || [], '#22c55e', 4);
      if (e.pose) flecha(e.pose[0], e.pose[1], e.pose[2], '#7c3aed');
    }
  });
  const punto = e => { const r = cv.getBoundingClientRect(); return capa.aM(e.clientX - r.left, e.clientY - r.top); };
  cv.addEventListener('pointerdown', e => {
    if (!modo || !capa || !datos || cv.hidden) return;
    const [x, y] = punto(e);
    if (modo === 'pose') { arrastre = {x, y, yaw: 0, px: e.clientX, py: e.clientY}; cv.setPointerCapture(e.pointerId); return; }
    if (modo === 'ruta') {
      const l = datos.lugares.slice().sort((a, b) => Math.hypot(a.x - x, a.y - y) - Math.hypot(b.x - x, b.y - y))[0];
      if (l && Math.hypot(l.x - x, l.y - y) < 0.7) sumar(l.nombre);
      return;
    }
    $('lugNombre').value = ''; $('lugVentana').hidden = false; $('lugVentana').dataset.x = x; $('lugVentana').dataset.y = y; $('lugNombre').focus();
  });
  cv.addEventListener('pointermove', e => {
    if (!arrastre) return;
    arrastre.yaw = Math.atan2(arrastre.py - e.clientY, e.clientX - arrastre.px) * 180 / Math.PI; MapaVisor.redibujar();
  });
  cv.addEventListener('pointerup', e => {
    if (!arrastre) return;
    const a = arrastre; arrastre = null;
    if (Math.hypot(e.clientX - a.px, e.clientY - a.py) < 12) { avisar('Arrastra hacia donde mira el robot antes de soltar.', 'aviso'); MapaVisor.redibujar(); return; }
    pose = {x: a.x, y: a.y, yaw: a.yaw}; modo = null; pintar(); MapaVisor.redibujar();
  });
  $('lugForma').addEventListener('submit', async e => {
    e.preventDefault(); const v = $('lugVentana');
    if (await cambiar({accion: 'lugar', nombre: $('lugNombre').value, x: +v.dataset.x, y: +v.dataset.y})) { v.hidden = true; modo = null; pintar(); }
  });
  $('lugCancelar').addEventListener('click', () => { $('lugVentana').hidden = true; });
})();

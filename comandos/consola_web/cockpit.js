// Cockpit: todo el robot en una pantalla. Video, LIDAR y mapa en vivo (plano, calor, 2.5D), mapeo 2D,
// lugares, E-STOP, Explorar solo y manejo manual.
'use strict';

// ------------------------------------------------------------------ mapeo (lo usan Cockpit y Mapas)
const Mapeo = {
  tipo: null, elegido: false,
  // 3D = cámara de profundidad (RTAB-Map), 2D = LIDAR (slam_toolbox), fusion = Cámara + LIDAR (RTAB-Map
  // con la odometría del LIDAR; solo el servicio). Por defecto la cámara si el 3D está permitido
  // (MAPEO_3D=si) y no hay solo LIDAR; el panel Tk solo hace 3D.
  tipoActual(c) {
    if (!c) return this.tipo || '3d';
    if (c.panel && c.dueno !== 'servicio') return '3d';
    if (!this.elegido || !this.tipo) this.tipo = c.mapeo_3d && (c.camara_conectada !== false || !c.lidar_conectado) ? '3d' : '2d';
    if (this.tipo !== '2d' && !c.mapeo_3d) this.tipo = '2d';
    if (this.tipo === 'fusion' && c.dueno !== 'servicio') this.tipo = '3d';
    if (LIDAR_PROXIMAMENTE) this.tipo = '3d';          // sin LIDAR por ahora: solo la cámara
    return this.tipo;
  },
  pintarTipos(c) {
    const ocupado = c && (c.mapeando || c.preparando || c.guardando);
    const actual = ocupado ? (c.sensores === 'camara+lidar' ? 'fusion' : c.tipo) : this.tipoActual(c);
    const servicio = c && c.panel && c.dueno === 'servicio';
    ['tipoMapeo', 'tipoMapeo2'].forEach(id => $$('#' + id + ' [data-tipo]').forEach(b => {
      const t = b.dataset.tipo, cam = !c || c.camara_conectada !== false, lid = !c || c.lidar_conectado !== false;
      const conectado = t === '3d' ? cam : t === '2d' ? lid : cam && lid;
      b.hidden = t === '3d' ? !(c && c.mapeo_3d) : t === '2d' ? !!(c && c.panel && !servicio) : !(c && c.mapeo_3d && servicio);
      const bloqueado = LIDAR_PROXIMAMENTE && t !== '3d';
      if (bloqueado) b.hidden = false;                 // se ve, con candado: así se sabe que viene
      b.disabled = !!ocupado || bloqueado;
      b.classList.toggle('bloqueado', bloqueado);
      b.classList.toggle('on', t === actual);
      b.title = {
        '3d': cam ? 'Cámara de profundidad Astra Pro + RTAB-Map: mapa 3D con colores y objetos' : 'La cámara no está conectada',
        '2d': lid ? 'LIDAR + slam_toolbox: liviano, para Explorar solo' : 'El LIDAR no está conectado',
        fusion: conectado ? 'Los dos juntos: el LIDAR ubica al robot (no se pierde al girar) y ve 360°; la cámara pone el 3D a color y los objetos'
          : 'Necesita la cámara y el LIDAR conectados'}[t];
      b.style.opacity = conectado || bloqueado ? '' : '.55';
      if (bloqueado) b.title = 'Próximamente: el robot va por ahora solo con la cámara (el LIDAR se suma más adelante)';
    }));
  },
  estado(c) {
    // Quién mapea: el servicio robot-mapeo (2D) o el panel clásico (solo 3D).
    if (!c) return {disponible: false, texto: 'sin conexión', nivel: 'mal', aviso: ''};
    const servicio = c.panel && c.dueno === 'servicio', ocupado = c.mapeando || c.preparando || c.guardando;
    if (!c.panel) return {disponible: false, nivel: '', texto: 'sin servicio',
      aviso: 'No hay quien mapee: instala una vez el servicio de mapeo en la Orin (~/Documents/ROS/comandos/instalar_mapeo_web.sh, sin sudo).'};
    if (!servicio && !ocupado && !c.mapeo_3d) return {disponible: false, nivel: 'aviso', texto: 'panel clásico',
      aviso: 'El panel clásico está abierto y solo hace mapas 3D (apagados por consumo). Ciérralo para mapear en 2D desde aquí.'};
    if (c.guardando) return {disponible: false, ocupado, nivel: 'aviso', texto: 'guardando…', accion: null};
    if (c.mapeando || c.preparando) return {disponible: c.mapeando, ocupado, nivel: 'acento', accion: 'terminar',
      texto: c.mapeando ? 'mapeando' + (c.sensores === 'camara+lidar' ? ' cámara + LIDAR' : c.tipo ? ' ' + c.tipo.toUpperCase() : '')
        : (c.tipo === '2d' ? 'encendiendo el LIDAR…' : c.sensores === 'camara+lidar' ? 'encendiendo cámara y LIDAR…' : 'encendiendo la cámara…')};
    return {disponible: true, nivel: 'ok', texto: 'listo', accion: 'mapear'};
  },
  async alternar(nombre) {
    const e = this.estado(RD.consola);
    if (!e.disponible) { if (e.aviso) avisar(e.aviso, 'mal'); return; }
    if (e.accion === 'terminar' && !await confirmar({titulo: 'Terminar y guardar el mapa',
      texto: 'Se apagan los sensores del mapeo y el mapa queda en Mapas. ¿Terminar ahora?', si: 'Guardar mapa'})) return;
    const tipo = this.tipoActual(RD.consola);
    const r = await pedir('/api/mapeo', {accion: e.accion, nombre: nombre || '', tipo});
    if (r.ok) avisar(e.accion === 'mapear' ? ({'3d': 'Encendiendo la cámara de profundidad y RTAB-Map…', fusion: 'Encendiendo la cámara, el LIDAR y RTAB-Map…'}[tipo]
      || 'Encendiendo el LIDAR y el mapa…') : 'Guardando el mapa…', 'ok');
    else avisar(r.error || 'No se pudo.', 'mal');
  },
};

// ------------------------------------------------------------------ explorar solo (agente con el LIDAR)
// robot_web solo le obedece al agente con el permiso que da EXPLORAR; cualquier orden de una persona se
// lo quita. Esta página, si lo encendió, lo supervisa con un latido cada 0.5 s (sin latido 2 s: se detiene).
const Agente = {
  mio: false, tPedido: 0,
  ESTADOS: {AVANZA: 'avanzando', OBSTACULO: 'obstáculo: espera', BUSCA: 'buscando camino', GIRA: 'girando',
    RETROCEDE: 'retrocede', ATASCADO: 'atascado', SIN_LIDAR: 'esperando el sensor', SIN_IMU: 'sin IMU', SIN_ENLACE: 'sin enlace',
    SIN_MOTORES: 'sin motores', GIRO_INVERTIDO: 'giro al revés', APAGADO: 'apagado'},
  async alternar() {
    const a = RD.agente;
    if ((a && a.vivo) || this.mio) { this.detener(); avisar('Deteniendo la exploración…'); return; }
    if (!await confirmar({titulo: 'Explorar solo',
      texto: (RD.consola && RD.consola.lidar_conectado
        ? 'El robot avanzará solo con el LIDAR: si ve un obstáculo se detiene y busca otro camino, y va haciendo el mapa 2D. '
        : 'El robot avanzará solo con la cámara de profundidad: avanza por donde ve libre, frena ante obstáculos, gira para mirar y va haciendo el mapa 3D. ' +
          'No detecta escaleras hacia abajo ni vidrios: tápalas y acompáñalo. ') +
        'Cualquier tecla, el E-STOP o cerrar esta página lo detienen.', si: 'Empezar a explorar'})) return;
    this.tPedido = Date.now();
    const r = await pedir('/api/agente', {accion: 'explorar', nombre: $('zona').value});
    this.mio = !!r.ok; this.tPedido = Date.now();
    avisar(r.ok ? 'Encendiendo el explorador y sus sensores…' : (r.error || 'No arrancó.'), r.ok ? 'ok' : 'mal');
  },
  detener() { this.mio = false; enviar('/api/agente', {accion: 'detener'}); },
};
setInterval(() => {
  if (!Agente.mio || document.hidden) return;
  const enviado = Date.now();
  pedir('/api/agente/latido', {}).then(r => { if (r && r.ok === false && enviado > Agente.tPedido + 500) Agente.mio = false; });
}, 500);
RD.on('parar', motivo => { if (motivo === 'estop') Agente.mio = false; });
RD.on('manejo', () => { Agente.mio = false; });

(function () {
  // el mapa de calor (distancia a los obstáculos) es la vista principal; se recuerda la última que se escogió
  let modoGuardado = 'calor';
  try { modoGuardado = localStorage.getItem('rd_vista_mapa2') || 'plano'; } catch (e) {}
  if (!['plano', 'calor', '25d'].includes(modoGuardado)) modoGuardado = 'calor';
  // Encuadre FIJO en metros: escala (px por metro, en px de CSS) y centro (x, y del mapa). No se
  // recalcula con cada plano nuevo (antes el mapa se encogía de golpe al crecer o al aparecer un
  // punto lejano); solo cambia con la rueda, al arrastrar, con «Ver todo» o siguiendo al robot.
  const vista = {modo: modoGuardado, escala: null, centro: null, seguir: false, auto: true};   // auto = siempre todo el mapa a la vista
  let imgPlano = new Image(), meta = null, tPlano = 0, tPedidaVista = 0, tVistaVista = 0, camViva = null, tCamPedida = 0;
  let modoCam = 'color';

  // ---------------------------------------------------------------- información
  function anillo(id, fraccion, nivel) {
    const el = $(id);
    el.className = 'anillo ' + (nivel || '');
    el.querySelector('.valor').style.strokeDashoffset = 264 * (1 - Math.max(0, Math.min(1, fraccion)));
  }
  function pintarInfo() {
    const m = RD.motores, a = RD.agente, e = m && m.enlace, t = (m && m.telemetria) || {};
    const vel = Manejo.manejando ? Manejo.vel : a && a.vivo && a.vel ? a.vel : 0;
    $('vVel').textContent = vel;
    anillo('anVel', vel / 100, vel ? '' : '');
    if (m && m.conectada && e) {
      const ms = e.p95_ms ?? e.ultimo_ms;
      $('vEnl').textContent = e.estado === 'caido' ? '✕' : ms != null ? Math.round(ms) : '…';
      anillo('anEnl', ms == null ? 0 : 1 - Math.min(ms, 300) / 300 * 0.85, NIVEL_ENLACE[e.estado]);
    } else { $('vEnl').textContent = '—'; anillo('anEnl', 0, 'mal'); }
    const dir = Manejo.direccion();
    $('fOrden').textContent = dir ? Manejo.NOMBRES[dir] : a && a.vivo ? 'explorando · ' + (Agente.ESTADOS[a.estado] || a.estado || '') : 'detenido';
    const cable = !!(m && m.transporte === 'cable');
    $('fEsp').textContent = !m ? 'sin servicio' : m.conectada
      ? `conectados${cable ? ' por cable' : ''} · ${e && e.firmware ? 'v' + String(e.firmware).replace(/^v/, '') : ''}${e && e.firma && !cable ? ' · firmadas' : ''}`
      : cable ? 'sin conexión (cable)' : 'sin conexión';
    $('fEsp').style.color = m && m.conectada ? 'var(--ok)' : 'var(--mal)';
    $('fYaw').textContent = t.yawAct != null ? Math.round(t.yawAct) + '°' + (t.imuOk === false ? ' (sin IMU)' : '') : '—';
    $('fPerdida').textContent = e && e.perdida_pct != null ? e.perdida_pct + ' %' : '—';
    const rot = !!(e && e.gira_en_sitio);
    $$('#pad [data-k="q"], #pad [data-k="e"]').forEach(b => {
      b.disabled = !rot; b.title = rot ? b.title.replace(/ · .*/, '') : 'Girar en el sitio: necesita el firmware v2 o más nuevo';
    });
  }

  // ---------------------------------------------------------------- mapeo y lugares
  function pintarMapeo() {
    const c = RD.consola, e = Mapeo.estado(c);
    etiqueta('eMapeo', e.nivel, e.texto);
    const b = $('bMapear'), t2 = $('bMapear2');
    b.disabled = !e.disponible;
    b.className = 'btn ancho ' + (e.accion === 'terminar' ? 'peligro' : 'primario');
    b.innerHTML = e.accion === 'terminar' ? ic('cuadrado') + '<span>Terminar y guardar</span>' : ic('play') + '<span>Empezar a mapear</span>';
    t2.disabled = !e.disponible;
    t2.className = 'mosaico' + (e.accion === 'terminar' ? ' activo' : '');
    t2.querySelector('span').textContent = e.accion === 'terminar' ? 'Guardar mapa' : 'Mapear';
    const mapeando = c && c.mapeando;
    Mapeo.pintarTipos(c);
    const es3d = (e.ocupado ? c.tipo : Mapeo.tipoActual(c)) === '3d';
    $('kArea').textContent = es3d ? 'Nodos' : 'Área';
    $('kRec').textContent = es3d ? 'Seguimiento' : 'Recorrido';
    if (es3d) {
      const q = c && c.odom_q;
      $('mArea').textContent = mapeando && c.nodos != null ? c.nodos : '—';
      $('mRec').innerHTML = mapeando && q != null ? `<span style="color:${q >= 100 ? 'var(--ok)' : q >= 50 ? 'var(--aviso)' : 'var(--mal)'}">${q >= 100 ? 'bien' : q >= 50 ? 'débil' : 'perdido'}</span>` : '—';
    } else {
      $('mArea').textContent = mapeando && c.area_m2 != null ? c.area_m2 + ' m²' : '—';
      $('mRec').textContent = mapeando && c.recorrido_m != null ? c.recorrido_m.toFixed(1) + ' m' : '—';
    }
    $('mLug').textContent = mapeando ? (c.lugares || []).length : '—';
    const g = c && c.guia, vigente = g && g.texto && (e.ocupado || Date.now() / 1000 - (g.t || 0) < 60);
    if (vigente) guia('guiaMapeo', g.nivel === 'error' ? 'mal' : g.nivel, g.texto);
    else guia('guiaMapeo', 'aviso', e.aviso || '');
    $('recVivo').className = 'rec' + (mapeando ? ' on' : '');
    // lugares de este mapeo
    const lug = (c && c.lugares) || [];
    $('listaLugares').innerHTML = lug.length ? lug.map((l, i) =>
      `<div class="item"><span class="pin-n">${i + 1}</span><div class="n"><b>${esc(l.nombre)}</b><small>x ${fmt(l.x, 2)} · y ${fmt(l.y, 2)} m</small></div></div>`).join('')
      : `<div class="vacio-txt">${mapeando ? 'Aún no hay lugares: lleva el robot hasta uno y márcalo.' : 'Los lugares se marcan mientras mapeas (entrega, carga, recepción…).'}</div>`;
    $('bLugar').disabled = !mapeando;
    if (c && c.respuesta && c.respuesta.t > (Mapeo.tResp || 0)) {
      if (Mapeo.tResp) avisar(c.respuesta.texto, c.respuesta.ok ? 'ok' : 'mal');
      Mapeo.tResp = c.respuesta.t;
    }
  }
  async function marcar() {
    const nombre = $('nombreLugar').value.trim();
    if (!nombre) { avisar('Escribe el nombre del lugar.', 'mal'); $('nombreLugar').focus(); return; }
    const r = await pedir('/api/lugar', {nombre});
    if (r.ok) { $('nombreLugar').value = ''; avisar(`Guardando «${nombre}»…`); } else avisar(r.error || 'No se pudo.', 'mal');
  }

  // ---------------------------------------------------------------- mapa en vivo
  function cajaDe(cv) {
    const r = cv.getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2);
    if (cv.width !== Math.round(r.width * dpr) || cv.height !== Math.round(r.height * dpr)) {
      cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr);
    }
    const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
    return {g, w: r.width, h: r.height};
  }
  function poseFresca() {
    const p = RD.consola && RD.consola.plano;
    return p && p.pose && Date.now() / 1000 - (p.t_pose || 0) < 3 ? p.pose : null;
  }
  function verTodo() {                       // encuadra el mapa entero (una vez, no en cada plano)
    if (!meta || !meta.w) return;
    const m = meta.limpio || meta, r = $('celdaMapa').getBoundingClientRect(), CAB = 46;      // CAB: la barra de arriba
    if (r.width < 40 || r.height < 90) return;
    let x0 = m.origen[0], y0 = m.origen[1], x1 = x0 + m.w * m.res, y1 = y0 + m.h * m.res;
    const p = poseFresca();
    if (p) { x0 = Math.min(x0, p.x - .4); x1 = Math.max(x1, p.x + .4); y0 = Math.min(y0, p.y - .4); y1 = Math.max(y1, p.y + .4); }
    // mientras mapea, la cámara va en un recuadro sobre el mapa: se deja libre su lado o su alto, lo que muestre más grande el mapa
    const c = $('celdaCam').getBoundingClientRect(), pip = $('vivoGrilla').classList.contains('pip') && c.width > 0 && c.width < r.width * .8;
    const cabe = (dx, dy) => Math.min((r.width - 20 - dx) / (x1 - x0), (r.height - CAB - 14 - dy) / (y1 - y0));
    const lado = pip && cabe(c.width + 12, 0) >= cabe(0, c.height + 12), dx = pip && lado ? c.width + 12 : 0, dy = pip && !lado ? c.height + 12 : 0;
    vista.escala = Math.min(60, Math.max(4, cabe(dx, dy) * (vista.modo === '25d' ? .74 : 1)));      // 60 px/m: al empezar, el mapa chiquito no llena la pantalla
    vista.centro = [(x0 + x1) / 2 + dx / 2 / vista.escala, (y0 + y1) / 2 + (CAB - 14 - dy) / 2 / vista.escala];
  }
  function encuadre() {
    if (vista.auto || vista.escala == null) verTodo();       // crece el mapa o cambia la pantalla: se vuelve a ajustar
    const pose = poseFresca();
    if (vista.centro == null && pose) vista.centro = [pose.x, pose.y];
    if (vista.seguir && pose && vista.centro && vista.escala) {
      // zona muerta: el mapa queda quieto mientras el robot ande por el centro de la vista
      const r = $('celdaMapa').getBoundingClientRect();
      const zx = r.width / 2 / vista.escala * 0.45, zy = r.height / 2 / vista.escala * 0.45;
      const dx = pose.x - vista.centro[0], dy = pose.y - vista.centro[1];
      if (Math.abs(dx) > zx) vista.centro[0] += dx - Math.sign(dx) * zx;
      if (Math.abs(dy) > zy) vista.centro[1] += dy - Math.sign(dy) * zy;
    }
    return vista.escala && vista.centro;
  }
  function dibujarPlano() {
    const {g, w, h} = cajaDe($('cvMapa'));
    g.clearRect(0, 0, w, h);
    const m = meta && meta.limpio || meta;
    if (!m || !imgPlano.complete || !imgPlano.naturalWidth || !encuadre()) return;
    const E = vista.escala, [cx, cy] = vista.centro;
    const aPix = (x, y) => [w / 2 + (x - cx) * E, h / 2 - (y - cy) * E];
    const [ox, oy] = aPix(m.origen[0], m.origen[1] + m.h * m.res);
    g.imageSmoothingEnabled = !!meta.limpio || E * m.res < 2; g.imageSmoothingQuality = 'high';
    g.drawImage(imgPlano, ox, oy, m.w * m.res * E, m.h * m.res * E);
    const paso = E;                            // 1 m en pantalla
    if (paso > 14) {
      g.strokeStyle = 'rgba(255,255,255,.06)'; g.lineWidth = 1;
      for (let x = ((ox % paso) + paso) % paso; x < w; x += paso) { g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h); g.stroke(); }
      for (let y = ((oy % paso) + paso) % paso; y < h; y += paso) { g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }
    }
    if (meta.limpio) {                         // recorrido y escala, nítidos a cualquier zoom
      const cam = meta.camino || [];
      // por donde ya pasó el robot es piso seguro: se pinta del ancho del robot (la cámara casi no ve el piso brillante)
      g.save(); g.globalCompositeOperation = 'destination-over'; g.strokeStyle = 'rgba(94,84,140,.75)'; g.lineWidth = Math.max(6, .5 * E); g.lineJoin = g.lineCap = 'round'; g.beginPath();
      cam.forEach((q, i) => { const [x, y] = aPix(q[0], q[1]), a = cam[i - 1]; if (a && Math.hypot(q[0] - a[0], q[1] - a[1]) < 1.2) g.lineTo(x, y); else g.moveTo(x, y); });
      g.stroke(); g.restore();
      g.strokeStyle = 'rgba(45,212,191,.9)'; g.lineWidth = 2; g.lineJoin = g.lineCap = 'round'; g.beginPath();
      cam.forEach((c, i) => {
        const [x, y] = aPix(c[0], c[1]), a = cam[i - 1];
        if (a && Math.hypot(c[0] - a[0], c[1] - a[1]) < 1.2) g.lineTo(x, y); else g.moveTo(x, y);
      });
      g.stroke();
      const largo = [.5, 1, 2, 5, 10, 20].find(v => v * E >= 50) || 50;
      g.strokeStyle = g.fillStyle = 'rgba(255,255,255,.75)'; g.lineWidth = 2;
      g.beginPath(); g.moveTo(14, h - 18); g.lineTo(14, h - 14); g.lineTo(14 + largo * E, h - 14); g.lineTo(14 + largo * E, h - 18); g.stroke();
      g.font = '600 11px "RD Sans",system-ui'; g.textAlign = 'left'; g.fillText(largo + ' m', 14, h - 23);
    }
    ((RD.consola && RD.consola.lugares) || []).forEach((l, i) => {
      const [x, y] = aPix(l.x, l.y);
      g.fillStyle = '#fbbf24'; g.beginPath(); g.arc(x, y, 8, 0, 7); g.fill();
      g.fillStyle = '#3b2a00'; g.font = '700 10px "RD Sans",system-ui'; g.textAlign = 'center'; g.fillText(i + 1, x, y + 3.5);
      g.font = '600 12px "RD Sans",system-ui'; g.lineJoin = 'round'; g.lineWidth = 3.5; g.strokeStyle = 'rgba(20,16,32,.85)';
      g.strokeText(l.nombre, x, y - 13); g.fillStyle = '#fff4c2'; g.fillText(l.nombre, x, y - 13);
    });
    const pose = poseFresca();
    if (pose) {
      const [x, y] = aPix(pose.x, pose.y), acento = getComputedStyle(document.documentElement).getPropertyValue('--acento').trim() || '#7c3aed';
      g.save(); g.translate(x, y); g.rotate(-pose.yaw);
      g.fillStyle = acento + '44'; g.beginPath(); g.arc(0, 0, 20, 0, 7); g.fill();
      g.fillStyle = acento; g.beginPath(); g.arc(0, 0, 8, 0, 7); g.fill();
      g.strokeStyle = '#fff'; g.lineWidth = 2.5; g.lineCap = 'round';
      g.beginPath(); g.moveTo(0, 0); g.lineTo(17, 0); g.stroke();
      g.beginPath(); g.moveTo(17, 0); g.lineTo(12, -4); g.moveTo(17, 0); g.lineTo(12, 4); g.stroke();
      g.restore();
    }
  }
  function pintarMapa() {
    const c = RD.consola;
    if (c) $('vivoGrilla').classList.toggle('sin-lidar', c.lidar_conectado === false && !(RD.agente && RD.agente.vivo));
    const vivo = c && (c.mapeando || c.guardando);
    if (c) { $('vivoGrilla').classList.toggle('pip', !!vivo && $('vivoGrilla').classList.contains('sin-lidar')); document.querySelector('.cockpit').classList.toggle('mapeando', !!vivo); }
    const p = c && c.plano;
    if (p && p.t_mapa && p.t_mapa !== tPlano && vivo) {
      tPlano = p.t_mapa;
      const nueva = new Image();
      nueva.onload = () => { imgPlano = nueva; meta = p; if (vista.modo === 'plano') dibujarPlano(); };
      nueva.src = (p.limpio ? '/sistema/plano.png?t=' : '/api/plano.png?t=') + p.t_mapa;
    } else if (p && meta && p.t_mapa === meta.t_mapa) Object.assign(meta, p);
    const hay = vivo && meta && meta.w;
    $('vacioMapa').hidden = !!hay;
    $('vacioMapaTxt').textContent = c && c.mapeando ? 'Esperando el primer plano… mueve un poco el robot.'
      : 'Empieza a mapear (o a explorar) para ver el plano en vivo.';
    if (hay) encuadre();
    $('mapaInfo').textContent = hay ? (m => `${(m.w * m.res).toFixed(1)} × ${(m.h * m.res).toFixed(1)} m`)(meta.limpio || meta) +
      (vista.escala ? ` · 1 m = ${Math.round(vista.escala)} px` : '') : '';
    // calor y 2.5D: los dibuja mapa_web.py en la GPU mientras se piden (cada 1.2 s)
    const especial = vista.modo !== 'plano', ahora = Date.now() / 1000, v = c && c.vista;
    const modoSrv = vista.modo === 'calor' ? 'calor' : 'real';
    if (especial && hay && RD.pagina === 'cockpit' && !document.hidden && ahora - tPedidaVista > 1.2) {
      tPedidaVista = ahora;
      const r = $('cvMapa').getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2);
      const datos = vista.modo === 'calor' ? {yaw: 90, pitch: 90} : {yaw: 45, pitch: 38};
      if (vista.escala && vista.centro) Object.assign(datos, {escala: vista.escala * dpr, centro: vista.centro.map(v => +v.toFixed(3))});
      pedir('/api/vista', Object.assign({modo: modoSrv, zoom: 1, W: Math.round(r.width * dpr), H: Math.round(r.height * dpr)}, datos));
    }
    const vigente = especial && hay && v && v.modo === modoSrv && ahora - (v.t || 0) < 5;
    if (vigente && v.t !== tVistaVista) { tVistaVista = v.t; $('imgVista').src = '/api/plano_vista.png?t=' + v.t; }
    $('imgVista').hidden = !vigente;
    $('cvMapa').hidden = especial && vigente;
    $('leyCalor').hidden = !(vista.modo === 'calor' && vigente);
    if (especial && hay && !vigente) $('mapaInfo').textContent = 'calculando en la GPU…';
    if (!especial && hay) dibujarPlano();
  }
  $$('#modoMapa [data-modo]').forEach(x => x.classList.toggle('on', x.dataset.modo === vista.modo));
  $$('#modoMapa [data-modo]').forEach(b => b.addEventListener('click', () => {
    vista.modo = b.dataset.modo; tPedidaVista = 0;
    try { localStorage.setItem('rd_vista_mapa2', vista.modo); } catch (e) {}
    $$('#modoMapa [data-modo]').forEach(x => x.classList.toggle('on', x === b));
    pintarMapa();
  }));
  // zoom con la rueda (alrededor del cursor) y arrastrar para mover; sirve en las tres vistas
  function redibujar() { tPedidaVista = 0; if (vista.modo === 'plano') dibujarPlano(); else pintarMapa(); }
  function ponerSeguir(si) { vista.seguir = si; if (si) ponerAuto(false); $('bSeguir').classList.toggle('on', si); }
  function ponerAuto(si) { vista.auto = si; $('bCentrar').classList.toggle('on', si); }
  new ResizeObserver(() => { if (RD.pagina === 'cockpit') redibujar(); }).observe($('celdaMapa'));
  [$('cvMapa'), $('imgVista')].forEach(el => {
    el.addEventListener('wheel', e => {
      e.preventDefault();
      if (!vista.escala || !vista.centro) return;
      const r = el.getBoundingClientRect(), mx = e.clientX - r.left - r.width / 2, my = e.clientY - r.top - r.height / 2;
      const wx = vista.centro[0] + mx / vista.escala, wy = vista.centro[1] - my / vista.escala;
      ponerAuto(false);
      vista.escala = Math.min(600, Math.max(4, vista.escala * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
      vista.centro = [wx - mx / vista.escala, wy + my / vista.escala];
      redibujar();
    }, {passive: false});
    let arrastre = null;
    el.addEventListener('pointerdown', e => {
      if (!vista.centro) return;
      arrastre = {x: e.clientX, y: e.clientY, c: vista.centro.slice()}; el.setPointerCapture(e.pointerId);
    });
    el.addEventListener('pointermove', e => {
      if (!arrastre || !vista.escala) return;
      const dx = e.clientX - arrastre.x, dy = e.clientY - arrastre.y;
      if (Math.abs(dx) + Math.abs(dy) <= 3 && vista.auto) return;
      ponerAuto(false); ponerSeguir(false);
      vista.centro = [arrastre.c[0] - dx / vista.escala, arrastre.c[1] + dy / vista.escala];
      if (vista.modo === 'plano') dibujarPlano();
    });
    ['pointerup', 'pointercancel'].forEach(t => el.addEventListener(t, () => { if (arrastre) { arrastre = null; redibujar(); } }));
    el.addEventListener('dragstart', e => e.preventDefault());
  });
  $('bCentrar').addEventListener('click', () => { ponerSeguir(false); ponerAuto(true); redibujar(); });
  $('bSeguir').addEventListener('click', () => {
    ponerSeguir(!vista.seguir);
    const pose = poseFresca();
    if (vista.seguir && pose) vista.centro = [pose.x, pose.y];
    redibujar();
  });

  // ---------------------------------------------------------------- LIDAR (radar del agente)
  function dibujarRadar(a) {
    const {g, w, h} = cajaDe($('cvRadar'));
    g.clearRect(0, 0, w, h);
    const R = Object.assign({ancho: .5, largo: .55, d_parar: .35, d_lento: 1, margen: .08, margen_duro: .04}, a.robot || {});
    const k = Math.min(w / 6.5, h / 4.4), cx = w / 2, cy = h * 0.7;
    const P = (x, y) => [cx - y * k, cy - x * k];
    g.strokeStyle = 'rgba(255,255,255,.08)'; g.lineWidth = 1; g.fillStyle = 'rgba(255,255,255,.35)';
    g.font = '11px "RD Sans",system-ui'; g.textAlign = 'left';
    for (let m = 1; m <= 5; m++) { g.beginPath(); g.arc(cx, cy, m * k, 0, 7); g.stroke(); if (m <= 3) g.fillText(m + ' m', cx + 4, cy - m * k - 3); }
    const medio = R.ancho / 2 + R.margen, duro = R.ancho / 2 + R.margen_duro, nariz = R.largo / 2;
    const franja = (x0, x1, m, color) => { const [ax, ay] = P(x1, m), [bx, by] = P(x0, -m); g.fillStyle = color; g.fillRect(ax, ay, bx - ax, by - ay); };
    franja(nariz, nariz + R.d_lento, medio, 'rgba(245,158,11,.14)');
    franja(nariz, nariz + R.d_parar, duro, 'rgba(239,68,68,.25)');
    const acento = getComputedStyle(document.documentElement).getPropertyValue('--acento').trim() || '#7c3aed';
    if (a.objetivo != null) {                    // hacia lo que falta por explorar
      const t = a.objetivo * Math.PI / 180, L = Math.abs(a.objetivo) > 90 ? 1.0 : 2.2;
      const [ex, ey] = P(L * Math.cos(t), L * Math.sin(t)), ang = Math.atan2(ey - cy, ex - cx);
      g.strokeStyle = '#c4b5fd'; g.lineWidth = 2; g.setLineDash([3, 5]);
      g.beginPath(); g.moveTo(cx, cy); g.lineTo(ex, ey); g.stroke(); g.setLineDash([]);
      g.fillStyle = '#c4b5fd'; g.beginPath(); g.moveTo(ex, ey);
      g.lineTo(ex - 10 * Math.cos(ang - .45), ey - 10 * Math.sin(ang - .45)); g.lineTo(ex - 10 * Math.cos(ang + .45), ey - 10 * Math.sin(ang + .45)); g.fill();
      const [lx, ly] = P((L + .28) * Math.cos(t), (L + .28) * Math.sin(t)); g.textAlign = 'center'; g.fillText('por explorar', lx, ly + 4);
    }
    if (a.rumbo != null && a.estado === 'GIRA') {
      const t = a.rumbo * Math.PI / 180, [ex, ey] = P(1.6 * Math.cos(t), 1.6 * Math.sin(t));
      g.strokeStyle = '#5eead4'; g.lineWidth = 2; g.setLineDash([6, 5]); g.beginPath(); g.moveTo(cx, cy); g.lineTo(ex, ey); g.stroke(); g.setLineDash([]);
    }
    for (const [x, y] of a.puntos || []) {
      const frena = Math.abs(y) <= duro && x > 0 && x - nariz <= R.d_parar, lento = Math.abs(y) <= medio && x > 0 && x - nariz <= R.d_lento;
      g.fillStyle = frena ? '#f87171' : lento ? '#fbbf24' : '#e4e0f5';
      const [sx, sy] = P(x, y); g.fillRect(sx - 1.7, sy - 1.7, 3.4, 3.4);
    }
    const [rx, ry] = P(R.largo / 2, R.ancho / 2);
    g.fillStyle = acento + '55'; g.strokeStyle = acento; g.lineWidth = 2;
    g.beginPath(); g.roundRect ? g.roundRect(rx, ry, R.ancho * k, R.largo * k, 6) : g.rect(rx, ry, R.ancho * k, R.largo * k); g.fill(); g.stroke();
    const [nx, ny] = P(R.largo / 2 + .13, 0), [ix, iy] = P(R.largo / 2 - .04, .1), [dx, dy] = P(R.largo / 2 - .04, -.1);
    g.fillStyle = '#fff'; g.beginPath(); g.moveTo(nx, ny); g.lineTo(ix, iy); g.lineTo(dx, dy); g.fill();
  }
  // Sin el agente, los puntos salen de /sistema/lidar (los escribe mapa_web.py con el LIDAR encendido).
  let lidar = null;
  setInterval(async () => {
    if (RD.pagina !== 'cockpit' || document.hidden || (RD.agente && RD.agente.vivo)) return;
    const r = await pedir('/sistema/lidar');
    lidar = r && r.vivo ? r : null;
    pintarAgente();
  }, 250);
  function pintarAgente() {
    const a = RD.agente, vivo = !!(a && a.vivo);
    if (Agente.mio && a && !a.permitido && Date.now() - Agente.tPedido > 1500) Agente.mio = false;
    if (Agente.mio && !vivo && Date.now() - Agente.tPedido > 25000) {
      Agente.detener(); avisar('El agente no arrancó: mira la guía del mapeo.', 'mal');
    }
    const b = $('bExplorar');
    b.disabled = false; b.title = '';
    b.className = 'mosaico' + (vivo ? ' alto' : Agente.mio ? ' activo' : '');
    b.querySelector('span').textContent = vivo ? 'Detener' : Agente.mio ? 'Encendiendo…' : 'Explorar solo';
    b.querySelector('use').setAttribute('href', vivo ? '#i-cuadrado' : '#i-robot');
    if (LIDAR_PROXIMAMENTE && !vivo) {                 // el cuadro LIDAR: «Próximamente» (Explorar solo queda activo)
      $('vacioRadar').hidden = false;
      $('icRadar').querySelector('use').setAttribute('href', '#i-candado');
      $('vacioRadarTxt').innerHTML = '<b>LIDAR · Próximamente</b><br>Por ahora el robot ve solo con la cámara.';
      $('radarInfo').textContent = 'próximamente';
      const {g, w, h} = cajaDe($('cvRadar')); g.clearRect(0, 0, w, h);
      return;
    }
    $('icRadar').querySelector('use').setAttribute('href', '#i-radar');
    const fuente = vivo ? a : lidar;
    const hay = fuente && (fuente.puntos || []).length;
    $('vacioRadar').hidden = !!hay;
    $('vacioRadarTxt').textContent = vivo ? 'Esperando la cámara o el LIDAR…'
      : 'El LIDAR está apagado: se enciende al mapear en 2D (LIDAR 2D) o con «Explorar solo».';
    if (hay && RD.pagina === 'cockpit') dibujarRadar(fuente);
    else if (!hay) { const {g, w, h} = cajaDe($('cvRadar')); g.clearRect(0, 0, w, h); }
    const f = vivo ? a.frontera : null;
    $('radarInfo').textContent = !vivo ? (lidar ? `${lidar.validos} de ${lidar.rayos} rayos · ${lidar.hz} Hz` : '') : [Agente.ESTADOS[a.estado] || a.estado,
      a.frente_m != null ? `frente ${a.frente_m.toFixed(2)} m` : 'frente libre',
      f && f.estado === 'ok' ? `${f.fronteras} por explorar` : f && f.estado === 'sin_fronteras' ? 'todo explorado' : ''].filter(Boolean).join(' · ');
    if (a && a.texto && (vivo || (a.edad_s != null && a.edad_s < 60)) && a.texto !== Agente.ultTexto) {
      if (Agente.ultTexto !== undefined && !vivo) avisar(a.texto, a.fin === 'completo' ? 'ok' : '');
      Agente.ultTexto = a.texto;
    }
  }

  // ---------------------------------------------------------------- cámara
  async function camara() {
    if (RD.pagina !== 'cockpit' || document.hidden) return;
    const c = await pedir('/api/camara');
    if (c.ok === false) return;
    if (c.viva !== camViva) {
      camViva = c.viva;
      $('video').hidden = !c.viva;
      $('video').src = c.viva ? urlCam() : '';
    }
    $('vacioCam').hidden = !!c.viva;
    const encendiendo = c.pedida || Date.now() - tCamPedida < 20000;
    $('vacioCamTxt').textContent = encendiendo ? 'Encendiendo la cámara… (unos segundos)' : 'La cámara está apagada.';
    $('bEncenderCam').hidden = encendiendo;
    $('bCamara').classList.toggle('on', !!c.viva);
    $('bCam2').classList.toggle('activo', !!c.viva);
  }
  const urlCam = () => (modoCam === 'prof' ? '/sistema/profundidad.mjpg?t=' : '/api/camara.mjpg?t=') + Date.now();
  // Video congelado: si el servicio se reinicia o la conexión se corta, el <img> se queda en el último
  // cuadro sin avisar. Cada segundo se compara una miniatura del cuadro; 3 s igual (o sin imagen) → reconectar.
  const vigia = {lienzo: document.createElement('canvas'), firma: null, igual: 0};
  vigia.lienzo.width = 32; vigia.lienzo.height = 24;
  function reconectarVideo(motivo) {
    const v = $('video'); vigia.firma = null; vigia.igual = 0;
    v.src = ''; v.src = urlCam();
    console.info('Video reconectado:', motivo);
  }
  setInterval(() => {
    const v = $('video');
    if (RD.pagina !== 'cockpit' || document.hidden || !camViva || v.hidden) { vigia.igual = 0; return; }
    let firma = '';
    try {
      if (v.naturalWidth) {
        const cx = vigia.lienzo.getContext('2d', {willReadFrequently: true});
        cx.drawImage(v, 0, 0, 32, 24);
        const d = cx.getImageData(0, 0, 32, 24).data;
        let a = 0, b = 0;
        for (let i = 0; i < d.length; i += 4) { a = (a + d[i] + d[i + 1] * 3 + d[i + 2] * 7) % 1000003; b = (b * 31 + d[i + 1]) % 1000003; }
        firma = a + ':' + b;
      }
    } catch (e) { firma = ''; }
    vigia.igual = firma && firma === vigia.firma ? vigia.igual + 1 : firma ? 0 : vigia.igual + 1;
    vigia.firma = firma || vigia.firma;
    if (vigia.igual >= 3) reconectarVideo('3 s sin cuadros nuevos');
  }, 1000);
  $('video').addEventListener('error', () => { if (camViva) setTimeout(() => camViva && reconectarVideo('error'), 1000); });
  $$('#modoCam [data-cam]').forEach(b => b.addEventListener('click', () => {
    modoCam = b.dataset.cam;
    $$('#modoCam [data-cam]').forEach(x => x.classList.toggle('on', x === b));
    if (camViva) { $('video').src = ''; $('video').src = urlCam(); }
  }));
  function encenderCam() {
    if (camViva) { avisar('La cámara ya está encendida (se apaga al cerrar el mapeo o el panel).'); return; }
    tCamPedida = Date.now(); enviar('/api/camara/encender'); RD.emitir('camPedida'); camara();
  }

  // ---------------------------------------------------------------- botones
  $('bMapear').addEventListener('click', () => Mapeo.alternar($('zona').value));
  $$('#tipoMapeo [data-tipo], #tipoMapeo2 [data-tipo]').forEach(b => b.addEventListener('click', () => {
    Mapeo.tipo = b.dataset.tipo; Mapeo.elegido = true; pintarMapeo();
  }));
  $('bMapear2').addEventListener('click', () => Mapeo.alternar($('zona').value));
  $('bExplorar').addEventListener('click', () => Agente.alternar());
  $('bEstop').addEventListener('click', () => { Manejo.parar('estop'); avisar('E-STOP: robot detenido.', 'mal'); });
  $('bDestrabar').addEventListener('click', () => { enviar('/api/accion', {nombre: 'UNSTUCK'}); avisar('Micro-pulso para destrabar las ruedas.'); });
  RD.on('motores', m => { $('bDestrabar').hidden = !(m && m.telemetria && m.telemetria.destrabe); });
  $('bLugar').addEventListener('click', marcar);
  $('nombreLugar').addEventListener('keydown', e => { if (e.key === 'Enter') marcar(); });
  $('bEncenderCam').addEventListener('click', encenderCam);
  $('bCamara').addEventListener('click', encenderCam);
  $('bCam2').addEventListener('click', encenderCam);
  $('bCompleta').addEventListener('click', () => pantallaCompleta($('vivoGrilla').parentElement));
  $$('[data-max]').forEach(b => b.addEventListener('click', () => {
    const celda = $(b.dataset.max), grilla = $('vivoGrilla'), ya = celda.classList.contains('maxima');
    $$('.celda').forEach(x => x.classList.remove('maxima'));
    grilla.classList.toggle('max', !ya); if (!ya) celda.classList.add('maxima');
    setTimeout(() => { tPedidaVista = 0; pintarMapa(); pintarAgente(); }, 30);
  }));
  atarPad('pad');
  $$('#perfil [data-vel]').forEach(b => b.addEventListener('click', () => Manejo.ponerVel(+b.dataset.vel)));
  Manejo.ponerVel(Manejo.vel);

  RD.on('motores', () => { if (RD.pagina === 'cockpit') pintarInfo(); });
  RD.on('consola', () => { pintarMapeo(); if (RD.pagina === 'cockpit') pintarMapa(); });
  RD.on('agente', () => { pintarAgente(); if (RD.pagina === 'cockpit') pintarInfo(); });
  setInterval(camara, 1500);
  let tRedim = null;
  addEventListener('resize', () => { clearTimeout(tRedim); tRedim = setTimeout(() => { tPedidaVista = 0; if (RD.pagina === 'cockpit') pintarMapa(); }, 250); });

  registrar('cockpit', {
    entrar() { fijarHash('#cockpit'); camViva = null; camara(); pintarInfo(); pintarMapeo(); pintarMapa(); pintarAgente(); },
    salir() { $('video').src = ''; camViva = null; if (Manejo.manejando || Manejo.teclas.size) Manejo.parar('foco'); },
  });
})();

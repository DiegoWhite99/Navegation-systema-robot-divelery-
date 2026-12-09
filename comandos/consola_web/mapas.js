// Mapas: lista de los guardados (2D del LIDAR y 3D), visor con calor / real / plano en 2D o 2.5D
// (lo dibuja la GPU de la Orin), detalles con la calidad, lugares y papelera.
'use strict';
(function () {
  let mapas = [], sel = null, filtro = 'todos', infoSel = null, metaPlano = null, imgPlano = new Image();
  const vista = {modo: 'calor', yaw: 90, pitch: 90, zoom: 1};
  let pendiente = false, otra = false, urlVista = null;

  const fecha = c => { const t = String(c || '').replace('T', ' '); return t ? t.slice(0, 16) : '—'; };
  const fechaDeBase = b => { const m = /_(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})/.exec(b); return m ? `${m[3]}/${m[2]}/${m[1]} ${m[4]}:${m[5]}` : ''; };
  const duracion = s => s == null ? '—' : s < 90 ? Math.round(s) + ' s' : Math.round(s / 60) + ' min';

  async function cargar() {
    const r = await pedir('/api/mapas');
    if (!Array.isArray(r)) { $('listaMapas').innerHTML = `<div class="vacio-txt">${esc(r.error || 'No pude leer los mapas.')}</div>`; return; }
    mapas = r; pintarLista();
  }
  function pintarLista() {
    const lista = mapas.filter(m => filtro === 'todos' || m.tipo === filtro);
    $('listaMapas').innerHTML = lista.length ? lista.map(m => `
      <div class="mapa-item${m.base === sel ? ' sel' : ''}" data-base="${esc(m.base)}">
        <div class="fila"><b>${esc(m.nombre && m.nombre !== m.base ? m.nombre : 'Mapa ' + fechaDeBase(m.base))}</b>
          <span class="insignia ${m.tipo === '3d' ? 'd3' : ''}">${m.tipo.toUpperCase()}</span></div>
        <div class="fila"><small>${esc(fechaDeBase(m.base))}${m.area_m2 ? ' · ' + m.area_m2 + ' m²' : ''} · ${m.lugares.length} ${m.lugares.length === 1 ? 'lugar' : 'lugares'}</small>
          <span style="flex:1"></span>
          <div class="acciones"><button class="icono-btn borrar" data-borrar="${esc(m.base)}" title="Mover a la papelera">${ic('basura')}</button></div></div>
      </div>`).join('')
      : `<div class="vacio-txt">${mapas.length ? 'No hay mapas de este tipo.' : 'Todavía no hay mapas. Crea uno con «Empezar un mapa nuevo» o desde el Cockpit.'}</div>`;
    $$('#listaMapas .mapa-item').forEach(el => el.addEventListener('click', e => {
      if (e.target.closest('[data-borrar]')) return;
      escoger(el.dataset.base);
    }));
    $$('#listaMapas [data-borrar]').forEach(b => b.addEventListener('click', () => borrar(b.dataset.borrar)));
  }
  async function borrar(base) {
    const m = mapas.find(x => x.base === base);
    if (!await confirmar({titulo: 'Mover a la papelera', peligro: true, si: 'Mover a la papelera',
      texto: `«${m && m.nombre !== base ? m.nombre : 'Mapa ' + fechaDeBase(base)}» se mueve a mapas/${base.slice(4, 6)}/papelera (se puede recuperar a mano).`})) return;
    const r = await pedir(`/sistema/mapa/${base}/borrar`, {});
    avisar(r.ok ? r.texto : r.error, r.ok ? 'ok' : 'mal');
    if (r.ok) { if (sel === base) { sel = null; infoSel = null; pintarDetalle(); mostrar(); fijarHash('#mapas'); } cargar(); }
  }

  async function escoger(base) {
    sel = base; infoSel = null; metaPlano = null; pintarLista(); fijarHash('#mapas/' + base);
    const m = mapas.find(x => x.base === base);
    $('visorTitulo').textContent = m ? (m.nombre && m.nombre !== base ? m.nombre : 'Mapa ' + fechaDeBase(base)) : base;
    pintarDetalle();
    pedir('/sistema/mapa/' + base).then(r => { if (sel === base && r && r.base) { infoSel = r; pintarDetalle(); } });
    if (m && m.plano) {
      pedir(`/api/mapa/${base}.json`).then(r => { if (sel === base && r && r.w) { metaPlano = r; if (vista.modo === 'plano') mostrar(); } });
      const img = new Image(); img.onload = () => { if (sel === base) { imgPlano = img; if (vista.modo === 'plano') mostrar(); } };
      img.src = `/api/mapa/${base}.png?t=${Date.now()}`;
    }
    if (m && !m.nube && vista.modo !== 'plano') vista.modo = 'plano';
    mostrar();
  }

  // ---------------------------------------------------------------- detalles y calidad
  function calidad(m, info) {
    const q = info && info.info || {};
    if (m.tipo === '2d') {
      const c = q.calidad2d || {}, area = c.area_m2 ?? m.area_m2;
      if (area == null) return {nivel: 'gris', texto: 'Sin datos de calidad', n: null};
      const n = area >= 20 ? 5 : area >= 10 ? 4 : area >= 4 ? 3 : area >= 1 ? 2 : 1;
      return {nivel: n >= 4 ? '' : n === 3 ? 'aviso' : 'mal', texto: ['Muy pequeño', 'Pequeño', 'Aceptable', 'Bueno', 'Excelente'][n - 1], n};
    }
    const sem = (q.calidad || {}).semaforo || (q.calidad || {}).nivel;
    if (!sem) return {nivel: 'gris', texto: 'Sin calificar', n: null};
    return {nivel: sem === 'verde' ? '' : sem === 'amarillo' ? 'aviso' : 'mal', texto: {verde: 'Buena', amarillo: 'Regular', rojo: 'Mala'}[sem] || sem, n: null};
  }
  function pintarDetalle() {
    const m = mapas.find(x => x.base === sel);
    if (!m) { $('detalleCuerpo').innerHTML = '<div class="vacio-txt">Escoge un mapa de la lista.</div>'; return; }
    const q = calidad(m, infoSel), i = (infoSel && infoSel.info) || {}, c2 = i.calidad2d || {};
    $('detalleCuerpo').innerHTML = `
      <div class="calidad-q ${q.nivel}"><span>Calidad</span><span>${esc(q.texto)}${q.n ? ` · ${q.n}/5` : ''}</span></div>
      <dl class="pares">
        <dt>Tipo</dt><dd>${m.tipo === '2d' ? '2D · LIDAR' : '3D · cámara'}</dd>
        <dt>Creado</dt><dd>${esc(fechaDeBase(m.base))}</dd>
        ${m.area_m2 != null ? `<dt>Área de piso</dt><dd>${m.area_m2} m²</dd>` : ''}
        ${c2.recorrido_m != null ? `<dt>Recorrido</dt><dd>${fmt(c2.recorrido_m, 1)} m</dd>` : ''}
        ${c2.duracion_s != null ? `<dt>Duración</dt><dd>${duracion(c2.duracion_s)}</dd>` : ''}
        ${i.estado ? `<dt>Estado</dt><dd>${esc(i.estado)}</dd>` : ''}
        ${infoSel ? `<dt>Tamaño</dt><dd>${infoSel.tam_mb} MB · ${infoSel.archivos.length} archivos</dd>` : ''}
        <dt>Nombre interno</dt><dd><code>${esc(m.base)}</code></dd>
      </dl>
      <div class="sub">Lugares</div>
      <div class="lista">${m.lugares.length ? m.lugares.map((l, k) => `<div class="item"><span class="pin-n">${k + 1}</span><div class="n"><b>${esc(l.nombre)}</b><small>x ${fmt(l.x, 2)} · y ${fmt(l.y, 2)} m</small></div></div>`).join('')
        : '<div class="vacio-txt">Este mapa no tiene lugares marcados.</div>'}</div>
      <div class="botones"><button class="btn chico" id="bBorrarSel">${ic('basura')}Mover a la papelera</button></div>`;
    $('bBorrarSel').addEventListener('click', () => borrar(m.base));
  }

  // ---------------------------------------------------------------- visor
  function pintarBarra() {
    const m = mapas.find(x => x.base === sel) || {};
    $$('#vModo [data-vmodo]').forEach(b => {
      b.classList.toggle('on', b.dataset.vmodo === vista.modo);
      b.disabled = !sel || (b.dataset.vmodo === 'plano' ? !m.plano : !m.nube);
    });
    const en3d = !!sel && vista.modo !== 'plano' && !!m.nube;
    $$('#vVer button, [data-vgiro], [data-vzoom]').forEach(b => { b.disabled = !en3d; });
    $$('#vVer [data-vver]').forEach(b => b.classList.toggle('on', en3d && (b.dataset.vver === 'arriba') === (vista.pitch === 90)));
  }
  function mostrar() {
    pintarBarra();
    const m = mapas.find(x => x.base === sel);
    $('leyGuardado').hidden = true;
    if (!m) {
      $('imgGuardado').hidden = true; $('cvGuardado').hidden = true; $('vacioVisor').hidden = false;
      $('vacioVisorTxt').textContent = mapas.length ? 'Escoge un mapa de la lista.' : 'Todavía no hay mapas guardados.'; $('infoVisor').textContent = '';
      return;
    }
    if (!m.nube && !m.plano) {
      $('imgGuardado').hidden = true; $('cvGuardado').hidden = true; $('vacioVisor').hidden = false;
      $('vacioVisorTxt').textContent = 'Este mapa no tiene plano ni nube guardada: vuelve a mapear la zona.'; return;
    }
    if (vista.modo === 'plano') {
      $('imgGuardado').hidden = true; $('cvGuardado').hidden = false;
      const listo = metaPlano && imgPlano.complete && imgPlano.naturalWidth;
      $('vacioVisor').hidden = !!listo; $('vacioVisorTxt').textContent = 'Cargando el plano…'; $('infoVisor').textContent = '';
      if (listo) dibujarPlano(m);
    } else pedirVista();
  }
  function dibujarPlano(m) {
    const cv = $('cvGuardado'), r = cv.getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2);
    cv.width = r.width * dpr; cv.height = r.height * dpr;
    const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, r.width, r.height);
    const k = Math.min(r.width / metaPlano.w, r.height / metaPlano.h) * 0.94;
    const ox = (r.width - metaPlano.w * k) / 2, oy = (r.height - metaPlano.h * k) / 2;
    g.imageSmoothingEnabled = false; g.drawImage(imgPlano, ox, oy, metaPlano.w * k, metaPlano.h * k);
    m.lugares.forEach((l, i) => {
      const x = ox + (l.x - metaPlano.origen[0]) / metaPlano.res * k, y = oy + (metaPlano.h - (l.y - metaPlano.origen[1]) / metaPlano.res) * k;
      g.fillStyle = '#fbbf24'; g.beginPath(); g.arc(x, y, 8, 0, 7); g.fill();
      g.fillStyle = '#3b2a00'; g.font = '700 10px "RD Sans",system-ui'; g.textAlign = 'center'; g.fillText(i + 1, x, y + 3.5);
      g.font = '600 12px "RD Sans",system-ui'; g.lineJoin = 'round'; g.lineWidth = 3.5; g.strokeStyle = 'rgba(20,16,32,.85)';
      g.strokeText(l.nombre, x, y - 13); g.fillStyle = '#fff4c2'; g.fillText(l.nombre, x, y - 13);
    });
    $('infoVisor').textContent = `${(metaPlano.w * metaPlano.res).toFixed(1)} × ${(metaPlano.h * metaPlano.res).toFixed(1)} m`;
  }
  async function pedirVista() {
    if (!sel || vista.modo === 'plano') return;
    if (pendiente) { otra = true; return; }
    pendiente = true; otra = false;
    const base = sel, r0 = $('visorArea').getBoundingClientRect(), dpr = Math.min(devicePixelRatio || 1, 2);
    const q = new URLSearchParams({modo: vista.modo, yaw: vista.yaw, pitch: vista.pitch, zoom: vista.zoom.toFixed(3),
      W: Math.round(Math.min(1920, Math.max(320, r0.width * dpr))), H: Math.round(Math.min(1200, Math.max(240, r0.height * dpr)))});
    const t0 = performance.now();
    $('infoVisor').textContent = 'dibujando en la GPU…';
    const lento = setTimeout(() => { if (sel === base) $('infoVisor').textContent = 'preparando la GPU (la primera vez tarda unos 15 s)…'; }, 1500);
    try {
      const r = await fetch(`/api/mapa/${base}/vista.png?` + q, {cache: 'no-store'});
      if (r.status === 401) { location.href = '/'; return; }
      if (!r.ok) { const e = await r.json().catch(() => ({})); throw new Error(e.error || (r.status === 404 ? 'Falta reiniciar robot-web para ver esta vista.' : 'error ' + r.status)); }
      const blob = await r.blob();
      if (base === sel && vista.modo !== 'plano') {
        if (urlVista) URL.revokeObjectURL(urlVista);
        urlVista = URL.createObjectURL(blob);
        $('imgGuardado').src = urlVista; $('imgGuardado').hidden = false; $('cvGuardado').hidden = true; $('vacioVisor').hidden = true;
        $('leyGuardado').hidden = vista.modo !== 'calor';
        $('infoVisor').textContent = `${((performance.now() - t0) / 1000).toFixed(1)} s · ${r.headers.get('X-Vista-Gpu') === '1' ? 'GPU' : 'CPU'}`;
      }
    } catch (e) {
      if (base === sel) { $('imgGuardado').hidden = true; $('vacioVisor').hidden = false; $('vacioVisorTxt').textContent = e.message; $('infoVisor').textContent = ''; }
    }
    clearTimeout(lento); pendiente = false;
    if (otra) pedirVista();
  }

  $$('#vModo [data-vmodo]').forEach(b => b.addEventListener('click', () => { vista.modo = b.dataset.vmodo; mostrar(); }));
  $$('#vVer [data-vver]').forEach(b => b.addEventListener('click', () => {
    Object.assign(vista, b.dataset.vver === 'arriba' ? {yaw: 90, pitch: 90, zoom: 1} : {yaw: 45, pitch: 38, zoom: 1});
    pintarBarra(); pedirVista();
  }));
  $$('[data-vgiro]').forEach(b => b.addEventListener('click', () => { vista.yaw = (vista.yaw + +b.dataset.vgiro + 360) % 360; pedirVista(); }));
  $$('[data-vzoom]').forEach(b => b.addEventListener('click', () => { vista.zoom = Math.min(8, Math.max(0.3, vista.zoom * +b.dataset.vzoom)); pedirVista(); }));
  $$('#filtroMapas [data-f]').forEach(b => b.addEventListener('click', () => {
    filtro = b.dataset.f; $$('#filtroMapas [data-f]').forEach(x => x.classList.toggle('on', x === b)); pintarLista();
  }));
  $('bRefrescarMapas').addEventListener('click', cargar);
  $('bMapear3').addEventListener('click', () => Mapeo.alternar(''));
  let tRedim = null;
  addEventListener('resize', () => { if (RD.pagina !== 'mapas' || !sel) return; clearTimeout(tRedim); tRedim = setTimeout(mostrar, 350); });

  let guardandoAntes = false;
  RD.on('consola', c => {
    const e = Mapeo.estado(c);
    etiqueta('eMapeo2', e.nivel, e.texto);
    Mapeo.pintarTipos(c);
    const b = $('bMapear3');
    b.disabled = !e.disponible;
    b.className = 'btn ancho ' + (e.accion === 'terminar' ? 'peligro' : 'primario');
    b.innerHTML = e.accion === 'terminar' ? ic('cuadrado') + '<span>Terminar y guardar</span>' : ic('play') + '<span>Empezar un mapa nuevo</span>';
    const g = c && c.guia, vigente = g && g.texto && (e.ocupado || Date.now() / 1000 - (g.t || 0) < 60);
    if (vigente) guia('guiaMapeo2', g.nivel === 'error' ? 'mal' : g.nivel, g.texto); else guia('guiaMapeo2', 'aviso', e.aviso || '');
    const guardando = !!(c && (c.guardando || c.mapeando));
    if (guardandoAntes && !guardando && RD.pagina === 'mapas') setTimeout(cargar, 1500);   // mapa nuevo en la lista
    guardandoAntes = guardando;
  });

  registrar('mapas', {
    async entrar(arg) {
      await cargar();
      if (arg && arg !== sel && mapas.some(m => m.base === arg)) escoger(arg);
      else if (!sel && mapas.length) escoger((mapas.find(m => m.nube || m.plano) || mapas[0]).base);
      else { fijarHash(sel ? '#mapas/' + sel : '#mapas'); mostrar(); }
    },
  });
})();

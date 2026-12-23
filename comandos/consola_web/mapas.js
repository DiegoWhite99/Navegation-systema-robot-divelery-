// Mapas: lista de los guardados (2D del LIDAR y 3D), visor con calor / real / plano en 2D o 2.5D
// (lo dibuja la GPU de la Orin), detalles con la calidad, lugares y papelera.
'use strict';
(function () {
  let mapas = [], sel = null, filtro = 'todos', infoSel = null, metaPlano = null, imgPlano = new Image();
  const vista = {modo: 'calor', yaw: 90, pitch: 90, zoom: 1};
  let pendiente = false, otra = false, urlVista = null;
  let unirModo = false, marcados = new Set(), tUnion = null, unionVista = false;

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
    $('listaMapas').innerHTML = lista.length ? lista.map(m => {
      const marcable = m.tipo === '3d', marcado = unirModo && marcados.has(m.base);
      const clase = unirModo ? (marcable ? (marcado ? ' marcado' : '') : ' apagado') : (m.base === sel ? ' sel' : '');
      return `
      <div class="mapa-item${clase}" data-base="${esc(m.base)}"${unirModo && !marcable ? ' title="Solo se unen mapas 3D de la cámara"' : ''}>
        <div class="fila">${unirModo && marcable ? `<span class="marca">${ic('check')}</span>` : ''}${m.semaforo ? `<span class="punto ${SEM[m.semaforo] || ''}" title="Calidad ${esc(TXT_SEM[m.semaforo] || '')}${m.nota != null ? ' · ' + m.nota + '/100' : ''}"></span>` : ''}<b>${esc(m.nombre && m.nombre !== m.base ? m.nombre : 'Mapa ' + fechaDeBase(m.base))}</b>
          ${m.unido ? '<span class="insignia unido">UNIDO</span>' : ''}<span class="insignia ${m.tipo === '3d' ? 'd3' : ''}">${m.tipo.toUpperCase()}</span></div>
        <div class="fila"><small>${esc(fechaDeBase(m.base))}${m.area_m2 ? ' · ' + m.area_m2 + ' m²' : ''} · ${m.lugares.length} ${m.lugares.length === 1 ? 'lugar' : 'lugares'}</small>
          <span style="flex:1"></span>
          ${unirModo ? '' : `<div class="acciones"><button class="icono-btn borrar" data-borrar="${esc(m.base)}" title="Mover a la papelera">${ic('basura')}</button></div>`}</div>
      </div>`;
    }).join('')
      : `<div class="vacio-txt">${mapas.length ? 'No hay mapas de este tipo.' : 'Todavía no hay mapas. Crea uno con «Empezar un mapa nuevo» o desde el Cockpit.'}</div>`;
    $$('#listaMapas .mapa-item').forEach(el => el.addEventListener('click', e => {
      if (e.target.closest('[data-borrar]')) return;
      if (unirModo) return marcar(el.dataset.base);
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
    if (r.ok) { if (sel === base) { sel = null; infoSel = null; RD.emitir('mapa', null); pintarDetalle(); mostrar(); fijarHash('#mapas'); } cargar(); }
  }

  async function escoger(base) {
    sel = base; infoSel = null; metaPlano = null; pintarLista(); fijarHash('#mapas/' + base); RD.emitir('mapa', base);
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
  const SEM = {verde: 'ok', amarillo: 'aviso', rojo: 'mal'}, TXT_SEM = {verde: 'Buena', amarillo: 'Regular', rojo: 'Mala'};
  const NIVEL_SEM = {verde: '', amarillo: 'aviso', rojo: 'mal'};
  function calidad(m, info) {
    const q = info && info.info || {};
    const k = q.calificacion;                          // medir_mapa.py: semáforo con nota 0–100
    if (k && k.semaforo) return {nivel: NIVEL_SEM[k.semaforo], texto: TXT_SEM[k.semaforo], nota: k.nota, n: null};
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
      ${i.calificacion && i.calificacion.puntos ? semaforoHtml(i.calificacion)
        : `<div class="calidad-q ${q.nivel}"><span>Calidad</span><span>${esc(q.texto)}${q.n ? ` · ${q.n}/5` : ''}</span></div>
           ${m.tipo === '3d' || m.tipo === '2d' ? '<p class="cal-sin">Usa «Medir y calificar» para ver el semáforo punto por punto.</p>' : ''}`}
      ${medidasHtml(i.medicion)}
      ${recorridosHtml(i.union)}
      <div class="sub">Datos del mapa</div>
      <dl class="pares det">
        <dt>Tipo</dt><dd>${m.tipo === '2d' ? '2D · LIDAR' : m.unido ? '3D · unido de ' + m.unido_de + ' mapas' : '3D · cámara'}</dd>
        ${m.union ? `<dt>Recorridos conectados</dt><dd>${m.union.conectados ?? '?'} de ${m.union.recorridos}${m.union.todos_conectados ? '' : ' · faltan vistas en común'}</dd>` : ''}
        ${m.ruta ? `<dt>Plano de navegación</dt><dd>celda ${Math.round((m.ruta.celda_m || 0) * 100)} cm</dd>` : ''}
        <dt>Creado</dt><dd>${esc(fechaDeBase(m.base))}</dd>
        ${m.area_m2 != null && !i.medicion ? `<dt>Área de piso</dt><dd>${m.area_m2} m²</dd>` : ''}
        ${c2.recorrido_m != null ? `<dt>Recorrido</dt><dd>${fmt(c2.recorrido_m, 1)} m</dd>` : ''}
        ${c2.duracion_s != null ? `<dt>Duración</dt><dd>${duracion(c2.duracion_s)}</dd>` : ''}
        ${i.estado ? `<dt>Estado</dt><dd>${esc(i.estado)}</dd>` : ''}
        ${i.unido_de && !(i.union && Array.isArray(i.union.detalle)) ? `<dt>Hecho con</dt><dd>${i.unido_de.map(u => esc(u.nombre && u.nombre !== u.base ? u.nombre : 'Mapa ' + fechaDeBase(u.base))).join(' · ')}</dd>` : ''}
        ${infoSel ? `<dt>Tamaño</dt><dd>${infoSel.tam_mb} MB · ${infoSel.archivos.length} archivos</dd>` : ''}
        <dt>Nombre interno</dt><dd><code>${esc(m.base)}</code></dd>
      </dl>
      <div class="sub">Lugares</div>
      <div class="lista">${m.lugares.length ? m.lugares.map((l, k) => `<div class="item"><span class="pin-n">${k + 1}</span><div class="n"><b>${esc(l.nombre)}</b><small>x ${fmt(l.x, 2)} · y ${fmt(l.y, 2)} m</small></div></div>`).join('')
        : '<div class="vacio-txt">Este mapa no tiene lugares marcados.</div>'}</div>
      <div class="botones">
        <button class="btn chico" id="bMedirSel" title="Mide el área y califica el mapa con el semáforo">${ic('regla')}<span>${i.medicion ? 'Volver a medir' : 'Medir y calificar'}</span></button>
        <button class="btn chico" id="bSimularSel" title="Prueba este mapa con el robot en el simulador 3D (no mueve el robot real)">${ic('robot')}Simular</button>
        ${m.tipo === '3d' ? `<button class="btn chico" id="bUbicarSel" title="El robot busca dónde está dentro de este mapa, solo con la cámara (RTAB-Map + red de lugares). No mueve el robot.">${ic('mapa')}<span>${RD.consola && RD.consola.ubicando === m.base ? 'Dejar de ubicarme' : 'Ubicarme aquí'}</span></button>` : ''}
        <button class="btn chico" id="bBorrarSel">${ic('basura')}Mover a la papelera</button></div>`;
    $('bBorrarSel').addEventListener('click', () => borrar(m.base));
    $('bMedirSel').addEventListener('click', () => medir(m.base));
    $('bSimularSel').addEventListener('click', () => { location.hash = '#simulador/' + m.base; });
    if ($('bUbicarSel')) $('bUbicarSel').addEventListener('click', () => ubicar(m.base));
  }
  // calificación de medir_mapa.py: semáforo grande con la nota, lo que lo frena, qué mejorar (con su
  // consejo, lo más grave primero) y lo que está bien en fichas chicas
  function semaforoHtml(k) {
    const cls = SEM[k.semaforo] || '', nota = Math.max(0, Math.min(100, +k.nota || 0));
    const orden = {rojo: 0, amarillo: 1, verde: 2};
    const puntos = k.puntos.slice().sort((a, b) => (orden[a.semaforo] ?? 3) - (orden[b.semaforo] ?? 3) || (b.peso || 0) - (a.peso || 0));
    const mejorar = puntos.filter(p => p.semaforo !== 'verde'), bien = puntos.filter(p => p.semaforo === 'verde');
    const pts = p => `${Math.round((p.puntaje || 0) * (p.peso || 0))} de ${p.peso} pts`;
    const frena = k.semaforo !== 'verde' && Array.isArray(k.graves) && k.graves.length
      ? `<p class="cal-frena">Lo que más le baja la nota: <b>${k.graves.map(esc).join('</b> y <b>')}</b>.</p>` : '';
    return `
      <div class="cal ${cls}">
        <div class="cal-cab">
          <div class="cal-luces" aria-hidden="true"><i class="r ${k.semaforo === 'rojo' ? 'on' : ''}"></i><i class="a ${k.semaforo === 'amarillo' ? 'on' : ''}"></i><i class="v ${k.semaforo === 'verde' ? 'on' : ''}"></i></div>
          <div class="cal-nota"><small>Calidad del mapa</small><b>${esc(TXT_SEM[k.semaforo] || k.texto || '')}</b><span>${nota}<small>/100</small></span></div>
          <div class="cal-escala" title="Rojo por debajo de 45, amarillo de 45 a 69, verde desde 70">
            <div class="cal-barra" role="meter" aria-valuemin="0" aria-valuemax="100" aria-valuenow="${nota}" aria-label="Nota del mapa"><i style="width:${nota}%"></i></div>
            <div class="cal-marcas"><span style="left:0;transform:none">0</span><span style="left:45%">45</span><span style="left:70%">70</span><span style="left:auto;right:0;transform:none">100</span></div>
          </div>
          ${frena}
        </div>
        ${mejorar.length ? `<div class="sub">Qué mejorar · ${mejorar.length}</div>
        <div class="cal-puntos">${mejorar.map(p => `
          <div class="cal-punto ${SEM[p.semaforo] || ''}">
            <div class="cp-cab"><span class="punto ${SEM[p.semaforo] || ''}"></span><b>${esc(p.nombre)}</b><span class="cp-pts" title="Lo que aporta a la nota de 100">${pts(p)}</span></div>
            <div class="cp-valor">${esc(p.valor)}</div>
            <div class="cp-barra"><i style="width:${Math.round((p.puntaje || 0) * 100)}%"></i></div>
            ${p.consejo ? `<p>${esc(p.consejo)}</p>` : ''}
          </div>`).join('')}</div>` : ''}
        ${bien.length ? `<div class="sub">Lo que está bien · ${bien.length}</div>
        <div class="cal-bien">${bien.map(p => `
          <div class="cal-ok" title="${esc(pts(p))}"><span class="punto ok"></span><div><b>${esc(p.nombre)}</b><small>${esc(p.valor)}</small></div></div>`).join('')}</div>` : ''}
      </div>`;
  }
  function medidasHtml(d) {
    if (!d) return '';
    return `<div class="sub">Medidas</div>
      <div class="cal-medidas">
        <div><b>${fmt(d.area_libre_m2, 1)}</b><small>m² de piso libre</small></div>
        <div><b>${fmt(d.area_navegable_m2, 1)}</b><small>m² donde cabe el robot</small></div>
        <div><b>${fmt(d.area_total_m2, 1)}</b><small>m² del lugar</small></div>
        <div><b>${fmt(d.largo_m, 1)} × ${fmt(d.ancho_m, 1)}</b><small>m de largo × ancho</small></div>
      </div>
      <dl class="pares det">
        <dt>Obstáculos</dt><dd>${fmt(d.area_obstaculos_m2, 1)} m²</dd>
        <dt>Piso conocido</dt><dd>${Math.round((d.cobertura || 0) * 100)} % del lugar</dd>
        <dt>Zonas donde cabe</dt><dd>${d.zonas ?? '—'}${d.zonas > 1 ? ' · hay pasos donde no cabe' : ''}</dd>
        ${d.recorrido_m != null ? `<dt>Recorrido</dt><dd>${fmt(d.recorrido_m, 1)} m</dd>` : ''}
        <dt>Robot (con margen)</dt><dd>${Math.round((d.radio_robot_m || 0) * 200)} cm de ancho</dd>
      </dl>`;
  }
  // recorridos de un mapa unido: plegados (son muchos); los que quedaron fuera abren la sección
  function recorridosHtml(u) {
    if (!u || !Array.isArray(u.detalle)) return '';
    const sueltos = u.detalle.filter(r => !r.conectado).length;
    return `<details class="cal-plegable"${sueltos ? ' open' : ''}><summary class="sub">Recorridos unidos · ${u.conectados} de ${u.recorridos}${sueltos ? ` · ${sueltos} fuera` : ''}</summary>
      <div class="lista">${u.detalle.slice().sort((a, b) => (a.conectado ? 1 : 0) - (b.conectado ? 1 : 0)).map(r => `
        <div class="item recorrido ${r.conectado ? '' : 'suelto'}"><span class="punto ${r.conectado ? 'ok' : 'mal'}"></span>
          <div class="n"><b>${esc(r.nombre && r.nombre !== r.base ? r.nombre : 'Mapa ' + fechaDeBase(r.base))}</b>
          <small>${r.conectado ? `${r.enlaces} enlaces${r.visto_m2 != null ? ` · ve ${fmt(r.visto_m2, 1)} m²` : ''}${r.solo_el_m2 ? ` · aporta ${fmt(r.solo_el_m2, 1)} m² propios` : ''}${r.comparte_pct ? ` · comparte ${r.comparte_pct} %` : ''}`
            : 'quedó fuera: ' + esc(r.motivo || 'sin vistas en común con el resto')}</small></div></div>`).join('')}</div></details>`;
  }
  // ¿dónde estoy? el servicio robot-mapeo enciende la cámara y RTAB-Map en modo localización
  async function ubicar(base) {
    const dejar = RD.consola && RD.consola.ubicando === base;
    const r = await pedir('/api/mapeo', dejar ? { accion: 'dejar_ubicar' } : { accion: 'ubicar', base });
    if (!r.ok) avisar(r.error || 'No se pudo.', 'mal');
    else avisar(dejar ? 'Dejo de ubicarme…' : 'Buscando dónde estoy: mira la franja de arriba.', 'ok');
    const b = $('bUbicarSel');
    if (b && r.ok) b.querySelector('span').textContent = dejar ? 'Ubicarme aquí' : 'Dejar de ubicarme';
  }

  async function medir(base) {
    const b = $('bMedirSel');
    if (b) { b.disabled = true; b.querySelector('span').textContent = 'Midiendo…'; }
    const r = await pedir(`/sistema/mapa/${base}/medir`, {});
    if (r.error === 'no existe') avisar('Falta reiniciar la consola (systemctl --user restart robot-panel-url) para medir mapas.', 'mal');
    else if (!r.ok) avisar(r.error || 'No se pudo medir.', 'mal');
    else {
      const k = r.calificacion;
      avisar(`Calidad ${TXT_SEM[k.semaforo].toLowerCase()} (${k.nota}/100) · ${fmt(r.medicion.area_libre_m2, 1)} m² libres`, SEM[k.semaforo] === 'ok' ? 'ok' : SEM[k.semaforo]);
    }
    await cargar();
    if (sel === base) { const x = await pedir('/sistema/mapa/' + base); if (sel === base && x && x.base) infoSel = x; pintarDetalle(); }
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
    const O = metaPlano.origen, R = metaPlano.res;     // recorrer.js dibuja encima: lugares, ruta y robot
    RD.emitir('plano', {g, base: sel, aPx: (x, y) => [ox + (x - O[0]) / R * k, oy + (metaPlano.h - (y - O[1]) / R) * k],
      aM: (px, py) => [(px - ox) / k * R + O[0], (metaPlano.h - (py - oy) / k) * R + O[1]]});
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

  // ---------------------------------------------------------------- unir mapas
  const nombreMapa = b => { const m = mapas.find(x => x.base === b); return m && m.nombre && m.nombre !== b ? m.nombre : 'Mapa ' + fechaDeBase(b); };
  function pintarUnir() {
    $('unirCaja').hidden = !unirModo;
    $('bUnirModo').classList.toggle('on', unirModo);
    const n = marcados.size;
    $('bUnir').disabled = n < 2;
    $('bUnir').querySelector('span').textContent = n < 2 ? 'Marca al menos 2' : `Unir ${n} mapas`;
  }
  function modoUnir(si) {
    unirModo = si;
    if (si) {
      marcados = new Set();
      if (filtro === '2d') { filtro = '3d'; $$('#filtroMapas [data-f]').forEach(x => x.classList.toggle('on', x.dataset.f === '3d')); }
    }
    pintarUnir(); pintarLista();
  }
  function marcar(base) {
    const m = mapas.find(x => x.base === base);
    if (!m || m.tipo !== '3d') return;
    if (marcados.has(base)) marcados.delete(base);
    else if (marcados.size >= 12) return avisar('Se pueden unir hasta 12 mapas a la vez.', 'aviso');
    else marcados.add(base);
    pintarUnir(); pintarLista();
  }
  async function unir() {
    const bases = [...marcados], nombre = $('unirNombre').value.trim();
    if (!await confirmar({titulo: 'Unir mapas', si: `Unir ${bases.length} mapas`,
      texto: `Se crea un mapa nuevo con ${bases.map(nombreMapa).join(', ')}. Los mapas de origen no se tocan. Tarda de 30 s a unos minutos.`})) return;
    const r = await pedir('/api/mapas/unir', {bases, nombre});
    if (r.status === 404) return avisar('Falta reiniciar robot-web para unir mapas.', 'mal');
    if (!r.ok) return avisar(r.error || 'No se pudo empezar a unir.', 'mal');
    $('unirNombre').value = ''; modoUnir(false); unionVista = true; seguirUnion();
  }
  function pintarUnion(u) {
    $('unirVentana').hidden = !unionVista;
    if (!unionVista) return;
    const terminado = u.estado !== 'uniendo', bien = u.estado === 'listo';
    $('unirTitulo').textContent = !terminado ? 'Uniendo tu mapa' : bien ? 'Tu mapa unido está listo'
      : u.estado === 'cancelado' ? 'Unión cancelada' : 'No se pudo unir';
    $('unirSub').textContent = (u.nombre || 'Mapa unido') + (u.bases ? ` · ${u.bases.length} mapas` : '');
    $('unirIconos').className = 'unir-iconos' + (terminado ? ' fin ' + (bien ? 'ok' : 'mal') : '');
    $('unirLinea').classList.toggle('fin', terminado);
    const pct = bien ? 100 : u.pct || 0;
    $('unirBarra').style.width = pct + '%';
    $('unirPct').textContent = terminado ? '' : pct + ' %';
    const pasos = {uniendo: 'Buscando los mismos sitios en los recorridos', exportando: 'Sacando la nube 3D',
      plano: 'Dibujando el plano de navegación', guardando: 'Guardando'};
    $('unirPaso').textContent = terminado ? '' : (pasos[u.paso] || 'Preparando') + '…';
    guia('unirTexto', terminado ? (bien ? (u.nivel || 'ok') : u.estado === 'cancelado' ? 'aviso' : 'mal') : '', terminado || u.paso === 'uniendo' ? u.texto : '');
    $('bUnirParar').hidden = terminado; $('bUnirCerrar').hidden = !terminado; $('bUnirVer').hidden = !(bien && u.resultado);
  }
  let resultadoVisto = null;
  async function seguirUnion() {
    clearTimeout(tUnion);
    const u = await pedir('/api/mapas/union');
    if (!u || u.ok === false) return;
    if (u.andando) unionVista = true;
    pintarUnion(u);
    if (u.andando) { tUnion = setTimeout(seguirUnion, 1000); return; }
    if (unionVista && u.estado === 'listo' && u.resultado && u.resultado !== resultadoVisto) {
      resultadoVisto = u.resultado;
      await cargar();
    }
  }
  $('bUnirModo').addEventListener('click', () => modoUnir(!unirModo));
  $('bUnirCancelar').addEventListener('click', () => modoUnir(false));
  $('bUnir').addEventListener('click', unir);
  $('bUnirParar').addEventListener('click', async () => {
    if (!await confirmar({titulo: 'Cancelar la unión', peligro: true, si: 'Cancelar la unión', no: 'Seguir', texto: 'Se pierde lo que lleva; los mapas de origen no se tocan.'})) return;
    await pedir('/api/mapas/unir', {accion: 'cancelar'}); seguirUnion();
  });
  const cerrarUnion = () => { unionVista = false; $('unirVentana').hidden = true; };
  $('bUnirCerrar').addEventListener('click', cerrarUnion);
  $('bUnirVer').addEventListener('click', () => { cerrarUnion(); if (resultadoVisto && mapas.some(m => m.base === resultadoVisto)) escoger(resultadoVisto); });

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

  window.MapaVisor = {redibujar: () => { if (vista.modo === 'plano') mostrar(); }, plano: () => { vista.modo = 'plano'; mostrar(); }, recargar: cargar};
  registrar('mapas', {
    async entrar(arg) {
      await cargar();
      seguirUnion();
      if (arg && arg !== sel && mapas.some(m => m.base === arg)) escoger(arg);
      else if (!sel && mapas.length) escoger((mapas.find(m => m.nube || m.plano) || mapas[0]).base);
      else { fijarHash(sel ? '#mapas/' + sel : '#mapas'); mostrar(); }
    },
  });
})();

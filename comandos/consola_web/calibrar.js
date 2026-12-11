// Calibrar: revisión completa, enlace (30 s), ruedas y Hall (en el aire), IMU y medidas del robot.
// La lógica está en comandos/calibracion.py; aquí solo se muestra y se guía.
'use strict';
(function () {
  let cal = null, vio = {}, midiendo = false, editando = false, probando = false;
  const LED_NIVEL = {ok: 'ok', aviso: 'warn', mal: 'bad'}, LED_REV = {ok: 'ok', ojo: 'warn', no: 'bad'};
  const TXT = {ok: 'bien', aviso: 'con avisos', mal: 'no pasó'};
  const AYUDA = {
    ROBOT_ANCHO: 'De lado a lado por lo más ancho, ruedas incluidas.',
    ROBOT_LARGO: 'Del frente a la cola, por lo más largo.',
    ROBOT_ENTRE_RUEDAS: 'Del centro de una rueda motriz al centro de la otra.',
    LIDAR_X: 'Del punto medio entre las ruedas al centro del LIDAR: + adelante, − atrás.',
    LIDAR_GIRO_GRADOS: 'Hacia dónde mira el 0° del LIDAR desde el frente: + izquierda, − derecha.',
  };
  const FASES = {FWD: 'Adelante', REV: 'Atrás', ROTL: 'Girando en el sitio', STOP: 'Leyendo los sensores…'};
  const etq = (id, r, sin) => etiqueta(id, r ? {ok: 'ok', aviso: 'aviso', mal: 'mal'}[r.nivel] : '', r ? `${TXT[r.nivel] || r.nivel} · ${r.fecha}` : sin);

  async function cargar(revisar) {
    const r = await pedir('/api/calibracion' + (revisar ? '?revisar=1' : ''));
    if (!r || r.ok === false || !r.revision) {
      $('cSello').textContent = 'SIN DATOS'; $('cSello').className = 'sello mal';
      $('cFaltan').textContent = r.error || 'Sin respuesta del servicio de motores.'; return;
    }
    cal = r; pintar();
  }
  function pintar() {
    const r = cal, pr = r.pruebas || {}, rev = r.revision || [];
    $('cSello').textContent = r.listo ? '✓ LISTO PARA TRABAJAR' : 'FALTA CALIBRAR';
    $('cSello').className = 'sello ' + (r.listo ? 'ok' : 'falta');
    $('cFaltan').textContent = r.listo ? 'Revisión, enlace, ruedas, IMU y medidas: todo en orden.' : 'Falta: ' + r.faltan.join(' · ') + '.';
    $('cFecha').textContent = 'revisado a las ' + new Date(r.t * 1000).toLocaleTimeString();
    const malos = rev.filter(i => i.estado === 'no').length, ojos = rev.filter(i => i.estado === 'ojo').length;
    const med = Object.values(r.medidas || {}), sinMed = med.filter(d => !d.anotada).length;
    const pasos = [
      ['cRev', '1 · Revisión', malos ? 'mal' : ojos ? 'aviso' : 'ok', malos ? `${malos} con problemas` : ojos ? `${ojos} para mirar` : 'todo bien'],
      ['cEnl', '2 · Enlace', pr.enlace?.nivel, pr.enlace ? TXT[pr.enlace.nivel] : 'sin medir'],
      ['cRue', '3 · Ruedas', pr.ruedas?.nivel, pr.ruedas ? TXT[pr.ruedas.nivel] : 'sin probar'],
      ['cImu', '4 · IMU', pr.imu?.nivel, pr.imu ? TXT[pr.imu.nivel] : 'sin probar'],
      ['cMed', '5 · Medidas', sinMed ? 'aviso' : 'ok', sinMed ? `faltan ${sinMed} de ${med.length}` : 'anotadas'],
    ];
    $('cPasos').innerHTML = pasos.map(([id, t, n, sub]) =>
      `<button class="paso" data-ir="${id}"><b><span class="led ${LED_NIVEL[n] || ''}"></span>${t}</b>${esc(sub)}</button>`).join('');
    let html = '', grupo = null;
    for (const i of rev) {
      if (i.grupo !== grupo) { grupo = i.grupo; html += `<div class="g">${esc(grupo)}</div>`; }
      html += `<div class="i ${esc(i.estado)}"><span class="led ${LED_REV[i.estado] || ''}"></span><span class="n">${esc(i.nombre)}</span>` +
        `<span class="d">${esc(i.detalle)}${i.estado !== 'ok' && i.consejo ? `<span class="c">→ ${esc(i.consejo)}</span>` : ''}</span></div>`;
    }
    $('cLista').innerHTML = html || '<div class="vacio-txt">Sin datos de la revisión.</div>';
    etq('cEnlEst', pr.enlace, 'sin medir'); etq('cRueEst', pr.ruedas, 'sin probar'); etq('cImuEst', pr.imu, 'sin probar');
    if (pr.enlace && !midiendo && !$('eRes').classList.contains('on')) guia('eRes', pr.enlace.nivel, pr.enlace.texto);
    if (pr.ruedas_nota && !probando) pintarNotaRuedas(Object.assign({texto: pr.ruedas_nota.texto}, pr.ruedas_nota.detalle), pr.ruedas_nota.fecha);
    if (pr.ruedas && !$('rRes').classList.contains('on')) guia('rRes', pr.ruedas.nivel, `Última prueba (${pr.ruedas.fecha}): ${pr.ruedas.texto}`);
    if (pr.imu && !$('iRes').classList.contains('on')) guia('iRes', pr.imu.nivel, pr.imu.texto);
    if (r.midiendo_enlace && !midiendo) empezarEnlace();
    if (!editando) {
      $('cMedidas').innerHTML = Object.entries(r.medidas || {}).map(([k, d]) =>
        `<label for="m_${k}">${esc(d.nombre)}<small>${esc(AYUDA[k] || '')}${d.anotada ? '' : ' Sin anotar: se usa el valor de fábrica.'}</small></label>` +
        `<input class="campo${d.anotada ? '' : ' sin'}" id="m_${k}" data-k="${k}" type="text" inputmode="decimal" autocomplete="off" title="Entre ${d.min} y ${d.max}" value="${esc(d.valor)}">`).join('');
      etiqueta('cMedEst', sinMed ? 'aviso' : 'ok', sinMed ? `faltan ${sinMed}` : 'anotadas');
    }
  }
  $('bRevisar').addEventListener('click', () => { $('cSello').textContent = 'Revisando…'; $('cSello').className = 'sello'; cargar(true); });
  $('cPasos').addEventListener('click', e => { const b = e.target.closest('.paso'); if (b) $(b.dataset.ir).scrollIntoView({behavior: 'smooth', block: 'start'}); });

  // medidas → robot.conf (el servidor solo acepta números dentro de lo posible)
  $('cMedidas').addEventListener('input', () => { editando = true; });
  $('bMedidas').addEventListener('click', async () => {
    const medidas = {};
    $$('#cMedidas input').forEach(i => { medidas[i.dataset.k] = i.value.trim().replace(',', '.'); });
    const r = await pedir('/api/calibracion/medidas', {medidas});
    guia('respMedidas', r.ok ? 'ok' : 'mal', r.ok ? 'Guardadas en robot.conf: el modo Explorar las usa desde la próxima vez que arranque.' : r.error);
    if (r.ok) { editando = false; cargar(); }
  });

  // enlace: lo de ahora y la medición de 30 s con veredicto
  function pintarEnlace() {
    const e = RD.motores && RD.motores.enlace;
    const ms = v => v == null ? '—' : `${Math.round(v)}<small> ms</small>`;
    $('cEnlNum').innerHTML = `<div><small>Mediana</small><b>${ms(e && e.p50_ms)}</b></div><div><small>p95</small><b>${ms(e && e.p95_ms)}</b></div>
      <div><small>Máximo</small><b>${ms(e && e.max_ms)}</b></div><div><small>Pérdida</small><b>${e && e.perdida_pct != null ? e.perdida_pct : '—'}<small> %</small></b></div>`;
  }
  function empezarEnlace() { midiendo = true; $('bEnlace').disabled = true; $('eBarra').classList.add('on'); guia('eRes', '', ''); }
  $('bEnlace').addEventListener('click', async () => {
    const r = await pedir('/api/calibracion/enlace', {segundos: 30});
    if (r.ok) empezarEnlace(); else guia('eRes', 'mal', r.error);
  });
  async function enlaceTick() {
    if (!midiendo) return;
    const p = await pedir('/api/calibracion/enlace');
    if (p.midiendo) {
      $('eProg').style.width = Math.min(100, p.transcurrido_s / p.segundos * 100) + '%';
      $('bEnlace').querySelector('span').textContent = `Midiendo… ${Math.max(0, Math.ceil(p.segundos - p.transcurrido_s))} s`;
      return;
    }
    midiendo = false; $('bEnlace').disabled = false; $('bEnlace').querySelector('span').textContent = 'Medir 30 s';
    $('eBarra').classList.remove('on'); $('eProg').style.width = '0';
    if (p.resultado) guia('eRes', p.resultado.nivel, p.resultado.texto);
    cargar();
  }

  // nota de la prueba de ruedas (A–F): la da el servidor (calificar_ruedas) al terminar de medir
  const NOTA_TXT = {A: 'Excelente', B: 'Bien', C: 'Regular', D: 'Mal', F: 'Falla'};
  const NOTA_NIVEL = {A: 'ok', B: 'ok', C: 'aviso', D: 'mal', F: 'mal'};
  function pintarNotaRuedas(n, fecha) {
    if (!n || !n.nota) return;
    $('rNota').textContent = n.nota; $('rNota').className = 'nota-enlace ' + (NOTA_NIVEL[n.nota] || '');
    $('rNotaTxt').textContent = `${n.nota} · ${NOTA_TXT[n.nota] || ''}`;
    $('rNotaSub').textContent = (fecha ? `Última prueba: ${fecha}` : 'Prueba recién hecha') +
      (n.simetria != null ? ` · las ruedas cuentan parejo al ${Math.round(n.simetria * 100)} %` : '') + ` · ${n.texto}`;
    const fase = f => !f ? '<td class="cero">sin datos</td>' :
      '<td>' + ['A', 'B', 'C'].map(k => `<span class="${(f[k] || []).length === 2 ? 'mas' : 'menos'}">${k}${(f[k] || []).length === 2 ? '✓' : '✗'}</span>`).join(' ') + '</td>';
    const R = n.ruedas || {}, lados = [['izq', 'Rueda izq.'], ['der', 'Rueda der.']];
    $('rNotaTabla').innerHTML = '<tr><th></th>' + lados.map(([, t]) => `<th>${t}</th>`).join('') + '</tr>' +
      '<tr><td>Nota</td>' + lados.map(([l]) => `<td class="${NOTA_NIVEL[R[l]?.nota] === 'ok' ? 'mas' : 'menos'}"><b>${esc(R[l]?.nota ?? '—')}</b> (${R[l]?.puntos ?? '—'})</td>`).join('') + '</tr>' +
      '<tr><td>Fases Hall</td>' + lados.map(([l]) => fase(R[l]?.fases)).join('') + '</tr>' +
      '<tr><td>Pulsos adelante</td>' + lados.map(([l]) => `<td>${R[l]?.pulsos?.FWD ?? '—'}</td>`).join('') + '</tr>';
    $('rNotaTabla').hidden = false;
  }

  // ruedas: en el aire; la persona dice cómo giró cada una y el servidor da el diagnóstico
  function ver(paso) { ['rPaso1', 'rProbando', 'rPaso2'].forEach(id => { $(id).hidden = id !== paso; }); }
  $('rAire').addEventListener('change', e => { $('bRuedas').disabled = !e.target.checked; });
  $('bRuedas').addEventListener('click', async () => {
    if (!$('rAire').checked) return;
    probando = true; $('rFase').textContent = '…'; ver('rProbando'); guia('rRes', '', '');
    const r = await pedir('/api/calibracion/ruedas', {fase: 'medir', en_el_aire: true});
    probando = false; $('rAire').checked = false; $('bRuedas').disabled = true;
    if (!r.ok) { ver('rPaso1'); guia('rRes', 'mal', r.error); return; }
    pintarNotaRuedas(r.medida.calificacion, null);
    const m = r.medida, celda = v => `<td class="${Math.abs(v) < 10 ? 'cero' : v > 0 ? 'mas' : 'menos'}">${v > 0 ? '+' : ''}${v}</td>`;
    const filas = [['FWD', 'Adelante'], ['REV', 'Atrás'], ['ROTL', 'Giro en el sitio']].filter(([k]) => m.pruebas[k]);
    $('rTabla').innerHTML = '<tr><th>Pulsos contados</th><th>Rueda izq.</th><th>Rueda der.</th></tr>' +
      filas.map(([k, n]) => `<tr><td>${n}</td>${celda(m.pruebas[k].izq)}${celda(m.pruebas[k].der)}</tr>`).join('') +
      (m.yaw_cambio != null ? `<tr><td>Giro del cuerpo (IMU)</td><td colspan="2">${m.yaw_cambio > 0 ? '+' : ''}${m.yaw_cambio}°</td></tr>` : '');
    vio = {}; $$('.elige button').forEach(b => b.classList.remove('on')); $('bVeredicto').disabled = true; ver('rPaso2');
  });
  $('bRuedasStop').addEventListener('click', () => Manejo.parar('estop'));
  $('bRepetir').addEventListener('click', () => { ver('rPaso1'); guia('rRes', '', ''); });
  $$('.elige').forEach(f => f.querySelectorAll('button').forEach(b => b.addEventListener('click', () => {
    vio[f.dataset.lado] = b.dataset.v;
    f.querySelectorAll('button').forEach(x => x.classList.toggle('on', x === b));
    $('bVeredicto').disabled = !(vio.izq && vio.der);
  })));
  $('bVeredicto').addEventListener('click', async () => {
    const r = await pedir('/api/calibracion/ruedas', {fase: 'veredicto', vio});
    if (!r.ok) { guia('rRes', 'mal', r.error); return; }
    guia('rRes', r.nivel, r.texto); cargar();
  });
  // mientras prueba las ruedas, cualquier tecla la corta (también lo hace el servidor con cualquier orden)
  addEventListener('keydown', e => { if (probando && RD.pagina === 'calibrar' && !['Shift', 'Control', 'Alt', 'Meta'].includes(e.key)) Manejo.parar('estop'); });

  // IMU: el firmware la recalibra solo con el robot en STOP
  $('bImu').addEventListener('click', async () => {
    $('bImu').disabled = true; $('bImu').querySelector('span').textContent = 'Calibrando… no lo muevas';
    const r = await pedir('/api/calibracion/imu', {});
    $('bImu').disabled = false; $('bImu').querySelector('span').textContent = 'Recalibrar IMU';
    if (!r.ok) { guia('iRes', 'mal', r.error); return; }
    guia('iRes', r.resultado.nivel, r.resultado.texto); cargar();
  });

  RD.on('motores', m => {
    if (RD.pagina !== 'calibrar') return;
    pintarEnlace();
    if (probando) $('rFase').textContent = FASES[((m && m.orden) || 'STOP').split(' ')[0]] || '…';
  });
  let relojes = [];
  registrar('calibrar', {
    entrar() {
      fijarHash('#calibrar'); cargar(); pintarEnlace();
      relojes.forEach(clearInterval);
      relojes = [setInterval(enlaceTick, 1000), setInterval(() => { if (!probando && !midiendo) cargar(); }, 15000)];
    },
    salir() { relojes.forEach(clearInterval); relojes = []; },
  });
})();

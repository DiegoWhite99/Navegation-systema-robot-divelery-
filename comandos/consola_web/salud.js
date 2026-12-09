// Salud: la Orin (sistema), la red, el enlace con la ESP32, los servicios, los sensores y las redes WiFi.
'use strict';
(function () {
  let ultima = null;
  const nivelPct = (v, aviso, mal) => v == null ? '' : v >= mal ? 'mal' : v >= aviso ? 'aviso' : 'ok';
  const tiempo = s => { const d = Math.floor(s / 86400), h = Math.floor(s % 86400 / 3600), m = Math.floor(s % 3600 / 60);
    return (d ? d + ' d ' : '') + (d || h ? h + ' h ' : '') + m + ' min'; };
  const senal = pct => { const n = pct == null ? 0 : pct >= 75 ? 4 : pct >= 50 ? 3 : pct >= 30 ? 2 : 1;
    return `<span class="senal">${[1, 2, 3, 4].map(i => `<i class="${i <= n ? 'on' : ''}"></i>`).join('')}</span>`; };
  const fila = (etq, valor, pct, nivel) => `<div class="barra-fila"><span>${etq}</span><div class="regla"><i class="${nivel}" style="width:${Math.max(0, Math.min(100, pct || 0))}%"></i></div><b>${valor}</b></div>`;

  async function cargar() {
    const s = await pedir('/sistema/salud');
    if (!s || s.ok === false) { $('saludHora').textContent = s.error || 'sin datos'; return; }
    ultima = s;
    const si = s.sistema, red = s.red;
    $('saludHora').textContent = 'actualizado ' + new Date(s.t * 1000).toLocaleTimeString();
    $('sSistema').innerHTML = `
      <dt>Placa</dt><dd>${esc(si.modelo)}</dd>
      <dt>Sistema (L4T)</dt><dd>${esc(si.l4t || '—')}</dd>
      <dt>Modo de energía</dt><dd>${esc(si.energia || '—')}</dd>
      <dt>Encendida hace</dt><dd>${tiempo(si.encendido_s)}</dd>
      <dt>Carga (1 · 5 · 15 min)</dt><dd>${si.carga.join(' · ')}</dd>`;
    const t = si.temperatura_max;
    $('sBarras').innerHTML =
      fila('CPU', fmt(si.cpu_pct, 0, ' %'), si.cpu_pct, nivelPct(si.cpu_pct, 70, 90)) +
      fila('GPU', fmt(si.gpu_pct, 0, ' %'), si.gpu_pct, nivelPct(si.gpu_pct, 70, 90)) +
      fila('RAM', `${fmt(si.ram_usada_gb, 1)} / ${fmt(si.ram_total_gb, 1)} GB`, si.ram_usada_gb / si.ram_total_gb * 100,
        nivelPct(si.ram_usada_gb / si.ram_total_gb * 100, 75, 90)) +
      fila('Temperatura', fmt(t, 0, ' °C'), t, nivelPct(t, 70, 85)) +
      fila('Disco', `${fmt(si.disco_usado_gb, 0)} / ${fmt(si.disco_total_gb, 0)} GB`, si.disco_usado_gb / si.disco_total_gb * 100,
        nivelPct(si.disco_usado_gb / si.disco_total_gb * 100, 80, 92));
    const w = red.wifi || {}, lat = red.latencia;
    $('sRed').innerHTML = `
      <dt>WiFi</dt><dd>${w.ssid ? `${senal(w.senal_pct)} ${esc(w.ssid)}` : '<span style="color:var(--mal)">sin conexión</span>'}</dd>
      ${w.ssid ? `<dt>Señal · banda</dt><dd>${fmt(w.senal_pct, 0, ' %')} · ${w.frecuencia_mhz ? (w.frecuencia_mhz > 4000 ? '5 GHz' : '2.4 GHz') : '—'}</dd>` : ''}
      <dt>IP por WiFi</dt><dd>${esc(w.ip || '—')}</dd>
      <dt>IP por cable</dt><dd>${esc((red.cable || {}).ip || '—')}</dd>
      <dt>Puerta de enlace</dt><dd>${lat && lat.media_ms != null ? `${fmt(lat.media_ms, 0)} ms (máx ${fmt(lat.max_ms, 0)} ms, pérdida ${fmt(lat.perdida_pct, 0)} %)` : 'midiendo…'}</dd>
      <dt>Al encender</dt><dd>${esc({lugar: 'WiFi del lugar', ap: 'hotspot propio', wifi: 'WiFi guardada'}[red.arranque] || red.arranque || '—')}</dd>`;
    $('sServicios').innerHTML = s.servicios.map(v => {
      const activo = v.activo === 'active', instalado = v.habilitado !== 'no instalado';
      const nivel = activo ? 'ok' : !instalado ? 'gris' : v.nombre === 'cosmos-vision' ? 'gris' : 'aviso';
      return `<div class="item"><span class="icono-item ${nivel}">${ic(activo ? 'check' : instalado ? 'reloj' : 'x')}</span>
        <div class="n"><b>${esc(v.que)}</b><small><code>${esc(v.nombre)}</code> · ${activo ? 'encendido' : instalado ? 'apagado' : 'no instalado'}${v.donde === 'usuario' ? ' · de usuario' : ''}</small></div></div>`;
    }).join('');
    pintarSensores();
  }
  function pintarSensores() {
    if (!ultima) return;
    const se = ultima.sensores, m = RD.motores, t = (m && m.telemetria) || {};
    const filas = [
      ['camara', 'Cámara de profundidad (Astra Pro)', se.camara, se.camara ? 'conectada por USB' : 'no aparece en USB'],
      LIDAR_PROXIMAMENTE && !se.lidar
        ? ['candado', 'LIDAR (YDLIDAR X2) · próximamente', null, 'por ahora el robot va solo con la cámara']
        : ['radar', 'LIDAR (YDLIDAR X2)', se.lidar, se.lidar ? 'conectado · ' + se.lidar_puerto.split('/').pop() : 'no conectado (se reconoce por su adaptador CP2102)'],
      ['chip', 'ESP32 (motores)', m && m.conectada, m ? (m.conectada ? m.puerto : m.error || 'sin conexión') : 'sin servicio de motores'],
      ['brujula', 'IMU (MPU6050)', t.imuOk, t.imuOk == null ? 'sin datos' : t.imuOk ? 'responde' : 'no responde'],
      ['rueda', 'Sensores Hall', t.okIzq && t.okDer, t.okIzq == null ? 'sin datos' : `izquierdo ${t.okIzq ? '✓' : '✗'} · derecho ${t.okDer ? '✓' : '✗'}`],
      m && m.transporte === 'cable'
        ? ['usb', 'Cable USB de la ESP32 (ADuM3160)', !!se.cable_esp32, se.cable_esp32 ? 'conectado: las órdenes a los motores van por él' : 'desconectado: los motores no reciben órdenes']
        : ['usb', 'Cable USB de la ESP32', null, se.cable_esp32 ? 'conectado (las órdenes van por WiFi)' : 'desconectado'],
    ];
    $('sSensores').innerHTML = filas.map(([i, n, ok, d]) => `<div class="item"><span class="icono-item ${ok == null ? 'gris' : ok ? 'ok' : 'mal'}">${ic(i)}</span>
      <div class="n"><b>${esc(n)}</b><small>${esc(d)}</small></div></div>`).join('');
  }
  function pintarEnlace() {
    const m = RD.motores, e = m && m.enlace;
    if (!e || !m.conectada) {
      $('sEnlaceNum').innerHTML = ['Mediana', 'p95', 'Máximo', 'Pérdida'].map(n => `<div><small>${n}</small><b>—</b></div>`).join('');
      $('sEnlace').innerHTML = `<dt>Estado</dt><dd style="color:var(--mal)">${esc(m ? m.error || 'sin conexión' : 'sin servicio de motores')}</dd>`;
      $('sCalidad').style.width = '0'; $('sCalidadTxt').textContent = 'Sin comunicación'; return;
    }
    const ms = v => v == null ? '—' : `${Math.round(v)}<small> ms</small>`;
    $('sEnlaceNum').innerHTML = `<div><small>Mediana</small><b>${ms(e.p50_ms)}</b></div><div><small>p95</small><b>${ms(e.p95_ms)}</b></div>
      <div><small>Máximo</small><b>${ms(e.max_ms)}</b></div><div><small>Pérdida</small><b>${e.perdida_pct ?? '—'}<small> %</small></b></div>`;
    $('sEnlace').innerHTML = `
      <dt>Estado</dt><dd style="color:var(--${{ok: 'ok', lento: 'aviso', caido: 'mal'}[e.estado] || 'texto'})"><b>${{ok: 'Comunicación estable', lento: `Comunicación inestable · velocidad máx. ${e.vel_max} %`, caido: 'Sin comunicación · no se deja mover'}[e.estado] || e.estado}</b></dd>
      <dt>Conexión</dt><dd>${m.transporte === 'cable' ? 'cable USB aislado (ADuM3160)' : 'WiFi'}</dd>
      <dt>Dónde</dt><dd>${esc(m.puerto)}</dd>
      <dt>Firmware</dt><dd>v${esc(String(e.firmware).replace(/^v/, ''))}${e.mide_cada_orden ? '' : ' (mide con un STATUS a la vez)'}</dd>
      <dt>Órdenes firmadas</dt><dd>${m.transporte === 'cable' ? 'no hace falta (cable)' : e.firma ? 'sí (HMAC-SHA256)' : 'no'}${e.firmas_malas ? ` · ${e.firmas_malas} con firma mala` : ''}</dd>
      ${e.rssi_dbm != null ? `<dt>Señal de la ESP32</dt><dd>${e.rssi_dbm} dBm · canal ${e.canal}</dd>` : ''}
      <dt>Mayor corte</dt><dd>${e.mayor_corte_ms ? Math.round(e.mayor_corte_ms) + ' ms' : '—'}</dd>
      ${m.transporte === 'cable' ? '' : `<dt>Reconexiones WiFi</dt><dd>${e.reconexiones ?? 0}</dd>`}
      <dt>Paradas por seguridad</dt><dd>${e.paradas_watchdog ?? 0}</dd>
      <dt>Ventana</dt><dd>últimos ${e.ventana_s} s · ${e.respuestas ?? 0} respuestas</dd>`;
    const p95 = e.p95_ms ?? 0, perdida = e.perdida_pct ?? 0;
    const q = e.estado === 'caido' ? 5 : Math.max(5, Math.min(100, 100 - p95 / 3 - perdida * 4));
    $('sCalidad').style.width = q + '%';
    $('sCalidad').className = q >= 70 ? 'ok' : q >= 40 ? 'aviso' : 'mal';
    $('sCalidadTxt').textContent = q >= 85 ? 'Excelente' : q >= 70 ? 'Buena' : q >= 40 ? 'Regular' : 'Mala';
  }
  async function cargarWifi() {
    $('sWifi').innerHTML = '<div class="vacio-txt">Buscando…</div>';
    const r = await pedir('/sistema/wifi');
    if (!r || !r.redes) { $('sWifi').innerHTML = `<div class="vacio-txt">${esc(r.error || 'Sin datos.')}</div>`; return; }
    $('sWifi').innerHTML = r.redes.length ? r.redes.slice(0, 12).map(w => `<div class="item">${senal(w.senal_pct)}
      <div class="n"><b>${esc(w.ssid)}</b><small>${esc(w.bandas.join(' · ') || '')} · ${esc(w.seguridad)}${w.guardada ? ' · guardada' : ''}</small></div>
      ${w.activa ? `<span class="etiqueta ok">${ic('check')} conectada</span>` : ''}${w.seguridad !== 'abierta' ? ic('candado') : ''}</div>`).join('')
      : '<div class="vacio-txt">No se ven redes.</div>';
  }
  $('bRefrescarWifi').addEventListener('click', cargarWifi);
  $('bReiniciarEnlace').addEventListener('click', async () => {
    const r = await pedir('/api/enlace/reiniciar', {});
    avisar(r.ok ? 'Medición del enlace reiniciada.' : r.error, r.ok ? 'ok' : 'mal');
  });
  // Prueba de comunicación con la ESP32: la misma medición de CALIBRAR (solo mide, no mueve) en 15 s,
  // con nota según su veredicto: S = bien (cumple), B = regular (cumple justo), F = mal (no cumple).
  const PRUEBA_S = 15;
  const NOTA = {ok: ['S', 'Bien'], aviso: ['B', 'Regular'], mal: ['F', 'Mal']};
  let probando = false, relojPrueba = null;
  function pintarNota(r) {
    const n = r && NOTA[r.nivel];
    $('sNota').textContent = n ? n[0] : '—';
    $('sNota').className = 'nota-enlace ' + (n ? r.nivel : '');
    $('sNotaTxt').textContent = n ? `${n[0]} · ${n[1]}` : 'Sin probar';
    const d = (r && r.detalle) || {};
    $('sNotaFecha').textContent = n ? `Última prueba: ${r.fecha}` + (d.p95_ms != null ? ` · p95 ${Math.round(d.p95_ms)} ms · máx ${Math.round(d.max_ms ?? 0)} ms · pérdida ${d.perdida_pct ?? 0} %` : '')
      : `Mide ${PRUEBA_S} s la ida y vuelta de las órdenes (no mueve los motores).`;
    guia('sNotaGuia', n ? r.nivel : '', n ? r.texto : '');
  }
  function botonPrueba(texto, ocupado) {
    $('bProbarEnlace').disabled = ocupado; $('bProbarEnlace').querySelector('span').textContent = texto;
    $('sProgEnl').classList.toggle('on', ocupado);
    if (!ocupado) $('sProgEnlI').style.width = '0';
  }
  async function revisarPrueba() {
    const p = await pedir('/api/calibracion/enlace');
    if (!p || p.error) { if (probando) { probando = false; botonPrueba('Probar comunicación', false); guia('sNotaGuia', 'mal', (p && p.error) || 'Sin respuesta del servidor web.'); } return; }
    if (p.midiendo) {
      probando = true;
      $('sProgEnl').classList.add('on');
      $('sProgEnlI').style.width = Math.min(100, p.transcurrido_s / p.segundos * 100) + '%';
      botonPrueba(`Probando… ${Math.max(0, Math.ceil(p.segundos - p.transcurrido_s))} s`, true);
      $('sNota').textContent = '…'; $('sNota').className = 'nota-enlace';
      return;
    }
    const terminaba = probando;
    probando = false; botonPrueba('Probar comunicación', false);
    pintarNota(p.resultado);
    if (terminaba && p.resultado && NOTA[p.resultado.nivel])
      avisar(`Comunicación con la ESP32: ${NOTA[p.resultado.nivel][0]} (${NOTA[p.resultado.nivel][1].toLowerCase()}).`, p.resultado.nivel);
  }
  $('bProbarEnlace').addEventListener('click', async () => {
    const r = await pedir('/api/calibracion/enlace', {segundos: PRUEBA_S});
    if (!r.ok && !/midiendo/i.test(r.error || '')) { guia('sNotaGuia', 'mal', r.error || 'No se pudo empezar la prueba.'); return; }
    guia('sNotaGuia', '', '');
    probando = true; botonPrueba(`Probando… ${PRUEBA_S} s`, true);
    revisarPrueba();
  });
  RD.on('motores', () => { if (RD.pagina === 'salud') { pintarEnlace(); pintarSensores(); } });
  let reloj = null;
  registrar('salud', {
    entrar() {
      fijarHash('#salud'); cargar(); cargarWifi(); pintarEnlace(); clearInterval(reloj); reloj = setInterval(cargar, 3000);
      revisarPrueba(); clearInterval(relojPrueba); relojPrueba = setInterval(() => { if (probando) revisarPrueba(); }, 1000);
    },
    salir() { clearInterval(reloj); clearInterval(relojPrueba); },
  });
})();

// Ajustes: nombre del robot y color de acento (para todos), tema y velocidad (este navegador), clave.
'use strict';
(function () {
  const ACENTOS = ['#7c3aed', '#4f46e5', '#2563eb', '#0891b2', '#059669', '#ea580c', '#db2777', '#475569'];
  function pintarTema() {
    const t = localStorage.getItem('rd_tema') || 'auto';
    $$('#aTema [data-tema]').forEach(b => b.classList.toggle('on', b.dataset.tema === t));
  }
  function aplicarTema(t) {
    try { localStorage.setItem('rd_tema', t); } catch (e) {}
    const oscuro = t === 'oscuro' || (t === 'auto' && matchMedia('(prefers-color-scheme: dark)').matches);
    document.documentElement.setAttribute('data-tema', oscuro ? 'oscuro' : 'claro');
    pintarTema();
  }
  function pintarAcentos(actual) {
    $('aAcentos').innerHTML = ACENTOS.map(c => `<button data-c="${c}" style="background:${c}" title="${c}" class="${c === actual ? 'on' : ''}"></button>`).join('') +
      `<input type="color" id="aColor" value="${actual}" title="Otro color">`;
    $$('#aAcentos [data-c]').forEach(b => b.addEventListener('click', () => guardarAcento(b.dataset.c)));
    $('aColor').addEventListener('change', e => guardarAcento(e.target.value));
  }
  async function guardarAcento(c) {
    aplicarAcento(c);
    const r = await pedir('/sistema/ajustes', {acento: c});
    if (r.ok) { pintarAcentos(r.ajustes.acento); avisar('Color guardado.', 'ok'); } else avisar(r.error, 'mal');
  }
  $$('#aTema [data-tema]').forEach(b => b.addEventListener('click', () => aplicarTema(b.dataset.tema)));
  $$('#aPerfil [data-vel]').forEach(b => b.addEventListener('click', () => {
    Manejo.ponerVel(+b.dataset.vel);
    $$('#aPerfil [data-vel]').forEach(x => x.classList.toggle('on', x === b));
  }));
  $('bNombre').addEventListener('click', async () => {
    const r = await pedir('/sistema/ajustes', {nombre: $('aNombre').value});
    if (r.ok) { $('nombreRobot').textContent = r.ajustes.nombre; avisar('Nombre guardado.', 'ok'); } else avisar(r.error, 'mal');
  });
  $('fClave').addEventListener('submit', async e => {
    e.preventDefault();
    if ($('cNueva').value !== $('cNueva2').value) { guia('respClave', 'mal', 'La clave nueva y la repetida no coinciden.'); return; }
    const r = await pedir('/sistema/clave', {actual: $('cActual').value, nueva: $('cNueva').value});
    guia('respClave', r.ok ? 'ok' : 'mal', r.ok ? 'Clave cambiada. Los navegadores que ya entraron siguen hasta cerrar sesión.' : r.error);
    if (r.ok) $('fClave').reset();
  });
  // ---------------------------------------------------------------- red WiFi del robot
  let wifiSel = null, wifiReloj = null;
  function pintarWifi(r) {
    const act = (r.redes || []).find(x => x.activa);
    $('wifiActual').textContent = act ? `Conectado a «${act.ssid}» · señal ${act.senal_pct} %` : 'Sin red WiFi.';
    const caja = $('wifiLista'); caja.textContent = '';
    for (const x of r.redes || []) {
      const b = document.createElement('button'), n = document.createElement('b'), d = document.createElement('small');
      b.type = 'button'; n.textContent = x.ssid;
      d.textContent = [x.activa ? 'conectada' : x.guardada ? 'guardada' : x.seguridad === 'abierta' ? 'abierta' : x.empresa ? 'con usuario' : 'con clave',
        x.bandas.join(' y '), x.senal_pct + ' %'].filter(Boolean).join(' · ');
      b.append(n, d); b.disabled = x.activa;
      b.addEventListener('click', () => { $$('#wifiLista button').forEach(y => y.classList.toggle('on', y === b)); elegirWifi(x); });
      caja.append(b);
    }
  }
  function elegirWifi(x) {
    wifiSel = x; guia('respWifi', '', '');
    $('fWifi').hidden = false; $('wifiSsid').value = x ? x.ssid : ''; $('wifiSsid').readOnly = !!x; $('wifiClave').value = '';
    $('wifiConClave').hidden = !!x && x.seguridad === 'abierta';
    $('wifiClave').placeholder = x && x.guardada ? 'Ya guardada: déjala vacía para usarla' : x ? '' : 'Vacía si la red es abierta';
    (x ? $('wifiClave') : $('wifiSsid')).focus();
  }
  async function buscarWifi() {
    $('bWifiBuscar').disabled = true; $('wifiActual').textContent = 'Buscando redes…';
    const r = await pedir('/sistema/wifi/buscar');
    $('bWifiBuscar').disabled = false;
    if (r.ok) pintarWifi(r); else { $('wifiActual').textContent = '—'; guia('respWifi', 'mal', r.error || 'No pude buscar redes.'); }
  }
  function vigilarWifi(ssid) {
    clearInterval(wifiReloj); const t0 = Date.now();
    wifiReloj = setInterval(async () => {
      const e = await pedir('/sistema/wifi/estado');
      if (e.ok && e.fase !== 'conectando' && e.ssid === ssid) {
        clearInterval(wifiReloj); guia('respWifi', e.fase === 'ok' ? 'ok' : 'mal', e.texto); buscarWifi();
      } else if (Date.now() - t0 > 180000) clearInterval(wifiReloj);
    }, 2000);
  }
  $('bWifiBuscar').addEventListener('click', buscarWifi);
  $('bWifiOtra').addEventListener('click', () => { $$('#wifiLista button').forEach(y => y.classList.remove('on')); elegirWifi(null); });
  $('bWifiCancelar').addEventListener('click', () => { $('fWifi').hidden = true; });
  $('fWifi').addEventListener('submit', async e => {
    e.preventDefault();
    const ssid = $('wifiSsid').value, clave = $('wifiClave').value;
    if (!await confirmar({titulo: `Unir el robot a «${ssid}»`, si: 'Conectar',
      texto: 'El robot frena y esta página se desconecta un momento. Si la red no conecta, el robot vuelve a la de ahora.'})) return;
    const r = await pedir('/sistema/wifi/conectar', {ssid, clave, oculta: !wifiSel});
    if (!r.ok) { guia('respWifi', 'mal', r.error || 'No pude empezar.'); return; }
    $('fWifi').hidden = true; $('wifiClave').value = '';
    guia('respWifi', 'aviso', `Conectando a «${ssid}»… Si esta página no vuelve en un minuto, une este equipo a «${ssid}» y abre http://robotic.local:6080`);
    vigilarWifi(ssid);
  });
  registrar('ajustes', {
    entrar() {
      pedir('/sistema/wifi').then(r => r.redes && pintarWifi(r));
      fijarHash('#ajustes'); pintarTema();
      const a = RD.estado || {nombre: $('nombreRobot').textContent, acento: '#7c3aed'};
      $('aNombre').value = a.nombre; pintarAcentos(a.acento);
      $$('#aPerfil [data-vel]').forEach(x => x.classList.toggle('on', +x.dataset.vel === Manejo.vel));
    },
  });
})();

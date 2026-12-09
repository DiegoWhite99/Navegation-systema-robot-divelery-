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
  registrar('ajustes', {
    entrar() {
      fijarHash('#ajustes'); pintarTema();
      const a = RD.estado || {nombre: $('nombreRobot').textContent, acento: '#7c3aed'};
      $('aNombre').value = a.nombre; pintarAcentos(a.acento);
      $$('#aPerfil [data-vel]').forEach(x => x.classList.toggle('on', +x.dataset.vel === Manejo.vel));
    },
  });
})();

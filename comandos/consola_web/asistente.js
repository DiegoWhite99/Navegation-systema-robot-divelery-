// Asistente: Cosmos (servicio cosmos-vision en la Orin) mira la cámara y responde. Solo informa.
// Estado: GET /sistema/asistente · encender/apagar: POST /sistema/asistente/{encender,apagar}
// Pregunta: POST /sistema/asistente/preguntar {pregunta, historial} → texto que llega por trozos.
'use strict';
(function () {
  const FASES = {listo: ['ok', 'listo'], encendiendo: ['aviso', 'encendiendo…'], apagando: ['aviso', 'apagando…'], apagado: ['', 'apagado']};
  let reloj = null, est = null, ocupado = false, historial = [];

  function pintar(e) {
    est = e;
    const [clase, texto] = FASES[e.fase] || ['', e.fase];
    $('asFase').className = 'etiqueta ' + clase; $('asFase').textContent = texto;
    $('asTexto').textContent = e.error ? e.error
      : e.fase === 'listo' ? 'Listo: pregúntale qué ve la cámara.'
      : e.fase === 'encendiendo' ? 'Cargando el modelo en la GPU (unos 30 s)…'
      : e.mapeando ? 'Hay un mapeo en curso: Cosmos se enciende al terminarlo (necesita la memoria).'
      : 'Apagado. Enciéndelo para preguntarle.';
    $('asTexto').style.color = e.error ? 'var(--mal)' : '';
    const poca = e.ram_libre_gb < e.ram_min_gb && e.fase === 'apagado';
    $('asRam').innerHTML = `${e.ram_libre_gb} GB` + (poca ? ` <span style="color:var(--aviso)">(necesita ~${e.ram_min_gb} GB)</span>` : '');
    $('asCam').textContent = e.camara ? 'encendida' : 'apagada (Cosmos respondería sin ver)';
    $('asCam').style.color = e.camara ? 'var(--ok)' : 'var(--aviso)';
    $('asApaga').textContent = e.apaga_en_s != null ? `en ${Math.ceil(e.apaga_en_s / 60)} min sin preguntas` : '—';
    const b = $('bAsEncender'), encendido = e.fase === 'listo' || e.fase === 'encendiendo';
    b.querySelector('span').textContent = encendido ? 'Apagar Cosmos' : 'Encender Cosmos';
    b.querySelector('use').setAttribute('href', encendido ? '#i-cuadrado' : '#i-play');
    b.className = 'btn ' + (encendido ? '' : 'primario');
    b.disabled = e.fase === 'apagando' || e.fase === 'encendiendo';
    const puede = e.fase === 'listo' && !ocupado;
    $('bAsEnviar').disabled = !puede;
    $$('#asRapidas [data-p]').forEach(x => { x.disabled = !puede; });
    $('asPregunta').placeholder = e.fase === 'listo' ? 'Escribe tu pregunta…' : 'Enciende Cosmos para preguntar…';
    video(e.camara);
  }
  async function cargar() {
    if (RD.pagina !== 'asistente' || document.hidden) return;
    const e = await pedir('/sistema/asistente');
    if (e && e.fase) pintar(e);
  }
  function video(viva) {
    const v = $('asVideo');
    if (viva && v.hidden) { v.src = '/api/camara.mjpg?t=' + Date.now(); v.hidden = false; }
    if (!viva && !v.hidden) { v.src = ''; v.hidden = true; }
    $('asSinCam').hidden = !!viva;
  }

  function mensaje(clase, texto, quien) {
    const caja = $('asMensajes');
    caja.querySelector('.vacio-txt')?.remove();
    const d = document.createElement('div');
    d.className = 'as-msg ' + clase;
    if (quien) { const s = document.createElement('small'); s.textContent = quien; d.appendChild(s); }
    const t = document.createElement('span'); t.textContent = texto; d.appendChild(t);
    caja.appendChild(d); caja.scrollTop = caja.scrollHeight;
    return t;
  }
  async function preguntar(p) {
    p = (p || '').trim();
    if (!p || ocupado) return;
    if (!est || est.fase !== 'listo') { mensaje('sistema', 'Cosmos no está listo: enciéndelo y espera a que diga «listo».'); return; }
    ocupado = true; pintar(est);
    mensaje('yo', p);
    const t = mensaje('bot', '…', 'Cosmos');
    let respuesta = '';
    try {
      const r = await fetch('/sistema/asistente/preguntar', {method: 'POST', cache: 'no-store',
        headers: {'Content-Type': 'application/json'}, body: JSON.stringify({pregunta: p, historial})});
      if (r.status === 401) { location.href = '/'; return; }
      if ((r.headers.get('Content-Type') || '').includes('json')) {
        const j = await r.json(); respuesta = ''; t.textContent = j.error || 'No hubo respuesta.';
      } else {
        const lector = r.body.getReader(), dec = new TextDecoder();
        for (;;) {
          const {value, done} = await lector.read();
          if (done) break;
          respuesta += dec.decode(value, {stream: true});
          t.textContent = respuesta; $('asMensajes').scrollTop = $('asMensajes').scrollHeight;
        }
        if (!respuesta.trim()) t.textContent = 'No hubo respuesta.';
      }
    } catch (e) {
      t.textContent = 'Se cortó la conexión con el robot.';
    }
    if (respuesta.trim() && !respuesta.startsWith('[')) {
      historial = historial.concat([{role: 'user', content: p}, {role: 'assistant', content: respuesta}]).slice(-8);
    }
    ocupado = false; cargar();
  }

  $('fAsistente').addEventListener('submit', e => {
    e.preventDefault(); const p = $('asPregunta').value; $('asPregunta').value = ''; preguntar(p);
  });
  $$('#asRapidas [data-p]').forEach(b => b.addEventListener('click', () => preguntar(b.dataset.p)));
  $('bAsLimpiar').addEventListener('click', () => {
    historial = [];
    $('asMensajes').innerHTML = '<div class="vacio-txt">Pregúntale qué ve. Por ejemplo: «¿Está libre el paso al frente?»</div>';
  });
  $('bAsEncender').addEventListener('click', async () => {
    const encendido = est && (est.fase === 'listo' || est.fase === 'encendiendo');
    $('bAsEncender').disabled = true;
    const r = await pedir('/sistema/asistente/' + (encendido ? 'apagar' : 'encender'), {});
    avisar(r.ok ? r.texto : r.error, r.ok ? 'ok' : 'mal');
    if (r.estado) pintar(r.estado); else cargar();
  });
  $('bAsCam').addEventListener('click', () => { enviar('/api/camara/encender'); avisar('Encendiendo la cámara… (unos segundos)'); });

  registrar('asistente', {
    entrar() { fijarHash('#asistente'); cargar(); clearInterval(reloj); reloj = setInterval(cargar, 2000); },
    salir() { clearInterval(reloj); reloj = null; video(false); $('asSinCam').hidden = false; },
  });
})();

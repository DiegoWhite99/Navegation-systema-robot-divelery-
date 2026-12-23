// Cosmos (servicio cosmos-vision, en la Orin y sin internet): chat para darle órdenes y preguntarle qué ve.
// Chat: GET /sistema/cosmos/chat · POST /sistema/cosmos/{enviar,cortar} (comandos/cosmos_piloto.py).
// Moverse exige el permiso del botón «Darle el control» (Mision, en recorrer.js); preguntar, no.
'use strict';
const CosmosVolante = {
  tiene: () => !!(Mision.est && Mision.est.permitido), mio: () => Mision.mio, cargar: () => Mision.cargar(),
  async alternar() {
    if (this.tiene()) { const r = await Mision.detener(); avisar(r.ok ? 'Cosmos soltó el control.' : (r.error || 'No se pudo.'), r.ok ? 'ok' : 'mal'); return; }
    if (!await confirmar({titulo: '¿Le das el control a Cosmos?', si: 'Darle el control',
      texto: 'Cuando le escribas una orden («haz el recorrido ida y vuelta»), el robot REAL se moverá solo. Debe estar en el piso, dentro del mapa escogido. ' +
        'La cámara no ve escaleras hacia abajo ni vidrios: tápalos y acompáñalo. Espacio, STOP, escribir «para» o cerrar esta página lo detienen.'})) return;
    const r = await Mision.tomar('tomar');
    if (r.ok) { enviar('/api/camara/encender'); pedir('/sistema/asistente/encender', {}); }
    avisar(r.ok ? 'Cosmos tiene el control. Escríbele qué hacer.' : (r.error || 'No se pudo.'), r.ok ? 'ok' : 'mal');
  },
};
(function () {
  const FASES = {listo: ['ok', 'listo'], encendiendo: ['aviso', 'encendiendo…'], apagando: ['aviso', 'apagando…'], apagado: ['', 'apagado']};
  let reloj = null, est = null, ultimoN = 0, pidiendo = false, mapa = '';

  function pintar(e) {
    est = e;
    const [clase, texto] = FASES[e.fase] || ['', e.fase];
    $('asFase').className = 'etiqueta ' + clase; $('asFase').textContent = texto;
    $('asTexto').textContent = e.error ? e.error : e.mapeando ? 'Hay un mapa en curso: Cosmos se enciende al terminarlo (necesita la memoria).'
      : e.fase === 'apagado' ? 'Se enciende solo cuando le escribes (unos 45 s).' : e.fase === 'encendiendo' ? 'Cargando el modelo en la GPU…' : 'Listo: escríbele.';
    $('asTexto').style.color = e.error ? 'var(--mal)' : '';
    $('asRam').textContent = `${e.ram_libre_gb} GB`;
    const b = $('bAsEncender'), encendido = e.fase === 'listo' || e.fase === 'encendiendo';
    b.querySelector('span').textContent = encendido ? 'Apagar Cosmos' : 'Encender Cosmos';
    b.disabled = e.fase === 'apagando' || e.fase === 'encendiendo';
    video(e.camara);
  }
  function pintarControl() {
    const tiene = CosmosVolante.tiene(), b = $('bCosmos'), m = Mision.est || {};
    etiqueta('clEstado', tiene ? 'ok' : '', tiene ? 'tiene el control' : 'solo responde');
    b.querySelector('span').textContent = tiene ? 'Quitarle el control' : 'Darle el control a Cosmos';
    b.querySelector('use').setAttribute('href', tiene ? '#i-cuadrado' : '#i-play');
    b.className = 'btn ' + (tiene ? 'peligro' : 'primario');
    $('clTexto').textContent = Mision.resumen(m) || (tiene ? 'Escríbele qué hacer: usa los lugares y rutas del mapa.' : 'Puedes preguntarle. Para que el robot se mueva, dale el control.');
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
  async function cargarMapas() {
    const r = await pedir('/api/mapas'), s = $('asMapa');
    if (!Array.isArray(r)) return;
    const c = await pedir('/sistema/cosmos/chat');
    s.innerHTML = r.filter(m => m.tipo === '3d').map(m => `<option value="${esc(m.base)}">${esc(m.nombre)}</option>`).join('');
    if (c.mapa && !mapa) mapa = c.mapa;
    if (mapa) s.value = mapa;
    mapa = s.value;
  }

  // el mismo chat en Asistente y en el Simulador
  const RAPIDAS = ['¿Qué ves?', '¿Dónde estás?', 'Haz el recorrido del mapa ida y vuelta', 'Vuelve al inicio', 'Para'];
  async function escribir(texto) {
    const r = await pedir('/sistema/cosmos/enviar', {texto, mapa: (RD.pagina === 'simulador' && window.mapaSimulador && mapaSimulador()) || mapa || null});
    if (!r.ok) avisar(r.error || 'No se pudo enviar.', 'mal');
    leer(); return !!r.ok;
  }
  $$('[data-chat-cosmos]').forEach(caja => {
    caja.innerHTML = '<div class="cl-msgs" aria-live="polite"><div class="as-msg sistema">Escríbele qué hacer. Por ejemplo: «haz el recorrido del mapa ida y vuelta 3 veces».</div></div>' +
      `<div class="as-rapidas">${RAPIDAS.map(t => `<button class="btn chico" type="button">${t}</button>`).join('')}</div>` +
      '<form class="cl-form"><input class="campo" maxlength="500" placeholder="Dile a Cosmos qué hacer…" autocomplete="off" aria-label="Instrucción para Cosmos"><button class="btn primario" type="submit">Enviar</button></form>';
    caja.querySelectorAll('.as-rapidas button').forEach(b => b.addEventListener('click', () => escribir(b.textContent)));
    caja.querySelector('form').addEventListener('submit', async e => {
      e.preventDefault();
      const i = caja.querySelector('input'), texto = i.value.trim();
      if (!texto) return;
      i.value = ''; if (!await escribir(texto)) i.value = texto;
    });
  });
  const visto = () => !document.hidden && (RD.pagina === 'asistente' || (RD.pagina === 'simulador' && RD.simReal));
  async function leer() {
    if (!visto() || pidiendo) return;
    pidiendo = true;
    const r = await pedir('/sistema/cosmos/chat'); pidiendo = false;
    if (!r.ok) return;
    const ms = r.mensajes, fin = ms.length ? ms[ms.length - 1].n : 0;
    if (fin < ultimoN) ultimoN = 0;
    $$('[data-chat-cosmos]').forEach(caja => {
      const l = caja.querySelector('.cl-msgs'); l.querySelector('.cl-piensa')?.remove();
      for (const m of ms) if (m.n > ultimoN) {
        const d = document.createElement('div'); d.className = 'as-msg ' + ({yo: 'yo', cosmos: 'bot'}[m.de] || m.de); d.textContent = m.texto; l.append(d);
      }
      if (r.ocupado) { const d = document.createElement('div'); d.className = 'as-msg accion cl-piensa'; d.textContent = r.que; l.append(d); }
      if (fin > ultimoN || r.ocupado) l.scrollTop = l.scrollHeight;
    });
    ultimoN = fin;
  }
  setInterval(leer, 1000);
  $('bCosmos').addEventListener('click', () => CosmosVolante.alternar());
  $('asMapa').addEventListener('change', e => { mapa = e.target.value; });
  $('bAsEncender').addEventListener('click', async () => {
    const encendido = est && (est.fase === 'listo' || est.fase === 'encendiendo');
    $('bAsEncender').disabled = true;
    const r = await pedir('/sistema/asistente/' + (encendido ? 'apagar' : 'encender'), {});
    avisar(r.ok ? r.texto : r.error, r.ok ? 'ok' : 'mal');
    if (r.estado) pintar(r.estado); else cargar();
  });
  $('bAsCam').addEventListener('click', () => { enviar('/api/camara/encender'); avisar('Encendiendo la cámara… (unos segundos)'); });
  RD.on('mision', () => { pintarControl(); });
  RD.on('parar', () => { enviar('/sistema/cosmos/cortar'); });
  registrar('asistente', {
    entrar() { fijarHash('#asistente'); cargar(); cargarMapas(); Mision.cargar(); leer(); clearInterval(reloj); reloj = setInterval(cargar, 2000); },
    salir() { clearInterval(reloj); reloj = null; video(false); $('asSinCam').hidden = false; },
  });
})();

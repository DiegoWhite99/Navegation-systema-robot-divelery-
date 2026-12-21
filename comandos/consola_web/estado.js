// Estado de un vistazo, en todas las páginas: ¿la cámara está conectada?, ¿llega video?, ¿se está mapeando?
// La línea de carga se mueve mientras algo arranca o guarda, con los segundos que lleva, para que nunca
// quede la duda de si el robot está haciendo algo o se colgó.
// Datos: RD.consola (/api/consola, lo pide nucleo.js cada 0.7 s) y /api/camara (aquí, cada 1 s):
//   camara_conectada = la cámara aparece en el USB · camara = su driver corre · viva = hay imagen de < 3 s.
'use strict';
const Estado = {
  cam: null,             // última respuesta de /api/camara
  tPedida: 0,            // cuándo se pidió encender la cámara desde esta página
  desde: {},             // clave de cada estado → cuándo empezó (para contar los segundos)
  ESPERA_VIDEO_S: 30,    // la cámara tarda ~6–10 s en dar imagen; pasado esto, algo anda mal
};
RD.on('camPedida', () => { Estado.tPedida = Date.now(); pintarEstado(); });

(function () {
  // Segundos que lleva el estado `clave` (empieza a contar la primera vez que se ve).
  function seg(grupo, clave) {
    const d = Estado.desde[grupo];
    if (!d || d.clave !== clave) Estado.desde[grupo] = {clave, t: Date.now()};
    return Math.round((Date.now() - Estado.desde[grupo].t) / 1000);
  }
  function ind(id, nivel, texto, extra = '', titulo = '') {
    const el = $(id);
    el.className = 'ind ' + (nivel || '') + (extra ? ' ' + extra : '');
    el.querySelector('.punto').className = 'punto ' + (nivel || '');
    el.querySelector('small').textContent = texto;
    if (titulo) el.title = titulo;
  }

  window.pintarEstado = function () {
    const c = RD.consola, k = Estado.cam;
    const enchufada = c ? c.camara_conectada : null;
    const encendida = !!(c && c.camara);
    const viva = !!(k && k.viva);
    const pedida = !!(k && k.pedida) || Date.now() - Estado.tPedida < 20000;
    const prepara3d = !!(c && c.preparando && c.tipo !== '2d');
    const cargas = [];   // lo que está en curso, de más a menos importante

    // ---- cámara: ¿enchufada? ¿encendida?
    if (!c) ind('indCam', '', 'sin datos', '', 'No hay respuesta del robot (servicio de motores o de mapeo).');
    else if (enchufada === false) ind('indCam', 'mal', 'desconectada', '', 'La cámara no aparece en el USB: revisa el cable y el conector de la Orin.');
    else if (encendida || viva) ind('indCam', 'ok', 'conectada · encendida', '', 'La cámara está enchufada y su programa corre.');
    else if (pedida || prepara3d) ind('indCam', 'aviso', 'conectada · encendiendo…', 'late', 'Se pidió encender la cámara.');
    else ind('indCam', 'ok', 'conectada · apagada', '', 'La cámara está enchufada. Se enciende al mapear en 3D o con el botón de la cámara.');

    // ---- video: ¿llegan imágenes nuevas?
    const esperando = !viva && (encendida || pedida || prepara3d) && enchufada !== false;
    if (viva) ind('indVideo', 'ok', 'tomando video', 'late grabando', 'Llegan imágenes nuevas de la cámara.');
    else if (esperando) {
      const s = seg('video', 'espera');
      if (s < Estado.ESPERA_VIDEO_S) {
        ind('indVideo', 'aviso', `esperando imagen · ${s} s`, 'late', 'La cámara está arrancando; tarda unos segundos en dar la primera imagen.');
        cargas.push(`Encendiendo la cámara… ${s} s`);
      } else ind('indVideo', 'mal', 'sin imagen', '',
        'La cámara está encendida pero no manda imágenes. Prueba desenchufarla y volver a enchufarla, o reiniciar el mapeo.');
    } else if (enchufada === false) ind('indVideo', 'mal', 'sin cámara', '', 'No hay video porque la cámara no está conectada.');
    else ind('indVideo', '', 'apagado', '', 'La cámara está apagada: no se toma video.');
    if (!esperando) delete Estado.desde.video;

    // ---- mapeo
    if (!c) ind('indMapeo', '', 'sin datos');
    else if (!c.panel) ind('indMapeo', 'mal', 'sin servicio', '', 'No hay quien mapee: el servicio robot-mapeo está apagado y el panel cerrado.');
    else if (c.guardando) {
      const s = seg('mapeo', 'guardando');
      ind('indMapeo', 'aviso', `guardando · ${s} s`, 'late', 'Guardando el mapa: no apagues el robot.');
      cargas.unshift(`Guardando el mapa… ${s} s`);
    } else if (c.preparando) {
      const s = seg('mapeo', 'preparando');
      const que = c.sensores === 'camara+lidar' ? 'cámara + LIDAR' : (c.tipo || '').toUpperCase();
      ind('indMapeo', 'aviso', `preparando ${que} · ${s} s`.replace('  ', ' '), 'late', 'Encendiendo los sensores y el programa de mapeo.');
      cargas.unshift(`Preparando el mapeo ${que}… ${s} s`.replace('  ', ' '));
    } else if (c.mapeando) {
      const que = c.sensores === 'camara+lidar' ? 'cámara + LIDAR' : (c.tipo || '').toUpperCase();
      const dato = c.tipo === '2d' ? (c.area_m2 != null ? ` · ${c.area_m2} m²` : '') : (c.nodos != null ? ` · ${c.nodos} nodos` : '');
      ind('indMapeo', 'ok', `activo ${que}${dato}`.replace('  ', ' '), 'late grabando', `Mapeando «${c.zona || ''}».`);
      if (c.tipo !== '2d' && !c.nodos) cargas.push('Esperando los primeros datos del mapa… mueve el robot despacio');
    } else if (c.ubicando) {
      // ubicándose en un mapa guardado (vision/ubicacion.py): RTAB-Map y la red de lugares
      const u = c.ubicacion, nivel = { ubicado: 'ok', dudoso: 'aviso', buscando: 'aviso', perdido: 'mal' };
      const fuente = { rtabmap: 'RTAB-Map', red: 'red', odometria: 'odometría' };
      if (!u) {
        const s = seg('mapeo', 'ubicando');
        ind('indMapeo', 'aviso', `ubicándome · ${s} s`, 'late', 'Encendiendo la cámara y RTAB-Map en modo localización.');
        cargas.unshift(`Preparando la ubicación… ${s} s`);
      } else {
        delete Estado.desde.mapeo;
        const p = u.pose ? ` · x ${u.pose.x.toFixed(1)} y ${u.pose.y.toFixed(1)}` : '';
        ind('indMapeo', nivel[u.estado] || '', `${u.estado}${u.fuente ? ' (' + (fuente[u.fuente] || u.fuente) + ')' : ''}${p}`,
            u.estado === 'ubicado' ? '' : 'late', u.texto || '');
        if (u.estado !== 'ubicado') cargas.push(u.texto || 'Buscando dónde estoy…');
      }
    } else {
      delete Estado.desde.mapeo;
      ind('indMapeo', '', 'apagado', '', 'No se está mapeando. Empieza desde el Cockpit → Mapeo.');
    }

    $('cargaTxt').textContent = cargas[0] || '';
    $('lineaCarga').classList.toggle('on', cargas.length > 0);
  };

  async function leerCamara() {
    const r = await pedir('/api/camara');
    Estado.cam = r && r.ok !== false ? r : null;
    pintarEstado();
  }
  ciclo(leerCamara, 1000, 4000);
  RD.on('consola', () => pintarEstado());
  setInterval(() => { if (!document.hidden) pintarEstado(); }, 1000);   // los segundos avanzan aunque no lleguen datos
})();

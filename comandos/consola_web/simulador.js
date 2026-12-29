// Simulador: un Robot Delivery virtual en 3D (WebGL, sin librerías) que anda sobre un mapa guardado
// (el plano de navegación de un mapa 3D o unido, o la grilla de un mapa 2D) o sobre una casa de
// demostración (por defecto, la casa real: el mapa unido más nuevo; se cambia solo al unir uno nuevo).
// NADIE lo maneja: el entrenamiento (navegacion/entrenar_sim.py, en la Orin, sin el robot) hace que el
// agente de verdad recorra solo el mapa; aquí se ven sus rutas aprendidas, el robot virtual las recorre
// solo a su velocidad segura y, con revisión, «Aplicar al robot» pasa lo aprendido a robot.conf. Antes se manejaba
// con un clic / a un lugar de entrega: planea con A* sobre la grilla inflada por el ancho del robot
// (+ 6 cm, como fronteras.py) y sigue el camino. LIDAR simulado de 180 rayos como el X2.
// NUNCA habla con los motores: todo pasa en el navegador.
'use strict';
(function () {
  // ---------------------------------------------------------------- matemática mínima (mat4 columna mayor)
  const M4 = {
    mul(a, b) {
      const o = new Float32Array(16);
      for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++)
        o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
      return o;
    },
    persp(fov, asp, n, f) {
      const t = 1 / Math.tan(fov / 2), o = new Float32Array(16);
      o[0] = t / asp; o[5] = t; o[10] = (f + n) / (n - f); o[11] = -1; o[14] = 2 * f * n / (n - f);
      return o;
    },
    mirar(e, c, u) {
      let zx = e[0] - c[0], zy = e[1] - c[1], zz = e[2] - c[2], l = Math.hypot(zx, zy, zz) || 1;
      zx /= l; zy /= l; zz /= l;
      let xx = u[1] * zz - u[2] * zy, xy = u[2] * zx - u[0] * zz, xz = u[0] * zy - u[1] * zx;
      l = Math.hypot(xx, xy, xz) || 1; xx /= l; xy /= l; xz /= l;
      const yx = zy * xz - zz * xy, yy = zz * xx - zx * xz, yz = zx * xy - zy * xx;
      return new Float32Array([xx, yx, zx, 0, xy, yy, zy, 0, xz, yz, zz, 0,
        -(xx * e[0] + xy * e[1] + xz * e[2]), -(yx * e[0] + yy * e[1] + yz * e[2]), -(zx * e[0] + zy * e[1] + zz * e[2]), 1]);
    },
    pose(x, y, z, th) {           // giro en z + traslación
      const c = Math.cos(th), s = Math.sin(th);
      return new Float32Array([c, s, 0, 0, -s, c, 0, 0, 0, 0, 1, 0, x, y, z, 1]);
    },
    inv(m) {
      const a = m, o = new Float32Array(16);
      const b00 = a[0] * a[5] - a[1] * a[4], b01 = a[0] * a[6] - a[2] * a[4], b02 = a[0] * a[7] - a[3] * a[4];
      const b03 = a[1] * a[6] - a[2] * a[5], b04 = a[1] * a[7] - a[3] * a[5], b05 = a[2] * a[7] - a[3] * a[6];
      const b06 = a[8] * a[13] - a[9] * a[12], b07 = a[8] * a[14] - a[10] * a[12], b08 = a[8] * a[15] - a[11] * a[12];
      const b09 = a[9] * a[14] - a[10] * a[13], b10 = a[9] * a[15] - a[11] * a[13], b11 = a[10] * a[15] - a[11] * a[14];
      const d = 1 / (b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06);
      o[0] = (a[5] * b11 - a[6] * b10 + a[7] * b09) * d; o[1] = (a[2] * b10 - a[1] * b11 - a[3] * b09) * d;
      o[2] = (a[13] * b05 - a[14] * b04 + a[15] * b03) * d; o[3] = (a[10] * b04 - a[9] * b05 - a[11] * b03) * d;
      o[4] = (a[6] * b08 - a[4] * b11 - a[7] * b07) * d; o[5] = (a[0] * b11 - a[2] * b08 + a[3] * b07) * d;
      o[6] = (a[14] * b02 - a[12] * b05 - a[15] * b01) * d; o[7] = (a[8] * b05 - a[10] * b02 + a[11] * b01) * d;
      o[8] = (a[4] * b10 - a[5] * b08 + a[7] * b06) * d; o[9] = (a[1] * b08 - a[0] * b10 - a[3] * b06) * d;
      o[10] = (a[12] * b04 - a[13] * b02 + a[15] * b00) * d; o[11] = (a[9] * b02 - a[8] * b04 - a[11] * b00) * d;
      o[12] = (a[5] * b07 - a[4] * b09 - a[6] * b06) * d; o[13] = (a[0] * b09 - a[1] * b07 + a[2] * b06) * d;
      o[14] = (a[13] * b01 - a[12] * b03 - a[14] * b00) * d; o[15] = (a[8] * b03 - a[9] * b01 + a[10] * b00) * d;
      return o;
    },
  };
  const ID = M4.pose(0, 0, 0, 0);
  const col = (hex, a = 1) => { const n = parseInt(hex.slice(1), 16); return [(n >> 16 & 255) / 255, (n >> 8 & 255) / 255, (n & 255) / 255, a]; };
  const angNorm = a => Math.atan2(Math.sin(a), Math.cos(a));

  // ---------------------------------------------------------------- geometría (pos3 nor3 col4)
  class Malla {
    constructor() { this.d = []; }
    v(x, y, z, nx, ny, nz, c) { this.d.push(x, y, z, nx, ny, nz, c[0], c[1], c[2], c[3]); }
    quad(p0, p1, p2, p3, n, c) { for (const p of [p0, p1, p2, p0, p2, p3]) this.v(p[0], p[1], p[2], n[0], n[1], n[2], c); }
    // caja centrada en (cx, cy) con base en z0; `arriba` = color de la tapa; sin cara de abajo
    caja(cx, cy, z0, sx, sy, sz, c, arriba = c, abajo = false) {
      const x0 = cx - sx / 2, x1 = cx + sx / 2, y0 = cy - sy / 2, y1 = cy + sy / 2, z1 = z0 + sz;
      this.quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1], [0, 0, 1], arriba);
      this.quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1], [1, 0, 0], c);
      this.quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [-1, 0, 0], c);
      this.quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [0, 1, 0], c);
      this.quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1], [0, -1, 0], c);
      if (abajo) this.quad([x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0], [0, 0, -1], c);
    }
    // cilindro: eje 'z' (base en z0) o 'y' (centrado en cy, largo h)
    cilindro(cx, cy, cz, r, h, eje, c, tapa = c, n = 18) {
      if (this.lados) n = Math.min(n, this.lados);
      const P = (a, t) => eje === 'z' ? [cx + r * Math.cos(a), cy + r * Math.sin(a), cz + t * h]
        : [cx + r * Math.cos(a), cy - h / 2 + t * h, cz + r * Math.sin(a)];
      const N = a => eje === 'z' ? [Math.cos(a), Math.sin(a), 0] : [Math.cos(a), 0, Math.sin(a)];
      const ce = t => eje === 'z' ? [cx, cy, cz + t * h] : [cx, cy - h / 2 + t * h, cz];
      const ne = t => eje === 'z' ? [0, 0, t ? 1 : -1] : [0, t ? 1 : -1, 0];
      for (let i = 0; i < n; i++) {
        const a0 = i / n * 2 * Math.PI, a1 = (i + 1) / n * 2 * Math.PI, n0 = N(a0), n1 = N(a1);
        const p00 = P(a0, 0), p10 = P(a1, 0), p11 = P(a1, 1), p01 = P(a0, 1);
        const lado = eje === 'z' ? [[p00, n0], [p10, n1], [p11, n1], [p00, n0], [p11, n1], [p01, n0]]
          : [[p00, n0], [p11, n1], [p10, n1], [p00, n0], [p01, n0], [p11, n1]];
        for (const [p, nn] of lado) this.v(...p, ...nn, c);
        for (const t of [0, 1]) {
          const cc = ce(t), nn = ne(t), q0 = P(a0, t), q1 = P(a1, t);
          const tri = (t === 1) === (eje === 'z') ? [cc, q0, q1] : [cc, q1, q0];
          for (const p of tri) this.v(...p, ...nn, tapa);
        }
      }
    }
  }

  // ---------------------------------------------------------------- el robot (marco: x adelante, y izquierda, z arriba)
  function mallaRobot(ancho, largo, acento) {
    const m = new Malla(), L = largo, W = ancho;
    if (!gl) m.lados = 10;
    const blanco = col('#f4f2f8'), gris = col('#2b2833'), gris2 = col('#45414f'), negro = col('#121016');
    const ac = col(acento), acOsc = col(acento).map((v, i) => i < 3 ? v * 0.7 : v);
    const rr = 0.085;                                                 // ruedas motrices (hoverboard)
    m.caja(0, 0, 0.045, L * 0.92, W * 0.78, 0.07, gris, gris2, true);  // chasis
    m.caja(0, 0, 0.115, L, W * 0.86, 0.22, blanco, blanco);           // caja de carga
    m.caja(0, 0, 0.17, L + 0.004, W * 0.86 + 0.004, 0.035, ac, ac);    // franja con el color de la consola
    m.caja(-0.005, 0, 0.335, L * 0.97, W * 0.84, 0.03, acOsc, ac);    // tapa
    m.caja(-L * 0.25, 0, 0.365, 0.03, W * 0.3, 0.018, gris2, gris2);  // manija
    m.caja(L / 2 + 0.004, 0, 0.215, 0.012, W * 0.62, 0.105, negro, negro);   // pantalla de la cara
    for (const s of [-1, 1]) {
      m.caja(L / 2 + 0.012, s * W * 0.13, 0.255, 0.006, 0.05, 0.032, col('#5eead4'), col('#5eead4'));   // ojos
      m.caja(L / 2 + 0.004, s * W * 0.37, 0.135, 0.01, 0.045, 0.022, col('#fff7d6'), col('#fff7d6'));  // faros
      m.caja(-L / 2 - 0.004, s * W * 0.37, 0.135, 0.01, 0.045, 0.022, col('#ef4444'), col('#ef4444')); // luces de atrás
      m.cilindro(0, s * (W / 2 - 0.02), rr, rr, 0.05, 'y', negro, gris2, 22);   // ruedas motrices
      m.cilindro(0, s * (W / 2 + 0.006), rr, rr * 0.45, 0.012, 'y', col('#9a95ad'), col('#9a95ad'), 14);   // tapacubos
      m.cilindro(L * 0.36, s * W * 0.28, 0.025, 0.025, 0.03, 'y', negro, gris2, 12);  // ruedas locas
      m.cilindro(-L * 0.36, s * W * 0.28, 0.025, 0.025, 0.03, 'y', negro, gris2, 12);
    }
    m.cilindro(0.02, 0, 0.365, 0.045, 0.035, 'z', gris, gris2, 20);   // LIDAR X2
    m.cilindro(0.02, 0, 0.40, 0.035, 0.012, 'z', negro, col('#ef4444'), 20);
    m.caja(L / 2 - 0.02, 0, 0.365, 0.035, 0.11, 0.03, negro, gris2);  // cámara Astra
    m.cilindro(L / 2 + 0.0, 0.025, 0.38, 0.008, 0.01, 'y', col('#1e3a8a'), col('#1e3a8a'), 10);
    m.cilindro(-L * 0.38, -W * 0.34, 0.365, 0.006, 0.42, 'z', col('#d4d0e0'), col('#d4d0e0'), 8);   // antena
    m.quad([-L * 0.38, -W * 0.34, 0.785], [-L * 0.38 - 0.12, -W * 0.34, 0.75], [-L * 0.38 - 0.12, -W * 0.34, 0.75],
      [-L * 0.38, -W * 0.34, 0.715], [0, 1, 0], col('#f97316'));                                  // banderín
    m.quad([-L * 0.38, -W * 0.34, 0.715], [-L * 0.38 - 0.12, -W * 0.34, 0.75], [-L * 0.38 - 0.12, -W * 0.34, 0.75],
      [-L * 0.38, -W * 0.34, 0.785], [0, -1, 0], col('#f97316'));
    return m;
  }

  // ---------------------------------------------------------------- casa de demostración
  function casaDemo() {
    const res = 0.05, w = 240, h = 180, g = new Uint8Array(w * h);   // 12 × 9 m, todo libre
    const pared = (x0, y0, x1, y1) => {
      for (let y = Math.round(y0 / res); y <= Math.round(y1 / res); y++)
        for (let x = Math.round(x0 / res); x <= Math.round(x1 / res); x++) if (x >= 0 && y >= 0 && x < w && y < h) g[y * w + x] = 1;
    };
    const hueco = (x0, y0, x1, y1) => {
      for (let y = Math.round(y0 / res); y <= Math.round(y1 / res); y++)
        for (let x = Math.round(x0 / res); x <= Math.round(x1 / res); x++) if (x >= 0 && y >= 0 && x < w && y < h) g[y * w + x] = 0;
    };
    pared(0, 0, 11.95, 0.1); pared(0, 8.85, 11.95, 8.95); pared(0, 0, 0.1, 8.95); pared(11.85, 0, 11.95, 8.95);
    pared(5, 0, 5.1, 8.95); hueco(5, 2.2, 5.1, 3.2); hueco(5, 6.2, 5.1, 7.1);          // pasillo central con dos puertas
    pared(0, 4.6, 5.1, 4.7); hueco(2, 4.6, 2.9, 4.7);                                 // cocina / sala
    pared(8.2, 0, 8.3, 5); hueco(8.2, 1.6, 8.3, 2.5);                                 // habitación y baño
    pared(8.2, 4.9, 11.95, 5); hueco(9.6, 4.9, 10.5, 5);
    hueco(11.85, 6.6, 11.95, 7.6);                                                     // puerta de la calle
    pared(0.4, 7.6, 3.2, 8.5); pared(3.9, 5.2, 4.6, 6.3);                              // mesón y nevera
    pared(1.2, 1.2, 3.6, 2.2); pared(0.4, 3.6, 1.0, 4.4);                              // sofá y matera
    pared(9.0, 0.6, 11.2, 2.6); pared(6.0, 7.6, 7.5, 8.4); pared(6.6, 3.8, 7.3, 4.5);  // cama, mueble, caja
    pared(10.4, 5.8, 11.0, 6.3);
    return {ok: true, base: '', nombre: 'Casa de demostración', res, origen: [0, 0], w, h, g,
      lugares: [{nombre: 'Cocina', x: 2.4, y: 6.4}, {nombre: 'Sala', x: 2.6, y: 3.0}, {nombre: 'Habitación', x: 9.8, y: 3.4},
        {nombre: 'Baño', x: 6.6, y: 1.4}, {nombre: 'Puerta', x: 11.3, y: 7.1}],
      inicio: [6.5, 5.6, 0], robot: null, demo: true};
  }

  // ---------------------------------------------------------------- estado
  let gl = null, prog = null, loc = {}, cv = null, vivo = false, raf = 0, tAnt = 0;
  let mundo = null, mallas = {}, lidarBuf = null, caminoBuf = null, rastroBuf = null, metaBuf = null;
  let robot = {x: 0, y: 0, th: 0, v: 0, w: 0}, med = {ancho: 0.46, largo: 0.34};
  const teclas = new Set();
  let vel = 35, modoCam = 'seguir', cam = {yaw: -2.4, pitch: 0.55, dist: 2.6, tx: 0, ty: 0};
  let plan = null, meta = null, rayos = [], tRayos = 0, rastro = [], choques = 0, tChoque = 0, recorrido = 0;
  let rastroSucio = true, entregas = 0, tMeta = 0, verLidar = true, mapasLista = [], selBase = '', estadoTxt = 'Manual';
  // mapa de la casa real: el unido más nuevo (o, sin unidos, el mapa con plano más nuevo). Mientras la
  // persona no escoja otro a mano, el simulador lo sigue: al hacerse una unión nueva, se cambia solo.
  let mapaReal = '', aMano = false, tLista = 0;
  // entrenamiento: estado de /sistema/entrenamiento/<mapa>, rutas aprendidas y cola de «Recorrer todas»
  let ent = null, tEnt = 0, rutasApr = [], rutasBuf = null, cola = [], nivelEnt = 'normal';
  // pestaña «Guardados»: entrenamientos guardados sin el robot y «Aceptar y enlazar»
  let tabEnt = 'entrenar', guard = null, tGuard = 0, guardSel = '';
  let avisadoFallo = 0;
  let regAbierto = false, tReg = 0;  // ventana «Registro»
  // mientras entrena: el robot virtual repite (a REPRO_X) el último recorrido que terminó el agente
  const REPRO_X = 4;
  let repro = null, reproSig = null, reproVisto = '';           // el aviso de un entrenamiento que falló sale una sola vez
  let infla = null, alcanzable = null;

  // ---------------------------------------------------------------- WebGL
  const VS = `attribute vec3 aP;attribute vec3 aN;attribute vec4 aC;uniform mat4 uVP;uniform mat4 uM;
    varying vec4 vC;varying vec3 vN;varying vec3 vW;
    void main(){vec4 w=uM*vec4(aP,1.);vW=w.xyz;vN=mat3(uM)*aN;vC=aC;gl_Position=uVP*w;}`;
  const FS = `precision mediump float;varying vec4 vC;varying vec3 vN;varying vec3 vW;
    uniform vec3 uL;uniform float uE;uniform vec3 uCam;uniform vec3 uF;uniform float uFD;
    void main(){vec3 n=normalize(vN);float d=max(dot(n,uL),0.);float h=.5+.5*n.z;
      vec3 c=vC.rgb*(.36+.22*h+.55*d);c=mix(c,vC.rgb,uE);
      float f=clamp((length(vW-uCam)-uFD)/(uFD*2.),0.,.55);gl_FragColor=vec4(mix(c,uF,f),vC.a);}`;
  function iniciarGL() {
    cv = $('cvSim');
    try { gl = cv.getContext('webgl', {antialias: true, alpha: false}) || cv.getContext('experimental-webgl'); } catch (e) { gl = null; }
    if (!gl) return false;
    const sh = (t, src) => { const s = gl.createShader(t); gl.shaderSource(s, src); gl.compileShader(s); return s; };
    prog = gl.createProgram();
    gl.attachShader(prog, sh(gl.VERTEX_SHADER, VS)); gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, FS));
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) return false;
    gl.useProgram(prog);
    for (const n of ['aP', 'aN', 'aC']) loc[n] = gl.getAttribLocation(prog, n);
    for (const n of ['uVP', 'uM', 'uL', 'uE', 'uCam', 'uF', 'uFD']) loc[n] = gl.getUniformLocation(prog, n);
    gl.enable(gl.DEPTH_TEST); gl.enable(gl.CULL_FACE); gl.cullFace(gl.BACK);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    return true;
  }
  function subir(malla, modo, buf) {
    const datos = new Float32Array(malla.d || malla);
    if (!gl) return {d: datos, n: datos.length / 10, modo: modo === 'lin' ? 'lin' : 'tri'};   // modo 2.5D: sin GPU
    const b = buf && buf.b || gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, b);
    gl.bufferData(gl.ARRAY_BUFFER, datos, buf ? gl.DYNAMIC_DRAW : gl.STATIC_DRAW);
    return {b, n: datos.length / 10, modo: modo ?? gl.TRIANGLES};
  }
  function dibujar(o, M = ID, emis = 0, mezcla = false) {
    if (!o || !o.n || !gl) return;
    gl.bindBuffer(gl.ARRAY_BUFFER, o.b);
    gl.enableVertexAttribArray(loc.aP); gl.vertexAttribPointer(loc.aP, 3, gl.FLOAT, false, 40, 0);
    gl.enableVertexAttribArray(loc.aN); gl.vertexAttribPointer(loc.aN, 3, gl.FLOAT, false, 40, 12);
    gl.enableVertexAttribArray(loc.aC); gl.vertexAttribPointer(loc.aC, 4, gl.FLOAT, false, 40, 24);
    gl.uniformMatrix4fv(loc.uM, false, M); gl.uniform1f(loc.uE, emis);
    if (mezcla) { gl.enable(gl.BLEND); gl.depthMask(false); }
    gl.drawArrays(o.modo, 0, o.n);
    if (mezcla) { gl.disable(gl.BLEND); gl.depthMask(true); }
  }

  // ---------------------------------------------------------------- mundo: grilla → mallas, inflado y planeador
  const celda = (x, y) => { const i = Math.floor((x - mundo.origen[0]) / mundo.res), j = Math.floor((y - mundo.origen[1]) / mundo.res);
    return i < 0 || j < 0 || i >= mundo.w || j >= mundo.h ? -1 : j * mundo.w + i; };
  const ocupado = (x, y) => { const k = celda(x, y); return k < 0 || mundo.g[k] === 1; };
  const centroDe = k => [mundo.origen[0] + (k % mundo.w + 0.5) * mundo.res, mundo.origen[1] + (Math.floor(k / mundo.w) + 0.5) * mundo.res];
  const radio = () => med.ancho / 2 + 0.06;

  function construirMundo(m) {
    mundo = m;
    const {w, h, res, g} = m, [ox, oy] = m.origen;
    const oscuro = document.documentElement.dataset.tema === 'oscuro';
    const libre = col(oscuro ? '#cfc9de' : '#e4dfee'), sinVer = col('#3a3647'), pared = col('#7c7594'), tope = col('#b8b0d0');
    const piso = new Malla(), muros = new Malla(), alto = 0.5;
    // rectángulos grandes del mismo estado (menos geometría y sin rayas entre filas)
    const hecho = new Uint8Array(w * h), paredes2d = [];
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) {
      const k0 = j * w + i;
      if (hecho[k0]) continue;
      const v = g[k0];
      let i1 = i;
      while (i1 + 1 < w && !hecho[j * w + i1 + 1] && g[j * w + i1 + 1] === v) i1++;
      let j1 = j;
      for (;;) {
        if (j1 + 1 >= h) break;
        let fila = true;
        for (let x = i; x <= i1 && fila; x++) { const kk = (j1 + 1) * w + x; fila = !hecho[kk] && g[kk] === v; }
        if (!fila) break;
        j1++;
      }
      for (let y = j; y <= j1; y++) for (let x = i; x <= i1; x++) hecho[y * w + x] = 1;
      const x0 = ox + i * res, x1 = ox + (i1 + 1) * res, y0 = oy + j * res, y1 = oy + (j1 + 1) * res;
      if (v === 1 && !gl) {
        const nx = Math.ceil((x1 - x0) / 0.6), ny = Math.ceil((y1 - y0) / 0.6);
        for (let a = 0; a < nx; a++) for (let b = 0; b < ny; b++)
          paredes2d.push([x0 + (x1 - x0) * a / nx, y0 + (y1 - y0) * b / ny, x0 + (x1 - x0) * (a + 1) / nx, y0 + (y1 - y0) * (b + 1) / ny]);
      } else if (v === 1) muros.caja((x0 + x1) / 2, (y0 + y1) / 2, 0, x1 - x0, y1 - y0, alto, pared, tope);
      else if (gl) piso.quad([x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0], [0, 0, 1], v === 0 ? libre : sinVer);
    }
    // suelo de afuera y cuadrícula de 1 m (escala)
    const W = w * res, H = h * res, pad = 6;
    piso.quad([ox - pad, oy - pad, -0.004], [ox + W + pad, oy - pad, -0.004], [ox + W + pad, oy + H + pad, -0.004], [ox - pad, oy + H + pad, -0.004], [0, 0, 1], col('#211e2a'));
    const lin = new Malla(), cl = col('#7c3aed', 0.16);
    if (!gl) { mallas.lineas = null; }
    for (let x = Math.ceil(ox); x <= ox + W; x++) { lin.v(x, oy, 0.003, 0, 0, 1, cl); lin.v(x, oy + H, 0.003, 0, 0, 1, cl); }
    for (let y = Math.ceil(oy); y <= oy + H; y++) { lin.v(ox, y, 0.003, 0, 0, 1, cl); lin.v(ox + W, y, 0.003, 0, 0, 1, cl); }
    if (gl) {
      for (const k of ['piso', 'muros', 'lineas', 'lugares']) if (mallas[k]) gl.deleteBuffer(mallas[k].b);
      mallas.piso = subir(piso); mallas.muros = subir(muros); mallas.lineas = subir(lin, gl.LINES);
    } else prepararPlano2d(paredes2d);
    // lugares: postes con anillo
    const lug = new Malla();
    (m.lugares || []).forEach(l => {
      lug.cilindro(l.x, l.y, 0, 0.03, 0.55, 'z', col('#fbbf24'), col('#fbbf24'), 10);
      lug.cilindro(l.x, l.y, 0.55, 0.07, 0.05, 'z', col('#f59e0b'), col('#fde68a'), 14);
    });
    if (gl) mallas.lugares = subir(lug);
    prepararPlaneador();
    // dónde empieza el robot: donde empezó el mapa (0, 0) si cabe; si no, la celda alcanzable más cercana
    const ini = m.inicio || [0, 0, 0];
    const k0 = masCercana(ini[0], ini[1]);
    if (k0 < 0) { avisar('En este mapa no hay piso libre donde quepa el robot.', 'aviso'); const c0 = [ox + W / 2, oy + H / 2]; ponerRobot(c0[0], c0[1], 0); }
    else { const c = celda(ini[0], ini[1]) === k0 ? ini : centroDe(k0); ponerRobot(c[0], c[1], ini[2] || 0); }
    cam.tx = robot.x; cam.ty = robot.y;
    pintarLugares(); pintarHud();
  }
  // ---------------------------------------------------------------- copia del robot real
  // Ruedas (pulsos) + rumbo de la IMU, sumados desde donde la persona lo ubicó: solo lee, nunca mueve el robot.
  // Si el robot se está ubicando con la cámara en este mismo mapa, manda esa pose (corrige el error acumulado).
  // medido el 2026-12-23: la rueda izquierda da 188 pulsos/m; la derecha pierde pulsos (Hall dañado) y no se usa con IMU
  const PULSOS_M = 188, ENTRE_RUEDAS = 0.4;
  let real = null, ubicando = false;                 // real = {x, y, th, ant, t, viva, fuente}
  function ponerReal(si) {
    if (si && !mundo) return;
    repro = null; reproSig = null; cola = []; cancelarPlan();
    real = si ? {x: robot.x, y: robot.y, th: robot.th, ant: null, t: 0, viva: false, fuente: 'ruedas'} : null;
    ubicando = false; robot.v = robot.w = 0;
    if (!si && RD.simReal && (Manejo.manejando || Manejo.teclas.size || CosmosVolante.mio())) Manejo.parar('estop');
    RD.simReal = si; if (si) CosmosVolante.cargar();
    if (si) { choques = 0; entregas = 0; recorrido = 0; rastro = [[robot.x, robot.y]]; rastroSucio = true; }
    pintarReal();
  }
  // mando del robot REAL dentro del visor: la persona (W A S D o el pad) o Cosmos (mismo permiso que en su página)
  window.mapaSimulador = () => selBase;
  function pintarMando(c) {
    $('simMando').hidden = !real;
    if (!real) return;
    const cl = c ? !!c.permitido : CosmosVolante.tiene(), m = RD.motores, listo = !!(m && m.conectada);
    $$('#simQuien [data-q]').forEach(b => b.classList.toggle('on', (b.dataset.q === 'cosmos') === cl));
    $('simMando').classList.toggle('con-cosmos', cl);
    $('simPad').hidden = $('simPerfil').hidden = cl;
    $$('#simPad [data-k]').forEach(b => { if (b.dataset.k !== 'stop') b.disabled = !listo || ('qe'.includes(b.dataset.k) && !(m.enlace && m.enlace.gira_en_sitio)); });
    if (c) mandoTxt = c.permitido ? Mision.resumen(c) || 'Cosmos tiene el control del robot REAL · Espacio o STOP se lo quita' : '';
    $('simMandoTxt').textContent = !listo ? 'Robot sin conexión.' : cl ? mandoTxt : 'Mueves el robot REAL · W A S D · Q E giran · Espacio frena';
  }
  let mandoTxt = '';
  function pintarReal() {
    pintarMando();
    $('bSimReal').classList.toggle('on', !!real); $('bSimUbicar').hidden = !real; $('bSimUbicar').classList.toggle('on', ubicando);
    $('simRealTxt').hidden = !real;
    if (real) $('simRealTxt').textContent = ubicando ? 'Arrastra en el mapa: empieza donde está el robot y suelta hacia donde mira.'
      : real.fuente === 'camara' ? 'Ubicado con la cámara en este mapa.'
        : 'Se calcula con las ruedas y la IMU: se va desviando con la distancia. Usa «Ubicar robot» para corregirlo.';
    $('simSello').textContent = real ? 'EN VIVO · los mandos mueven el robot REAL' : 'SIMULACIÓN · no mueve el robot real';
  }
  function leerReal(m) {
    if (!real) return;
    const t = m && m.conectada && m.telemetria, mis = m && m.agente && m.agente.mision;
    real.mis = !!(mis && mis.base === selBase);
    if (real.mis) {                                  // en misión manda la pose del robot, fresca en cada lectura: van al tiempo
      real.viva = true; real.ant = null;
      real.x = mis.pose[0]; real.y = mis.pose[1]; real.th = mis.pose[2] * Math.PI / 180;
      if (real.fuente !== 'camara') { real.fuente = 'camara'; pintarReal(); }
      return;
    }
    real.viva = !!(t && t.odoIzq != null);
    if (!real.viva) { real.ant = null; return; }     // sin datos: al volver no se inventa el tramo perdido
    const a = real.ant, imu = t.imuOk !== false && t.yawAct != null;
    real.ant = {i: t.odoIzq, d: t.odoDer, yaw: imu ? +t.yawAct : null, meta: t.distMode ? t.distObj : null};
    if (!a) return;
    let di = t.odoIzq - a.i, dd = t.odoDer - a.d;
    // el firmware pone los pulsos en cero al empezar un MOVE, con RESET o al reiniciar
    if ((real.ant.meta != null && real.ant.meta !== a.meta) || (Math.abs(t.odoIzq) + Math.abs(t.odoDer) < 4 && Math.abs(di) + Math.abs(dd) > 8)) { di = t.odoIzq; dd = t.odoDer; }
    if (Math.abs(di) > 400 || Math.abs(dd) > 400) return;                    // imposible en una lectura
    let g = (dd - di) / PULSOS_M / ENTRE_RUEDAS;
    if (imu && a.yaw != null) g = Math.abs(t.yawAct) < 0.05 && Math.abs(a.yaw) > 2 ? 0 : angNorm((t.yawAct - a.yaw) * Math.PI / 180);   // «cero» de la IMU
    if (real.fuente === 'camara') return;
    const s = imu ? di / PULSOS_M + g * ENTRE_RUEDAS / 2 : (di + dd) / 2 / PULSOS_M, med2 = real.th + g / 2;
    real.x += Math.cos(med2) * s; real.y += Math.sin(med2) * s; real.th = angNorm(real.th + g);
  }
  function leerUbicacion(c) {
    if (!real) return;
    const u = c && c.ubicacion, p = u && u.estado === 'ubicado' && c.ubicando === selBase && u.pose, antes = real.fuente;
    real.fuente = p ? 'camara' : 'ruedas';
    if (p && !real.mis) { real.x = p.x; real.y = p.y; real.th = p.yaw * Math.PI / 180; }      // la ubicación da grados
    if (antes !== real.fuente) pintarReal();
  }
  function pasoReal(dt) {
    const k = 1 - Math.exp(-dt / 0.12), x = robot.x + (real.x - robot.x) * k, y = robot.y + (real.y - robot.y) * k;
    const d = Math.hypot(x - robot.x, y - robot.y);
    robot.v += ((dt > 0 ? d / dt : 0) - robot.v) * Math.min(1, dt / 0.25); recorrido += d;
    robot.x = x; robot.y = y; robot.th = angNorm(robot.th + angNorm(real.th - robot.th) * k);
    const u = rastro[rastro.length - 1];
    if (!u || Math.hypot(x - u[0], y - u[1]) > 0.05) { rastro.push([x, y]); if (rastro.length > 4000) rastro.shift(); rastroSucio = true; }
    estadoTxt = real.viva ? 'Siguiendo al robot real' : 'Sin conexión con el robot';
  }
  function ubicarReal(x, y, th) {
    ponerRobot(x, y, th); Object.assign(real, {x, y, th}); ubicando = false; cam.tx = x; cam.ty = y; pintarReal();
  }
  function ponerRobot(x, y, th) {
    Object.assign(robot, {x, y, th, v: 0, w: 0});
    cancelarPlan(); rastro = [[x, y]]; rastroSucio = true; recorrido = 0; choques = 0; entregas = 0;
  }
  // distancia a lo ocupado (chaflán 3-4, en celdas) → dónde cabe el centro del robot
  function prepararPlaneador() {
    const {w, h, g, res} = mundo, N = w * h, d = new Float32Array(N), INF = 1e9;
    for (let k = 0; k < N; k++) d[k] = g[k] === 1 ? 0 : INF;
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) {
      const k = j * w + i; let v = d[k];
      if (i > 0) v = Math.min(v, d[k - 1] + 1);
      if (j > 0) { v = Math.min(v, d[k - w] + 1); if (i > 0) v = Math.min(v, d[k - w - 1] + 1.414); if (i < w - 1) v = Math.min(v, d[k - w + 1] + 1.414); }
      d[k] = v;
    }
    for (let j = h - 1; j >= 0; j--) for (let i = w - 1; i >= 0; i--) {
      const k = j * w + i; let v = d[k];
      if (i < w - 1) v = Math.min(v, d[k + 1] + 1);
      if (j < h - 1) { v = Math.min(v, d[k + w] + 1); if (i < w - 1) v = Math.min(v, d[k + w + 1] + 1.414); if (i > 0) v = Math.min(v, d[k + w - 1] + 1.414); }
      d[k] = v;
    }
    // el borde de la grilla también es pared (afuera no hay mapa)
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) { const k = j * w + i; d[k] = Math.min(d[k], i + 0.5, j + 0.5, w - i - 0.5, h - j - 0.5); }
    const r = radio() / res;
    infla = new Float32Array(N);        // costo de pasar por la celda (0 = no se puede)
    for (let k = 0; k < N; k++) {
      if (g[k] !== 0 || d[k] <= r) { infla[k] = 0; continue; }
      const holgura = (d[k] - r) * res;                         // m libres más allá del robot
      infla[k] = 1 + 3 * Math.max(0, 1 - holgura / 0.35);      // va por el medio de pasillos y puertas
    }
    // la zona alcanzable más grande (para entregas al azar)
    alcanzable = new Int32Array(N).fill(-1);
    let mejor = -1, mejorN = 0, id = 0;
    const cola = new Int32Array(N);
    for (let s = 0; s < N; s++) {
      if (!infla[s] || alcanzable[s] >= 0) continue;
      let a = 0, b = 0; cola[b++] = s; alcanzable[s] = id;
      while (a < b) {
        const k = cola[a++], i = k % w;
        for (const n of [k - 1, k + 1, k - w, k + w]) {
          if (n < 0 || n >= N || (n === k - 1 && i === 0) || (n === k + 1 && i === w - 1)) continue;
          if (infla[n] && alcanzable[n] < 0) { alcanzable[n] = id; cola[b++] = n; }
        }
      }
      if (b > mejorN) { mejorN = b; mejor = id; }
      id++;
    }
    mundo.zonaMayor = mejor;
    mundo.navegable = mejorN * res * res;
  }
  function masCercana(x, y, maxM = 3) {
    const {w, h, res} = mundo, k0 = celda(x, y);
    if (k0 >= 0 && infla[k0]) return k0;
    const i0 = Math.floor((x - mundo.origen[0]) / res), j0 = Math.floor((y - mundo.origen[1]) / res), R = Math.ceil(maxM / res);
    let mejor = -1, md = 1e9;
    for (let dj = -R; dj <= R; dj++) for (let di = -R; di <= R; di++) {
      const i = i0 + di, j = j0 + dj;
      if (i < 0 || j < 0 || i >= w || j >= h) continue;
      const k = j * w + i, dd = di * di + dj * dj;
      if (infla[k] && dd < md) { md = dd; mejor = k; }
    }
    return mejor;
  }
  // A* (8 vecinos) sobre el costo inflado
  function planear(x, y, gx, gy) {
    const {w, h, res} = mundo, N = w * h;
    const s = masCercana(x, y, 1), t = masCercana(gx, gy, 0.8);
    if (s < 0) return {error: 'El robot está pegado a un obstáculo: retrocede un poco.'};
    if (t < 0) return {error: 'Ahí no cabe el robot.'};
    if (alcanzable[s] !== alcanzable[t]) return {error: 'No hay camino hasta ahí: el robot no cabe por algún paso.'};
    const gC = new Float32Array(N).fill(Infinity), padre = new Int32Array(N).fill(-1), cerrado = new Uint8Array(N);
    const tx = t % w, ty = Math.floor(t / w), heur = k => Math.hypot(k % w - tx, Math.floor(k / w) - ty);
    const heap = [], push = (k, f) => { heap.push([f, k]); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (heap[p][0] <= heap[i][0]) break; [heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === i) break; [heap[m], heap[i]] = [heap[i], heap[m]]; i = m; } } return top[1]; };
    gC[s] = 0; push(s, heur(s));
    const V = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, 1.414], [1, -1, 1.414], [-1, 1, 1.414], [-1, -1, 1.414]];
    while (heap.length) {
      const k = pop();
      if (k === t) break;
      if (cerrado[k]) continue;
      cerrado[k] = 1;
      const i = k % w, j = Math.floor(k / w);
      for (const [di, dj, c] of V) {
        const ni = i + di, nj = j + dj;
        if (ni < 0 || nj < 0 || ni >= w || nj >= h) continue;
        const n = nj * w + ni;
        if (!infla[n] || cerrado[n]) continue;
        if (di && dj && (!infla[j * w + ni] || !infla[nj * w + i])) continue;   // sin cortar esquinas
        const ng = gC[k] + c * infla[n];
        if (ng < gC[n]) { gC[n] = ng; padre[n] = k; push(n, ng + heur(n)); }
      }
    }
    if (padre[t] < 0 && s !== t) return {error: 'No encontré camino.'};
    const pts = [];
    for (let k = t; k >= 0; k = padre[k]) { pts.push(centroDe(k)); if (k === s) break; }
    pts.reverse();
    // atajos en línea recta donde todo el tramo es transitable
    const libreRecta = (a, b) => { const n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / (res * 0.5));
      for (let q = 0; q <= n; q++) { const kk = celda(a[0] + (b[0] - a[0]) * q / n, a[1] + (b[1] - a[1]) * q / n); if (kk < 0 || !infla[kk] || infla[kk] > 2.2) return false; } return true; };
    const corto = [pts[0]];
    let a = 0;
    while (a < pts.length - 1) { let b = pts.length - 1; while (b > a + 1 && !libreRecta(pts[a], pts[b])) b--; corto.push(pts[b]); a = b; }
    corto[corto.length - 1] = centroDe(t);
    return {pts: corto, largo: corto.reduce((s2, p, i2) => i2 ? s2 + Math.hypot(p[0] - corto[i2 - 1][0], p[1] - corto[i2 - 1][1]) : 0, 0)};
  }
  function irA(x, y, nombre) {
    const r = planear(robot.x, robot.y, x, y);
    if (r.error) { avisar(r.error, 'aviso'); return false; }
    plan = {pts: r.pts, i: 1, nombre: nombre || 'un punto marcado', largo: r.largo};
    dibujarPlan(r.pts);
    estadoTxt = `Yendo a ${plan.nombre}`;
    return true;
  }
  function dibujarPlan(pts) {
    meta = pts[pts.length - 1]; tMeta = performance.now();
    if (!gl) return;
    const m = new Malla(), c = col('#a78bfa', 0.9);
    for (let i = 1; i < pts.length; i++) {
      const [x0, y0] = pts[i - 1], [x1, y1] = pts[i], dx = x1 - x0, dy = y1 - y0, l = Math.hypot(dx, dy) || 1, nx = -dy / l * 0.03, ny = dx / l * 0.03;
      m.quad([x0 + nx, y0 + ny, 0.012], [x0 - nx, y0 - ny, 0.012], [x1 - nx, y1 - ny, 0.012], [x1 + nx, y1 + ny, 0.012], [0, 0, 1], c);
    }
    caminoBuf = subir(m, undefined, caminoBuf);
    const mm = new Malla();
    mm.cilindro(0, 0, 0.005, 0.16, 0.01, 'z', col('#7c3aed', 0.55), col('#7c3aed', 0.55), 28);
    mm.cilindro(0, 0, 0, 0.02, 0.7, 'z', col('#c4b5fd'), col('#c4b5fd'), 8);
    mm.caja(0, 0, 0.7, 0.14, 0.14, 0.12, col('#d97706'), col('#fbbf24'), true);   // la caja del pedido
    metaBuf = subir(mm, undefined, metaBuf);
  }
  function cancelarPlan(motivo) { plan = null; meta = null; if (caminoBuf) caminoBuf.n = 0; if (metaBuf) metaBuf.n = 0; estadoTxt = motivo || 'Esperando'; }

  // ---------------------------------------------------------------- física y control
  function choca(x, y, th) {
    const c = Math.cos(th), s = Math.sin(th), L = med.largo / 2, W = med.ancho / 2, paso = Math.max(0.03, mundo.res * 0.8);
    for (let u = -L; u <= L + 1e-6; u += Math.min(paso, L)) for (const v of [-W, W]) if (ocupado(x + c * u - s * v, y + s * u + c * v)) return true;
    for (let v = -W; v <= W + 1e-6; v += Math.min(paso, W)) for (const u of [-L, L]) if (ocupado(x + c * u - s * v, y + s * u + c * v)) return true;
    return false;
  }
  function seguirPlan() {
    if (!plan) return [0, 0];
    const vmax = 0.9 * vel / 100, B = med.ancho * 0.85;
    let p = plan.pts[plan.i];
    while (plan.i < plan.pts.length - 1 && Math.hypot(p[0] - robot.x, p[1] - robot.y) < 0.25) p = plan.pts[++plan.i];
    const dx = p[0] - robot.x, dy = p[1] - robot.y, dist = Math.hypot(dx, dy);
    const fin = plan.i === plan.pts.length - 1;
    if (fin && dist < 0.1) {
      const seg = ((performance.now() - tMeta) / 1000).toFixed(1);
      entregas++;
      if (!cola.length) avisar(`Llegó a ${plan.nombre}: ${seg} s, ${plan.largo.toFixed(1)} m.`, 'ok');
      cancelarPlan(`Llegó a ${plan.nombre}`);
      if (cola.length) { const k = cola.shift(); setTimeout(() => { if (vivo && !plan) recorrerRuta(k, true); }, 600); }
      else if (entregas > 1) estadoTxt = `Recorrió ${entregas} rutas`;
      return [0, 0];
    }
    const err = angNorm(Math.atan2(dy, dx) - robot.th);
    if (Math.abs(err) > 0.7) return [0, Math.sign(err) * 1.2 * vmax / B];      // gira en el sitio
    const v = Math.min(vmax, fin ? Math.max(0.08, dist * 1.2) : vmax) * Math.max(0.25, Math.cos(err));
    return [v, Math.max(-2, Math.min(2, 2.2 * err))];
  }
  function paso(dt) {
    if (real) { pasoReal(dt); return; }
    if (repro) { pasoRepro(dt); return; }
    const [vt, wt] = seguirPlan();
    const k = 1 - Math.exp(-dt / 0.22);                    // inercia (~0.2 s, como el retardo del agente)
    robot.v += (vt - robot.v) * k; robot.w += (wt - robot.w) * k;
    const th = robot.th + robot.w * dt, x = robot.x + Math.cos(th) * robot.v * dt, y = robot.y + Math.sin(th) * robot.v * dt;
    if (!choca(x, y, th)) {
      recorrido += Math.hypot(x - robot.x, y - robot.y);
      robot.x = x; robot.y = y; robot.th = angNorm(th);
      const u = rastro[rastro.length - 1];
      if (Math.hypot(x - u[0], y - u[1]) > 0.05) { rastro.push([x, y]); if (rastro.length > 4000) rastro.shift(); rastroSucio = true; }
    } else if (!choca(robot.x, robot.y, th)) { robot.th = angNorm(th); robot.v = 0; }
    else {
      robot.v = 0; robot.w = 0;
      const ahora = performance.now();
      if (Math.abs(vt) > 0.01 && ahora - tChoque > 900) {
        choques++; tChoque = ahora;
        if (plan) { const p = plan; cancelarPlan(); if (!irA(p.pts[p.pts.length - 1][0], p.pts[p.pts.length - 1][1], p.nombre)) estadoTxt = 'Chocó'; }
      }
    }
  }
  // LIDAR: 180 rayos desde arriba del robot, hasta 8 m (X2)
  function medirLidar() {
    const n = 180, max = 8, st = mundo.res * 0.5, out = [];
    for (let i = 0; i < n; i++) {
      const a = robot.th + i / n * 2 * Math.PI, c = Math.cos(a), s = Math.sin(a);
      let d = 0.12, toca = false;
      while (d < max) { if (ocupado(robot.x + c * d, robot.y + s * d)) { toca = true; break; } d += st; }
      out.push([a - robot.th, d, toca]);
    }
    return out;
  }

  // ---------------------------------------------------------------- cámara y cuadro
  function moverCam() {
    if (modoCam === 'seguir' || modoCam === 'orbita') { cam.tx += (robot.x - cam.tx) * 0.15; cam.ty += (robot.y - cam.ty) * 0.15; }
  }
  function camaraVP() {
    const r = cv.getBoundingClientRect(), asp = r.width / Math.max(1, r.height);
    let yaw = cam.yaw, pitch = cam.pitch, dist = cam.dist;
    if (modoCam === 'seguir') yaw = robot.th + Math.PI + cam.yawRel;
    if (modoCam === 'arriba') { pitch = 1.5; }
    const tz = 0.25;
    const e = [cam.tx + dist * Math.cos(pitch) * Math.cos(yaw), cam.ty + dist * Math.cos(pitch) * Math.sin(yaw), tz + dist * Math.sin(pitch)];
    const up = modoCam === 'arriba' ? [Math.cos(yaw + Math.PI), Math.sin(yaw + Math.PI), 0] : [0, 0, 1];
    const V = M4.mirar(e, [cam.tx, cam.ty, tz], up), P = M4.persp(0.95, asp, 0.03, 250);
    return {VP: M4.mul(P, V), ojo: e};
  }
  cam.yawRel = 0.35;
  function cuadro(t) {
    if (!vivo) return;
    raf = requestAnimationFrame(cuadro);
    const dt = Math.min(0.3, (t - (tAnt || t)) / 1000); tAnt = t;
    seguirMapaReal(); sondearEntreno(); sondearGuardados(); sondearRegistro();
    if (!mundo) return;
    const pasos = Math.max(1, Math.ceil(dt / 0.0125));
    for (let k = 0; k < pasos; k++) paso(dt / pasos);
    if (t - tRayos > 100) { rayos = medirLidar(); tRayos = t; pintarRadar(); pintarHud(); }
    moverCam();
    if (!gl) { const t1 = performance.now(); cuadro2d(t); msCuadro = performance.now() - t1; return; }
    const dpr = Math.min(devicePixelRatio || 1, 2), r = cv.getBoundingClientRect();
    const W = Math.round(r.width * dpr), H = Math.round(r.height * dpr);
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    gl.viewport(0, 0, W, H);
    gl.clearColor(0.08, 0.075, 0.11, 1); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const {VP, ojo} = camaraVP();
    gl.uniformMatrix4fv(loc.uVP, false, VP);
    gl.uniform3f(loc.uL, 0.38, 0.28, 0.88); gl.uniform3f(loc.uCam, ...ojo);
    gl.uniform3f(loc.uF, 0.08, 0.075, 0.11); gl.uniform1f(loc.uFD, 9);
    dibujar(mallas.piso); dibujar(mallas.lineas, ID, 1, true); dibujar(mallas.muros); dibujar(mallas.lugares, ID, 0.25);
    if (rastroSucio && rastro.length > 1) {
      rastroSucio = false;
      const m = new Malla(), c = col('#38bdf8', 0.55);
      for (let i = 1; i < rastro.length; i++) { m.v(rastro[i - 1][0], rastro[i - 1][1], 0.008, 0, 0, 1, c); m.v(rastro[i][0], rastro[i][1], 0.008, 0, 0, 1, c); }
      rastroBuf = subir(m, gl.LINES, rastroBuf);
    }
    dibujar(rastroBuf, ID, 1, true);
    dibujar(rutasBuf, ID, 1, true);
    dibujar(caminoBuf, ID, 0.9, true);
    if (metaBuf && meta) { const s = 1 + 0.08 * Math.sin(t / 220); dibujar(metaBuf, M4.mul(M4.pose(meta[0], meta[1], 0, t / 900), new Float32Array([s, 0, 0, 0, 0, s, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])), 0.35, true); }
    // sombra y robot
    dibujar(mallas.sombra, M4.pose(robot.x, robot.y, 0.004, robot.th), 1, true);
    const Mr = M4.pose(robot.x, robot.y, 0, robot.th);
    dibujar(mallas.robot, Mr, 0);
    dibujar(mallas.brillos, Mr, 1);
    if (verLidar && rayos.length) {
      const m = new Malla(), cl = col('#ef4444', 0.1), cp = col('#ff6b6b', 1), z = 0.41;
      const lx = robot.x + Math.cos(robot.th) * 0.02, ly = robot.y + Math.sin(robot.th) * 0.02;
      for (const [a, d, toca] of rayos) {
        if (!toca) continue;
        const ang = a + robot.th, x = lx + Math.cos(ang) * d, y = ly + Math.sin(ang) * d;
        m.v(lx, ly, z, 0, 0, 1, cl); m.v(x, y, z, 0, 0, 1, cl);
      }
      lidarBuf = subir(m, gl.LINES, lidarBuf);
      dibujar(lidarBuf, ID, 1, true);
      const pm = new Malla();
      for (const [a, d, toca] of rayos) if (toca) { const ang = a + robot.th; pm.caja(lx + Math.cos(ang) * d, ly + Math.sin(ang) * d, z - 0.012, 0.025, 0.025, 0.025, cp, cp); }
      mallas.puntos = subir(pm, undefined, mallas.puntos);
      dibujar(mallas.puntos, ID, 1);
    }
  }

  // ---------------------------------------------------------------- modo 2.5D sin WebGL (Canvas 2D, proyección ortográfica)
  // Mismo mundo, misma cámara (seguir / órbita / arriba) y mismo robot (sus triángulos, ordenados del
  // más lejano al más cercano). El piso es una imagen de la grilla que se dibuja con una transformación
  // afín; las paredes son cajas de ≤ 0.6 m.
  let ctx2 = null, plano2d = null, paredes = [], msCuadro = 0;
  function prepararPlano2d(lista) {
    paredes = lista;
    const {w, h, g} = mundo, oscuro = document.documentElement.dataset.tema === 'oscuro';
    const c = document.createElement('canvas'); c.width = w; c.height = h;
    const x = c.getContext('2d'), img = x.createImageData(w, h);
    const L = oscuro ? [207, 201, 222] : [228, 223, 238], S = [58, 54, 71], O = [184, 176, 208];
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) {
      const v = g[j * w + i], cc = v === 0 ? L : v === 1 ? O : S, o = (j * w + i) * 4;
      img.data[o] = cc[0]; img.data[o + 1] = cc[1]; img.data[o + 2] = cc[2]; img.data[o + 3] = 255;
    }
    x.putImageData(img, 0, 0);
    plano2d = c;
  }
  function vista2d() {
    const r = cv.getBoundingClientRect();
    let yaw = cam.yaw, p = Math.max(0.5, cam.pitch);
    if (modoCam === 'seguir') yaw = robot.th + Math.PI + cam.yawRel;
    if (modoCam === 'arriba') p = Math.PI / 2;
    const fx = -Math.cos(yaw), fy = -Math.sin(yaw);             // hacia adentro de la pantalla
    return {fx, fy, rx: fy, ry: -fx, sp: Math.sin(p), cp: Math.cos(p), k: Math.min(r.width, r.height) / (cam.dist * 1.15),
      cx: r.width / 2, cy: r.height * (modoCam === 'arriba' ? 0.5 : 0.58), W: r.width, H: r.height};
  }
  const LUZ = [0.38, 0.28, 0.88];
  const tonos = new Map();
  function tono(c, n, emis = 0) {
    const d0 = Math.max(0, n[0] * LUZ[0] + n[1] * LUZ[1] + n[2] * LUZ[2]);
    const clave = c.join() + '|' + (emis ? 'e' : Math.round(d0 * 20) + ',' + Math.round(n[2] * 10));
    let v = tonos.get(clave);
    if (!v) { v = tono0(c, n, emis); if (tonos.size > 4000) tonos.clear(); tonos.set(clave, v); }
    return v;
  }
  function tono0(c, n, emis = 0) {
    const d = Math.max(0, n[0] * LUZ[0] + n[1] * LUZ[1] + n[2] * LUZ[2]), f = emis ? 1 : 0.36 + 0.22 * (0.5 + 0.5 * n[2]) + 0.55 * d;
    return `rgba(${Math.min(255, c[0] * 255 * f) | 0},${Math.min(255, c[1] * 255 * f) | 0},${Math.min(255, c[2] * 255 * f) | 0},${c[3]})`;
  }
  function cuadro2d(t) {
    const dpr = Math.min(devicePixelRatio || 1, 2), r = cv.getBoundingClientRect();
    const Wp = Math.round(r.width * dpr), Hp = Math.round(r.height * dpr);
    if (cv.width !== Wp || cv.height !== Hp) { cv.width = Wp; cv.height = Hp; }
    const v = vista2d(), g = ctx2, {fx, fy, rx, ry, sp, cp, k, cx, cy} = v;
    const P = (x, y, z) => { const dx = x - cam.tx, dy = y - cam.ty, xr = dx * rx + dy * ry, yr = dx * fx + dy * fy;
      return [cx + k * xr, cy - k * (yr * sp + z * cp), yr * cp - z * sp]; };
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.fillStyle = '#211e2a'; g.fillRect(0, 0, v.W, v.H);
    // piso: transformación afín de la imagen de la grilla (u, v en celdas → pantalla)
    const [ox, oy] = mundo.origen, res = mundo.res;
    const afin = (escala, x0, y0, z = 0) => [dpr * k * escala * rx, -dpr * k * sp * escala * fx, dpr * k * escala * ry, -dpr * k * sp * escala * fy,
      dpr * (cx + k * ((x0 - cam.tx) * rx + (y0 - cam.ty) * ry)), dpr * (cy - k * (sp * ((x0 - cam.tx) * fx + (y0 - cam.ty) * fy) + z * cp))];
    g.setTransform(...afin(res, ox, oy)); g.imageSmoothingEnabled = false;
    g.drawImage(plano2d, 0, 0);
    // en metros del mundo: cuadrícula de 1 m, rastro, camino, LIDAR
    g.setTransform(...afin(1, 0, 0));
    const Wm = mundo.w * res, Hm = mundo.h * res;
    g.strokeStyle = 'rgba(124,58,237,.22)'; g.lineWidth = 0.012; g.beginPath();
    for (let x = Math.ceil(ox); x <= ox + Wm; x++) { g.moveTo(x, oy); g.lineTo(x, oy + Hm); }
    for (let y = Math.ceil(oy); y <= oy + Hm; y++) { g.moveTo(ox, y); g.lineTo(ox + Wm, y); }
    g.stroke();
    if (rastro.length > 1) { g.strokeStyle = 'rgba(56,189,248,.6)'; g.lineWidth = 0.02; g.beginPath(); g.moveTo(...rastro[0]); for (const q of rastro) g.lineTo(q[0], q[1]); g.stroke(); }
    for (const r of rutasApr) {
      g.strokeStyle = r.aprobada ? 'rgba(34,197,94,.55)' : 'rgba(239,68,68,.55)'; g.lineWidth = 0.025; g.setLineDash([0.08, 0.06]);
      g.beginPath(); r.puntos.forEach((q, i) => i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1])); g.stroke(); g.setLineDash([]);
    }
    const pc = plan ? [[robot.x, robot.y], ...plan.pts.slice(plan.i)] : repro && repro.camino ? repro.camino : null;
    if (pc) { g.strokeStyle = 'rgba(167,139,250,.95)'; g.lineWidth = 0.06; g.lineJoin = 'round'; g.beginPath(); g.moveTo(pc[0][0], pc[0][1]); for (const q of pc) g.lineTo(q[0], q[1]); g.stroke(); }
    if (meta) { g.fillStyle = 'rgba(124,58,237,.45)'; g.beginPath(); g.arc(meta[0], meta[1], 0.16 * (1 + 0.08 * Math.sin(t / 220)), 0, 7); g.fill(); }
    g.setTransform(...afin(1, 0, 0, 0.41));
    if (verLidar && rayos.length) {
      const lx = robot.x + Math.cos(robot.th) * 0.02, ly = robot.y + Math.sin(robot.th) * 0.02;
      g.strokeStyle = 'rgba(239,68,68,.12)'; g.lineWidth = 0.01; g.beginPath();
      for (const [a, d, toca] of rayos) if (toca) { g.moveTo(lx, ly); g.lineTo(lx + Math.cos(a + robot.th) * d, ly + Math.sin(a + robot.th) * d); }
      g.stroke();
    }
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    // cosas con altura, de la más lejana a la más cercana
    const cosas = [], alto = 0.5;
    const pared = col('#7c7594'), tope = col('#b8b0d0');
    for (const [x0, y0, x1, y1] of paredes) {
      const c0 = P((x0 + x1) / 2, (y0 + y1) / 2, 0);
      if (c0[0] < -80 || c0[0] > v.W + 80 || c0[1] < -120 || c0[1] > v.H + 120) continue;
      cosas.push({d: c0[2], f() {
        const caras = [[[x1, y0], [x1, y1], [1, 0, 0]], [[x0, y1], [x0, y0], [-1, 0, 0]], [[x1, y1], [x0, y1], [0, 1, 0]], [[x0, y0], [x1, y0], [0, -1, 0]]];
        for (const [a, b, n] of caras) {
          if (n[0] * fx + n[1] * fy >= 0 || cp < 0.02) continue;         // la cara no mira a la cámara
          const p1 = P(a[0], a[1], 0), p2 = P(b[0], b[1], 0), p3 = P(b[0], b[1], alto), p4 = P(a[0], a[1], alto);
          g.fillStyle = tono(pared, n); g.beginPath(); g.moveTo(p1[0], p1[1]); g.lineTo(p2[0], p2[1]); g.lineTo(p3[0], p3[1]); g.lineTo(p4[0], p4[1]); g.fill();
        }
        const q = [P(x0, y0, alto), P(x1, y0, alto), P(x1, y1, alto), P(x0, y1, alto)];
        g.fillStyle = tono(tope, [0, 0, 1]); g.beginPath(); g.moveTo(q[0][0], q[0][1]); for (const z of q) g.lineTo(z[0], z[1]); g.fill();
      }});
    }
    for (const l of mundo.lugares || []) {
      const b = P(l.x, l.y, 0), a = P(l.x, l.y, 0.6);
      cosas.push({d: b[2], f() { g.strokeStyle = '#fbbf24'; g.lineWidth = 3; g.beginPath(); g.moveTo(b[0], b[1]); g.lineTo(a[0], a[1]); g.stroke();
        g.fillStyle = '#f59e0b'; g.beginPath(); g.arc(a[0], a[1], 6, 0, 7); g.fill(); }});
    }
    if (meta) {
      const b = P(meta[0], meta[1], 0), a = P(meta[0], meta[1], 0.7);
      cosas.push({d: b[2], f() { g.strokeStyle = '#c4b5fd'; g.lineWidth = 2; g.beginPath(); g.moveTo(b[0], b[1]); g.lineTo(a[0], a[1]); g.stroke();
        g.fillStyle = '#d97706'; g.fillRect(a[0] - 7, a[1] - 12, 14, 12); g.fillStyle = '#fbbf24'; g.fillRect(a[0] - 7, a[1] - 14, 14, 3); }});
    }
    // robot: sombra y sus triángulos
    const rob = P(robot.x, robot.y, 0);
    cosas.push({d: rob[2], f() {
      g.fillStyle = 'rgba(0,0,0,.35)'; g.beginPath();
      for (let i = 0; i <= 24; i++) { const a = i / 24 * 2 * Math.PI, R = Math.max(med.largo, med.ancho) * 0.62, q = P(robot.x + R * Math.cos(a), robot.y + R * Math.sin(a), 0); i ? g.lineTo(q[0], q[1]) : g.moveTo(q[0], q[1]); }
      g.fill();
      const c = Math.cos(robot.th), s = Math.sin(robot.th), tris = [];
      for (const [malla, emis] of [[mallas.robot, 0], [mallas.brillos, 1]]) {
        const D = malla && malla.d; if (!D) continue;
        for (let i = 0; i < D.length; i += 30) {
          const nx = D[i + 3] * c - D[i + 4] * s, ny = D[i + 3] * s + D[i + 4] * c, nz = D[i + 5];
          if (nx * fx * cp + ny * fy * cp - nz * sp >= 0) continue;             // mira hacia atrás
          const q = [0, 10, 20].map(o => P(robot.x + D[i + o] * c - D[i + o + 1] * s, robot.y + D[i + o] * s + D[i + o + 1] * c, D[i + o + 2]));
          tris.push([q, (q[0][2] + q[1][2] + q[2][2]) / 3 - emis * 0.01, tono([D[i + 6], D[i + 7], D[i + 8], D[i + 9]], [nx, ny, nz], emis)]);
        }
      }
      tris.sort((a, b) => b[1] - a[1]);
      g.lineWidth = 0.8;
      for (const [q, , color] of tris) { g.fillStyle = color; g.strokeStyle = color; g.beginPath(); g.moveTo(q[0][0], q[0][1]); g.lineTo(q[1][0], q[1][1]); g.lineTo(q[2][0], q[2][1]); g.closePath(); g.fill(); if (k > 60) g.stroke(); }
    }});
    cosas.sort((a, b) => b.d - a.d);
    for (const o of cosas) o.f();
    if (verLidar) {                                                    // puntos del LIDAR encima de todo
      g.fillStyle = '#ff6b6b';
      for (const [a, d, toca] of rayos) if (toca) { const q = P(robot.x + Math.cos(a + robot.th) * d, robot.y + Math.sin(a + robot.th) * d, 0.41); g.fillRect(q[0] - 1.5, q[1] - 1.5, 3, 3); }
    }
  }
  function piso2d(ev) {
    const r = cv.getBoundingClientRect(), v = vista2d();
    const xr = (ev.clientX - r.left - v.cx) / v.k, yr = -(ev.clientY - r.top - v.cy) / (v.k * v.sp);
    return [cam.tx + xr * v.rx + yr * v.fx, cam.ty + xr * v.ry + yr * v.fy];
  }

  // ---------------------------------------------------------------- interfaz
  function pintarHud() {
    $('simVel').textContent = robot.v.toFixed(2);
    $('simRec').textContent = recorrido.toFixed(1);
    $('simChoques').textContent = choques;
    $('simEntregas').textContent = entregas;
    $('simChoques').parentElement.classList.toggle('mal', choques > 0);
    let txt = estadoTxt;
    if (plan) { const u = plan.pts[plan.pts.length - 1]; txt = `Yendo a ${plan.nombre} · ${Math.hypot(u[0] - robot.x, u[1] - robot.y).toFixed(1)} m`; }
    else if (repro) txt = `Entrenando · ${repro.ruta} · variante ${repro.variante} · ${repro.vel} % · ×${REPRO_X}`;
    $('simEstado').textContent = txt;
    const frente = rayos.filter(r => Math.abs(angNorm(r[0])) < 0.35 && r[2]).reduce((m, r) => Math.min(m, r[1]), 99);
    $('simFrente').textContent = frente < 99 ? frente.toFixed(2) + ' m' : 'libre';
    $('simPose').textContent = `x ${robot.x.toFixed(2)} · y ${robot.y.toFixed(2)} · ${Math.round(robot.th * 180 / Math.PI)}°`;
  }
  function pintarRadar() {
    const c = $('cvSimRadar'), dpr = Math.min(devicePixelRatio || 1, 2), r = c.getBoundingClientRect();
    if (!r.width) return;
    c.width = r.width * dpr; c.height = r.height * dpr;
    const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const cx = r.width / 2, cy = r.height / 2, esc = Math.min(cx, cy) / 4;      // 4 m de radio
    g.clearRect(0, 0, r.width, r.height);
    g.strokeStyle = 'rgba(167,139,250,.25)'; g.lineWidth = 1;
    for (let m = 1; m <= 4; m++) { g.beginPath(); g.arc(cx, cy, m * esc, 0, 7); g.stroke(); }
    g.fillStyle = '#ff6b6b';
    for (const [a, d, toca] of rayos) if (toca && d < 4.2) g.fillRect(cx - Math.sin(a) * d * esc - 1.5, cy - Math.cos(a) * d * esc - 1.5, 3, 3);
    g.fillStyle = '#a78bfa';
    const W = med.ancho * esc, L = med.largo * esc;
    g.fillRect(cx - W / 2, cy - L / 2, W, L);
    g.fillStyle = '#fff'; g.beginPath(); g.moveTo(cx, cy - L / 2 - 6); g.lineTo(cx - 4, cy - L / 2); g.lineTo(cx + 4, cy - L / 2); g.fill();
  }
  function pintarLugares() {
    const m = mundo || {};
    $('simInfoMapa').innerHTML = mundo ? `${fmt(m.w * m.res, 1)} × ${fmt(m.h * m.res, 1)} m · celda ${Math.round(m.res * 100)} cm · <b>${fmt(m.navegable, 1)} m²</b> donde cabe el robot` : '';
  }
  function entregaAzar() {
    if (!mundo) return;
    const {w, h} = mundo, N = w * h;
    for (let n = 0; n < 4000; n++) {
      const k = Math.floor(Math.random() * N);
      if (!infla[k] || alcanzable[k] !== mundo.zonaMayor || infla[k] > 1.5) continue;
      const [x, y] = centroDe(k);
      if (Math.hypot(x - robot.x, y - robot.y) < 1.5) continue;
      if (irA(x, y, 'un punto al azar')) return;
    }
    avisar('No encontré un punto alcanzable lejos del robot.', 'aviso');
  }
  async function cargarLista() {
    const r = await pedir('/api/mapas');
    if (!Array.isArray(r)) return false;          // sin respuesta: se queda con la lista que tenía
    tLista = performance.now();
    mapasLista = r.filter(m => m.tipo === '2d' || m.ruta).sort((a, b) => a.base < b.base ? 1 : -1);   // más nuevo primero
    const unidos = mapasLista.filter(m => m.unido), sueltos = mapasLista.filter(m => !m.unido);
    const sinPlano = r.filter(m => m.tipo === '3d' && !m.ruta && m.nube).length;
    mapaReal = (unidos[0] || sueltos[0] || {}).base || '';
    const opc = m => `<option value="${esc(m.base)}">${m.base === mapaReal ? '★ ' : ''}${esc(m.nombre && m.nombre !== m.base ? m.nombre : m.base)} · ${m.unido ? 'unido' : m.tipo.toUpperCase()}${m.area_m2 ? ' · ' + m.area_m2 + ' m²' : ''}</option>`;
    $('simMapa').innerHTML =
      (unidos.length ? `<optgroup label="Mapas unidos (la casa real)">${unidos.map(opc).join('')}</optgroup>` : '') +
      (sueltos.length ? `<optgroup label="Mapas sueltos">${sueltos.map(opc).join('')}</optgroup>` : '') +
      '<option value="">Casa de demostración (no es un mapa real)</option>';
    $('simMapa').value = selBase && mapasLista.some(m => m.base === selBase) ? selBase : '';
    $('simSinPlano').textContent = (mapaReal ? '' : 'Todavía no hay mapas con plano de navegación: se usa la casa de demostración. ') +
      (sinPlano ? `${sinPlano} mapas 3D todavía no tienen plano de navegación: en Mapas, «Medir y calificar».` : '');
    return true;
  }
  // con la página abierta, cada 10 s revisa si apareció un mapa unido nuevo y, si la persona no escogió
  // otro a mano y el robot virtual no va en camino, lo carga
  async function seguirMapaReal() {
    if (!vivo || performance.now() - tLista < 10000) return;
    tLista = performance.now();
    const antes = mapaReal;
    if (!await cargarLista() || aMano || !mapaReal || mapaReal === antes || mapaReal === selBase || plan) return;
    await cargarMapa(mapaReal);
    avisar('Hay un mapa unido nuevo: el simulador ya usa ese.', 'ok');
  }
  async function cargarMapa(base) {
    if (real) ponerReal(false);                      // otra escena: hay que ubicarlo de nuevo
    selBase = base || '';
    $('simMapa').value = selBase;
    fijarHash(selBase ? '#simulador/' + selBase : '#simulador');
    $('simVacio').hidden = false; $('simVacioTxt').textContent = 'Cargando el mapa…';
    let m;
    if (!selBase) m = casaDemo();
    else {
      const r = await pedir(`/sistema/mapa/${selBase}/grilla`);
      if (r.error === 'no existe') { $('simVacioTxt').textContent = 'Falta reiniciar la consola (systemctl --user restart robot-panel-url) para usar mapas guardados. La casa de demostración sí funciona.'; return; }
      if (!r.ok) { $('simVacioTxt').textContent = r.error || 'No pude cargar el mapa.'; return; }
      const bin = atob(r.celdas), g = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) g[i] = bin.charCodeAt(i);
      m = Object.assign(r, {g, inicio: [0, 0, 0]});
    }
    if (m.robot) med = m.robot;
    mallas.robot = subir(mallaRobot(med.ancho, med.largo, getComputedStyle(document.documentElement).getPropertyValue('--acento').trim() || '#7c3aed'));
    const br = new Malla(), L = med.largo, W = med.ancho;      // lo que brilla: ojos y luces
    for (const s of [-1, 1]) {
      br.caja(L / 2 + 0.016, s * W * 0.13, 0.255, 0.004, 0.05, 0.032, col('#5eead4'));
      br.caja(L / 2 + 0.01, s * W * 0.37, 0.135, 0.004, 0.045, 0.022, col('#fff7d6'));
      br.caja(-L / 2 - 0.01, s * W * 0.37, 0.135, 0.004, 0.045, 0.022, col('#ef4444'));
    }
    mallas.brillos = subir(br);
    const sb = new Malla();
    sb.cilindro(0, 0, 0, Math.max(L, W) * 0.62, 0.001, 'z', col('#000000', 0.35), col('#000000', 0.35), 24);
    mallas.sombra = subir(sb);
    construirMundo(m);
    $('simVacio').hidden = true;
    cola = []; ent = null; tEnt = 0; rutasApr = []; armarRutas(); pintarEntreno();
    const k = m.calificacion;
    etiqueta('eSimMapa', k ? {verde: 'ok', amarillo: 'aviso', rojo: 'mal'}[k.semaforo] : 'acento',
      k ? `Calidad ${({verde: 'buena', amarillo: 'regular', rojo: 'mala'})[k.semaforo]}` : (m.demo ? 'Demostración' : 'Sin calificar'));
  }
  // ratón: arrastrar = girar la cámara, rueda = acercar, clic = mandar al robot
  function puntoEnPiso(ev) {
    if (!gl) return piso2d(ev);
    const r = cv.getBoundingClientRect(), nx = (ev.clientX - r.left) / r.width * 2 - 1, ny = 1 - (ev.clientY - r.top) / r.height * 2;
    const inv = M4.inv(camaraVP().VP);
    const un = (z) => { const v = [nx, ny, z, 1], o = [0, 0, 0, 0]; for (let i = 0; i < 4; i++) o[i] = inv[i] * v[0] + inv[4 + i] * v[1] + inv[8 + i] * v[2] + inv[12 + i] * v[3]; return o.map(c => c / o[3]); };
    const a = un(-1), b = un(1);
    if (Math.abs(b[2] - a[2]) < 1e-9) return null;
    const t = -a[2] / (b[2] - a[2]);
    return t > 0 ? [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t] : null;
  }
  function eventosRaton() {
    let arr = null;
    cv.addEventListener('pointerdown', e => {
      if (real && ubicando) { const p = puntoEnPiso(e); if (p) { arr = {ub: p}; cv.setPointerCapture(e.pointerId); } return; }
      arr = {x: e.clientX, y: e.clientY, mov: 0, b: e.button}; cv.setPointerCapture(e.pointerId); });
    cv.addEventListener('pointermove', e => {
      if (!arr || arr.ub) return;
      const dx = e.clientX - arr.x, dy = e.clientY - arr.y; arr.x = e.clientX; arr.y = e.clientY; arr.mov += Math.abs(dx) + Math.abs(dy);
      if (arr.mov < 4) return;
      if (modoCam === 'seguir') cam.yawRel -= dx * 0.008; else cam.yaw -= dx * 0.008;
      if (modoCam !== 'arriba') cam.pitch = Math.max(0.12, Math.min(1.45, cam.pitch + dy * 0.006));
    });
    cv.addEventListener('pointerup', e => {
      if (arr && arr.ub && real) {
        const a = arr.ub, p = puntoEnPiso(e), lejos = p && Math.hypot(p[0] - a[0], p[1] - a[1]) > 0.1;
        ubicarReal(a[0], a[1], lejos ? Math.atan2(p[1] - a[1], p[0] - a[0]) : robot.th);
      }
      arr = null;
    });
    cv.addEventListener('wheel', e => { e.preventDefault(); cam.dist = Math.max(0.8, Math.min(40, cam.dist * (e.deltaY > 0 ? 1.12 : 0.89))); }, {passive: false});
    cv.addEventListener('contextmenu', e => e.preventDefault());
  }
  const escribiendo = el => el && (el.tagName === 'INPUT' || el.tagName === 'TEXTAREA' || el.tagName === 'SELECT' || el.isContentEditable);
  addEventListener('keydown', e => {
    if (RD.pagina !== 'simulador' || escribiendo(e.target) || e.ctrlKey || e.metaKey || e.altKey || !$('velo').hidden) return;
    const k = (e.key || '').toLowerCase();
    if (k === 'x') { cola = []; cancelarPlan('Detenido'); }
    else if (k === 'c') ponerCam({seguir: 'orbita', orbita: 'arriba', arriba: 'seguir'}[modoCam]);
  });
  function ponerCam(m) {
    modoCam = m;
    if (m === 'arriba') cam.dist = Math.max(cam.dist, 7);
    if (m === 'seguir') { cam.dist = Math.min(cam.dist, 4); cam.pitch = 0.55; }
    $$('#simCam [data-cam]').forEach(b => b.classList.toggle('on', b.dataset.cam === m));
  }

  // ---------------------------------------------------------------- entrenamiento (sin el robot)
  async function sondearEntreno() {
    if (!vivo || !selBase) return;
    const ahora = performance.now(), cada = ent && ent.corriendo ? 1500 : 8000;
    if (tEnt && ahora - tEnt < cada) return;
    tEnt = ahora;
    const base = selBase, r = await pedir('/sistema/entrenamiento/' + base);
    if (base !== selBase || !r || r.error) { if (r && r.error === 'no existe') { ent = {falta: true}; pintarEntreno(); } return; }
    const antes = ent && ent.resultado && ent.resultado.fecha, termino = ent && ent.corriendo && !r.corriendo;
    ent = r;
    const ul = r.avance && r.avance.ultima;
    if (r.corriendo && ul && ul.archivo !== reproVisto && ul.traza && ul.traza.length > 1) {
      reproVisto = ul.archivo;
      if (repro) reproSig = ul; else iniciarRepro(ul);
    }
    if ((r.resultado && r.resultado.fecha) !== antes) armarRutas();
    if (termino && r.avance) avisar(r.avance.texto || 'Terminó el entrenamiento.', r.avance.estado === 'listo' ? 'ok' : 'aviso');
    pintarEntreno();
  }
  function armarRutas() {
    rutasApr = ((ent && ent.resultado && ent.resultado.mapa === selBase && ent.resultado.rutas) || []).filter(r => r.puntos && r.puntos.length > 1);
    if (!gl) return;
    const m = new Malla(), ok = col('#22c55e', 0.75), mal = col('#ef4444', 0.75);
    for (const r of rutasApr) for (let i = 1; i < r.puntos.length; i++) {
      const c = r.aprobada ? ok : mal;
      m.v(r.puntos[i - 1][0], r.puntos[i - 1][1], 0.01, 0, 0, 1, c); m.v(r.puntos[i][0], r.puntos[i][1], 0.01, 0, 0, 1, c);
    }
    rutasBuf = subir(m, gl.LINES, rutasBuf);
  }
  // Entrenar con el robot REAL: recorre la ruta del mapa de verdad y el robot virtual lo copia al mismo tiempo
  async function entrenarReal() {
    if (!selBase || !selBase.startsWith('mapa3d_')) { avisar('Escoge en Escena un mapa hecho con la cámara 3D.', 'aviso'); return; }
    const d = await pedir('/sistema/recorrer/' + selBase);
    if (!d.ok || !d.listo || !d.rutas.length) { avisar(d.error || 'Este mapa todavía no tiene una ruta para recorrer.', 'aviso'); return; }
    const ruta = d.rutas[0].nombre;
    if (!await Mision.empezar({base: selBase, destino: ruta, veces: 1, ida_vuelta: true}, `«${ruta}» con el robot REAL`)) return;
    if (!real) ponerReal(true);
  }
  RD.on('mision', e => {                             // si la misión es de este mapa, el simulador se pone a copiarla solo
    if (RD.pagina === 'simulador' && e.activa && e.base === selBase && !real && mundo) ponerReal(true);
  });
  async function entrenar() {
    if (!selBase) { avisar('El entrenamiento necesita un mapa real: escoge uno en Escena.', 'aviso'); return; }
    $('bEntrenar').disabled = true;
    const r = await pedir('/sistema/entrenamiento', {accion: 'empezar', mapa: selBase, nivel: nivelEnt});
    $('bEntrenar').disabled = false;
    if (r.error === 'no existe') { avisar('Falta reiniciar la consola (systemctl --user restart robot-panel-url) para entrenar.', 'mal'); return; }
    if (!r.ok) { avisar(r.error || 'No pude empezar el entrenamiento.', 'mal'); return; }
    avisar('Entrenando en el simulador: el robot real no se mueve.', 'ok');
    tEnt = 0;
  }
  function iniciarRepro(ul) {
    if (real || !mundo || !selBase || (ent && ent.avance && ent.avance.mapa !== selBase)) return;
    cola = []; cancelarPlan();
    const p = ul.traza[0], n = entregas;
    ponerRobot(p[1], p[2], p[3]);
    entregas = n;                     // «Rutas» cuenta los recorridos repetidos en esta visita
    cam.tx = p[1]; cam.ty = p[2];
    repro = {...ul, tr: 0, i: 0, fin: ul.traza[ul.traza.length - 1][0]};
    if (ul.camino && ul.camino.length > 1) dibujarPlan(ul.camino);
  }
  // avanza la repetición: la pose sale de la traza (interpolada), no de la física del navegador
  function pasoRepro(dt) {
    const tz = repro.traza;
    repro.tr += dt * REPRO_X;
    while (repro.i < tz.length - 2 && tz[repro.i + 1][0] <= repro.tr) repro.i++;
    const a = tz[repro.i], b = tz[Math.min(repro.i + 1, tz.length - 1)], u = b[0] > a[0] ? Math.min(1, Math.max(0, (repro.tr - a[0]) / (b[0] - a[0]))) : 1;
    const x = a[1] + (b[1] - a[1]) * u, y = a[2] + (b[2] - a[2]) * u, th = a[3] + angNorm(b[3] - a[3]) * u;
    const d = Math.hypot(x - robot.x, y - robot.y);
    robot.v = dt > 0 ? d / dt / REPRO_X : 0; robot.w = 0;
    recorrido += d; robot.x = x; robot.y = y; robot.th = angNorm(th);
    const q = rastro[rastro.length - 1];
    if (Math.hypot(x - q[0], y - q[1]) > 0.05) { rastro.push([x, y]); if (rastro.length > 4000) rastro.shift(); rastroSucio = true; }
    if (repro.tr >= repro.fin) {
      entregas++; choques = repro.choques || 0;
      estadoTxt = `${repro.llego ? 'Llegó' : 'No llegó'}: ${repro.ruta}`;
      repro = null; meta = null; if (caminoBuf) caminoBuf.n = 0; if (metaBuf) metaBuf.n = 0;
      if (reproSig) { const sig = reproSig; reproSig = null; iniciarRepro(sig); }
    }
  }
  function recorrerRuta(k, enCola) {
    if (real) ponerReal(false);
    repro = null; reproSig = null;
    const r = rutasApr[k];
    if (!r || !mundo) return;
    if (!enCola) cola = [];
    const p = r.puntos, [x0, y0] = p[0];
    if (Math.hypot(robot.x - x0, robot.y - y0) > 0.3) {          // empieza donde empieza la ruta
      ponerRobot(x0, y0, Math.atan2(p[1][1] - y0, p[1][0] - x0));
      cam.tx = x0; cam.ty = y0;
    }
    vel = r.vel_segura || 15;                                        // a la velocidad que aprendió
    plan = {pts: p, i: 1, nombre: `${r.hasta} (desde ${r.desde})`, largo: r.largo_m};
    dibujarPlan(p);
    estadoTxt = `Ruta ${r.desde} → ${r.hasta}`;
  }
  function recorrerTodas() {
    const ok = rutasApr.map((r, i) => r.aprobada ? i : -1).filter(i => i >= 0);
    if (!ok.length) { avisar('No hay rutas aprobadas para recorrer.', 'aviso'); return; }
    entregas = 0;
    recorrerRuta(ok[0]); cola = ok.slice(1);
  }
  const NOMBRES_CONF = {AGENTE_VEL: 'Velocidad al avanzar', AGENTE_VEL_MIN: 'Velocidad cerca de obstáculos', AGENTE_VEL_GIRO: 'Velocidad al girar',
    AGENTE_MARGEN: 'Margen a los costados', AGENTE_MARGEN_DURO: 'Margen que lo detiene', AGENTE_D_PARAR: 'Distancia de frenado',
    AGENTE_D_LENTO: 'Distancia para ir lento', AGENTE_D_LIBRE: 'Espacio libre de un rumbo', AGENTE_ESPERA_S: 'Espera ante un obstáculo',
    AGENTE_RETARDO_S: 'Retardo de red y motores', AGENTE_VEL_TOPE: 'Tope de velocidad (ESP32)', AGENTE_VEL_GIRO_TOPE: 'Tope de giro (ESP32)'};
  // distancias en cm (más fáciles de leer que 0.084 m), tiempos en s con 2 decimales, velocidades en %
  const valorConf = (k, v) => v == null || v === '' ? '—' : /VEL/.test(k) ? `${Math.round(+v)} %` : /_S$/.test(k) ? `${(+v).toFixed(2)} s` : `${Math.round(+v * 100)} cm`;
  function pintarEntreno() {
    const e = ent || {}, av = e.avance || {}, corriendo = !!e.corriendo, res = e.resultado;
    $('bEntrenar').hidden = corriendo; $('bEntCancelar').hidden = !corriendo;
    $('bEntrenar').disabled = !selBase;
    $$('#entNivel button').forEach(b => { b.disabled = corriendo; });
    $('entAvance').hidden = !corriendo;
    if (corriendo) {
      $('entBarra').style.width = Math.round((av.avance || 0) * 100) + '%';
      const m = av.mejor;
      $('entTxt').textContent = `${av.texto || 'Preparando…'}${av.segundos != null ? ` · ${av.segundos} s` : ''}${m ? ` · mejor nota ${m.nota}` : ''}`;
    }
    const et = corriendo ? ['acento', 'Entrenando'] : !selBase ? ['', 'Sin mapa real'] : e.falta ? ['aviso', 'Reinicia la consola']
      : res ? (res.listo_para_aplicar ? ['ok', 'Listo'] : ['aviso', 'Revisar']) : ['', 'Sin entrenar'];
    etiqueta('eEntreno', et[0], et[1]);
    if (!selBase) { $('entResultado').innerHTML = '<p class="sim-nota">Escoge un mapa real (unido) en Escena para entrenar.</p>'; return; }
    // un entrenamiento que falló o se cortó (hace menos de 10 min): se dice por qué
    const fallo = !corriendo && ['error', 'cortado'].includes(av.estado) && Date.now() / 1000 - (av.t || 0) < 600
      ? `<p class="sim-nota tenue">${esc(av.texto || 'El entrenamiento no terminó.')}</p>` : '';
    if (fallo && av.t !== avisadoFallo) { avisadoFallo = av.t; avisar(av.texto || 'El entrenamiento no terminó.', 'mal'); }
    if (!res) {
      $('entResultado').innerHTML = fallo + `<p class="sim-nota">${corriendo ? 'Cuando termine, aquí aparecen las rutas aprendidas y los ajustes.' : 'Este mapa todavía no tiene entrenamiento. «Normal» tarda unos 4 minutos; el robot real no se mueve.'}</p>`;
      return;
    }
    const a = res.actual || {}, b = res.aprendido || {}, pct = x => Math.round((x || 0) * 100) + ' %';
    const aprob = (res.rutas || []).filter(r => r.aprobada).length;
    const ap = e.aplicado && e.aplicado.mapa === selBase && e.aplicado.entrenamiento === res.fecha ? e.aplicado : null;
    const cambios = Object.entries(b.conf || {}).concat([['AGENTE_VEL_TOPE', (res.limites_esp32 || {}).vel_max_pct], ['AGENTE_VEL_GIRO_TOPE', (res.limites_esp32 || {}).vel_giro_max_pct]])
      .map(([k, v]) => [k, (a.conf || {})[k], v]);
    $('entResultado').innerHTML = fallo + `
      <div class="ent-comp">
        <div><small>Ajustes actuales</small><b>${fmt(a.nota, 0)}</b><span>llega ${pct(a.exito)} · ${a.choques ?? '—'} choques</span></div>
        <div class="${res.listo_para_aplicar ? 'ok' : 'aviso'}"><small>Aprendido</small><b>${fmt(b.nota, 0)}</b><span>llega ${pct(b.exito)} · ${b.choques ?? '—'} choques</span></div>
      </div>
      <p class="sim-nota">${esc(res.fecha || '')} · ${res.recorridos} recorridos en ${Math.round((res.segundos || 0) / 60)} min${res.mejora ? ` · ${res.mejora > 0 ? '+' : ''}${res.mejora} puntos` : ''}</p>
      <div class="sub">Rutas aprendidas · ${aprob} de ${(res.rutas || []).length}</div>
      <div class="lista ent-rutas">${rutasApr.map((r, i) => `
        <button class="item clic ${r.aprobada ? '' : 'suelto'}" data-ruta="${i}" title="${r.aprobada ? 'El robot virtual la recorre solo' : 'No pasó en todas las pruebas: ' + (r.holgura_min_m < 0.05 ? 'paso muy angosto' : 'falló alguna vez')}">
          <span class="punto ${r.aprobada ? 'ok' : 'mal'}"></span>
          <div class="n"><b>${esc(r.desde)} → ${esc(r.hasta)}</b><small>${fmt(r.largo_m, 1)} m · ${r.vel_segura ? r.vel_segura + ' %' : 'sin velocidad segura'} · holgura ${Math.round((r.holgura_min_m || 0) * 100)} cm</small></div>${ic('play')}</button>`).join('')}</div>
      <div class="botones"><button class="btn chico" id="bEntDetener">${ic('cuadrado')}Detener</button><button class="btn chico primario" id="bEntTodas">${ic('play')}Recorrer todas</button></div>
      <div class="sub">Guardar sin el robot</div>
      <div class="ent-guardar"><input class="campo" id="entNombre" maxlength="40" placeholder="Nombre (opcional)" aria-label="Nombre del entrenamiento">
        <button class="btn chico" id="bEntGuardar">${ic('disco')}Guardar</button></div>
      <div class="sub">Pasar al robot real</div>
      ${ap ? `<div class="ent-aplicado"><b>Aplicado el ${esc(ap.aplicado)}</b><small>${Object.keys(ap.despues || {}).length} ajustes en robot.conf · ${ap.rutas} rutas. El tope de velocidad lo usa robot-web desde su próximo reinicio.</small>
          <div class="botones"><button class="btn chico" id="bEntDeshacer">${ic('refrescar')}Deshacer</button></div></div>`
        : `<dl class="pares ent-cambios">${cambios.map(([k, v0, v1]) => `<dt>${esc(NOMBRES_CONF[k] || k)}</dt><dd>${v0 != null && valorConf(k, v0) !== valorConf(k, v1) ? `<s>${valorConf(k, v0)}</s> → ` : ''}${valorConf(k, v1)}</dd>`).join('')}</dl>
          <p class="sim-nota">La ESP32 recibe solo el tope de velocidad, a través del puente; el PWM del firmware sigue limitado a 1.00 V y el STOP y el watchdog no cambian.</p>
          ${res.listo_para_aplicar ? `<label class="ent-check"><input type="checkbox" id="chkAire"> La primera prueba real va con las <b>ruedas en el aire</b></label>
          <div class="botones"><button class="btn chico primario" id="bEntAplicar" disabled>${ic('check')}Aplicar al robot</button></div>`
          : '<p class="sim-nota tenue">Todavía no se puede aplicar: chocó o llegó a menos del 90 %. Entrena otra vez (mejor en «Completo»).</p>'}`}`;
    $$('#entResultado [data-ruta]').forEach(x => x.addEventListener('click', () => recorrerRuta(+x.dataset.ruta)));
    $('bEntDetener').addEventListener('click', () => { cola = []; cancelarPlan('Detenido'); });
    $('bEntTodas').addEventListener('click', recorrerTodas);
    $('bEntGuardar').addEventListener('click', async () => {
      const r = await pedir('/sistema/entrenamiento', {accion: 'guardar', mapa: selBase, nombre: $('entNombre').value});
      if (r.error === 'no existe') { avisar('Falta reiniciar la consola para guardar entrenamientos.', 'mal'); return; }
      avisar(r.ok ? r.texto : (r.error || 'No se pudo guardar.'), r.ok ? 'ok' : 'mal');
      if (r.ok) { guardSel = r.id; tGuard = 0; ponerTab('guardados'); }
    });
    const chk = $('chkAire'), bA = $('bEntAplicar'), bD = $('bEntDeshacer');
    if (chk) chk.addEventListener('change', () => { bA.disabled = !chk.checked; });
    if (bA) bA.addEventListener('click', async () => {
      bA.disabled = true;
      const r = await pedir('/sistema/entrenamiento', {accion: 'aplicar', mapa: selBase, ruedas_en_el_aire: chk.checked});
      avisar(r.ok ? r.texto : (r.error || 'No se pudo aplicar.'), r.ok ? 'ok' : 'mal');
      tEnt = 0; sondearEntreno();
    });
    if (bD) bD.addEventListener('click', async () => {
      const r = await pedir('/sistema/entrenamiento', {accion: 'deshacer'});
      avisar(r.ok ? r.texto : (r.error || 'No se pudo deshacer.'), r.ok ? 'ok' : 'mal');
      tEnt = 0; sondearEntreno();
    });
  }

  function ponerTab(t) {
    tabEnt = t;
    $$('#entTabs [data-tab]').forEach(b => { b.classList.toggle('on', b.dataset.tab === t); b.setAttribute('aria-selected', b.dataset.tab === t); });
    $('entTabEntrenar').hidden = t !== 'entrenar'; $('entTabGuardados').hidden = t !== 'guardados';
    if (t === 'guardados') { tGuard = 0; sondearGuardados(); }
  }
  async function sondearGuardados() {
    if (!vivo) return;
    const ahora = performance.now(), cada = tabEnt === 'guardados' ? 3000 : 15000;
    if (tGuard && ahora - tGuard < cada) return;
    tGuard = ahora;
    const r = await pedir('/sistema/entrenamiento/guardados');
    if (!r || r.error) { if (r && r.error === 'no existe') { guard = {falta: true}; pintarGuardados(); } return; }
    const antes = guard && !guard.falta ? Object.fromEntries((guard.guardados || []).map(g => [g.id, g.estado])) : null;
    guard = r;
    if (antes) for (const g of r.guardados) if (antes[g.id] === 'pendiente' && g.estado === 'enlazado') avisar(`«${g.nombre}» ya quedó enlazado con el robot.`, 'ok');
    pintarGuardados();
  }
  const ESTADOS_G = {guardado: ['', 'Guardado'], pendiente: ['aviso', 'Pendiente de enlazar'], enlazado: ['ok', 'Enlazado'], error: ['mal', 'Error']};
  function pintarGuardados() {
    const g = guard || {}, lista = g.guardados || [];
    $('entNGuard').textContent = lista.length ? lista.length : '';
    if (g.falta) { $('entGuardados').innerHTML = '<p class="sim-nota tenue">Falta reiniciar la consola (systemctl --user restart robot-panel-url).</p>'; $('entRobot').innerHTML = ''; return; }
    const rb = g.robot || {};
    $('entRobot').innerHTML = guard ? `<span class="punto ${rb.en_linea ? 'ok' : 'mal'}"></span><div><b>Robot ${rb.en_linea ? 'en línea' : 'sin conexión'}</b><small>${esc(rb.texto || '')}</small></div>` : '';
    if (!lista.length) { $('entGuardados').innerHTML = '<div class="vacio-txt">No hay entrenamientos guardados. En «Entrenar», cuando termine uno, usa «Guardar».</div>'; return; }
    if (!lista.some(x => x.id === guardSel)) guardSel = lista[0].id;
    const pct = x => Math.round((x || 0) * 100) + ' %';
    $('entGuardados').innerHTML = lista.map(x => {
      const [cls, txt] = ESTADOS_G[x.estado] || ['', x.estado], abierto = x.id === guardSel;
      const lim = x.limites_esp32 || {}, antes = x.conf_antes || {};
      const cambios = Object.entries(x.conf || {}).concat([['AGENTE_VEL_TOPE', lim.vel_max_pct], ['AGENTE_VEL_GIRO_TOPE', lim.vel_giro_max_pct]]);
      return `<div class="ent-g ${abierto ? 'abierto' : ''} ${cls}" data-g="${esc(x.id)}">
        <button class="ent-g-cab" data-abrir="${esc(x.id)}" aria-expanded="${abierto}">
          <div class="n"><b>${esc(x.nombre)}</b><small>${esc(x.mapa_nombre || x.mapa)} · ${esc(x.creado || '')}</small></div>
          <span class="etiqueta ${cls}">${esc(txt)}</span>
        </button>
        ${abierto ? `<div class="ent-g-det">
          <div class="ent-comp"><div><small>Antes</small><b>${fmt(x.nota_antes, 0)}</b></div>
            <div class="${x.listo_para_aplicar ? 'ok' : 'aviso'}"><small>Aprendido</small><b>${fmt(x.nota, 0)}</b><span>llega ${pct(x.exito)} · ${x.choques ?? '—'} choques · ${x.rutas}/${x.rutas_total} rutas</span></div></div>
          ${x.ultimo ? `<p class="sim-nota">${esc(x.ultimo)}</p>` : ''}
          <dl class="pares ent-cambios">${cambios.map(([k, v1]) => { const v0 = antes[k]; return `<dt>${esc(NOMBRES_CONF[k] || k)}</dt><dd>${v0 != null && valorConf(k, v0) !== valorConf(k, v1) ? `<s>${valorConf(k, v0)}</s> → ` : ''}${valorConf(k, v1)}</dd>`; }).join('')}</dl>
          ${x.estado === 'pendiente' ? `<div class="botones"><button class="btn chico" data-cancelar="${esc(x.id)}">${ic('x')}Cancelar envío</button></div>`
            : x.estado === 'enlazado' ? `<p class="sim-nota">Enlazado el ${esc(x.enlazado || '')}. Para volver a lo de antes: pestaña Entrenar → «Deshacer».</p>`
            : x.listo_para_aplicar ? `<label class="ent-check"><input type="checkbox" data-aire="${esc(x.id)}"> La primera prueba real va con las <b>ruedas en el aire</b></label>
              <div class="botones"><button class="btn chico primario" data-enlazar="${esc(x.id)}" disabled>${ic('usb')}Aceptar y enlazar</button></div>`
            : '<p class="sim-nota tenue">No quedó listo (chocó o llegó a menos del 90 %): no se puede enlazar.</p>'}
        </div>` : ''}</div>`;
    }).join('');
    $$('#entGuardados [data-abrir]').forEach(b => b.addEventListener('click', () => { guardSel = guardSel === b.dataset.abrir ? '' : b.dataset.abrir; pintarGuardados(); }));
    $$('#entGuardados [data-aire]').forEach(c => c.addEventListener('change', () => { const b = $('entGuardados').querySelector(`[data-enlazar="${c.dataset.aire}"]`); if (b) b.disabled = !c.checked; }));
    $$('#entGuardados [data-enlazar]').forEach(b => b.addEventListener('click', async () => {
      b.disabled = true;
      const r = await pedir('/sistema/entrenamiento', {accion: 'enlazar', id: b.dataset.enlazar, ruedas_en_el_aire: true});
      avisar(r.ok ? r.texto : (r.error || 'No se pudo enlazar.'), r.ok ? (r.estado === 'pendiente' ? 'aviso' : 'ok') : 'mal');
      tGuard = 0; tEnt = 0; sondearGuardados();
    }));
    $$('#entGuardados [data-cancelar]').forEach(b => b.addEventListener('click', async () => {
      const r = await pedir('/sistema/entrenamiento', {accion: 'cancelar_envio', id: b.dataset.cancelar});
      avisar(r.ok ? r.texto : (r.error || 'No se pudo cancelar.'), r.ok ? 'ok' : 'mal');
      tGuard = 0; sondearGuardados();
    }));
  }

  // ---------------------------------------------------------------- registro de sesiones (botón «Registro»)
  function abrirRegistro(si) {
    regAbierto = si; $('entRegVentana').hidden = !si;
    if (si) { tReg = 0; sondearRegistro(true); $('bEntRegCerrar').focus(); }
  }
  async function sondearRegistro(ya) {
    if (!regAbierto) return;
    const ahora = performance.now();
    if (!ya && tReg && ahora - tReg < 1500) return;
    tReg = ahora;
    const r = await pedir('/sistema/entrenamiento/registro');
    if (!regAbierto) return;
    if (!r || r.error) { $('entRegCuerpo').innerHTML = `<p class="sim-nota tenue">${r && r.error === 'no existe' ? 'Falta reiniciar la consola (systemctl --user restart robot-panel-url).' : 'No pude leer el registro.'}</p>`; return; }
    const av = r.avance || {}, ses = r.sesiones || [];
    const EST = {entrenando: ['acento', 'Entrenando'], listo: ['ok', 'Lista'], revisar: ['aviso', 'Revisar'], cortada: ['mal', 'Cortada']};
    const fechaSes = id => id ? `${id.slice(6, 8)}/${id.slice(4, 6)}/${id.slice(0, 4)} ${id.slice(9, 11)}:${id.slice(11, 13)}` : '';
    const vivoHtml = r.corriendo ? `
      <div class="ent-reg-vivo">
        <div class="ent-reg-fila"><b>Sesión ${esc(av.sesion || '…')}</b><span>${Math.round((av.avance || 0) * 100)} % · ${av.hechos ?? 0} de ${av.total ?? '?'} recorridos · ${av.segundos ?? 0} s</span></div>
        <div class="cal-barra"><i style="width:${Math.round((av.avance || 0) * 100)}%"></i></div>
        <div class="sub">Alimentando ahora</div>
        <div class="ent-reg-curso">${(av.en_curso || []).map(c => `<div><span class="punto ok vivo"></span><b>${esc(c.ruta)}</b><small>variante ${c.variante} · prueba ${c.prueba} · ${c.vel} % · ${esc(c.archivo)}.npz</small></div>`).join('') || '<small>Preparando el mapa…</small>'}</div>
      </div>` : '<p class="sim-nota">No hay un entrenamiento corriendo ahora.</p>';
    const rec = av.recientes || [];
    $('entRegCuerpo').innerHTML = vivoHtml + (rec.length ? `
      <div class="sub">Últimos recorridos${av.sesion ? ' · sesión ' + esc(av.sesion) : ''}</div>
      <div class="ent-reg-tabla" role="table">${rec.map(x => `<div role="row"><span>${esc(x.hora)}</span><b>${esc(x.ruta)}</b><span>v${x.variante}</span>
        <span class="${x.choques ? 'mal' : x.llego ? 'ok' : 'aviso'}">${x.choques ? x.choques + ' choque' + (x.choques > 1 ? 's' : '') : x.llego ? 'llegó' : 'no llegó'}</span><span>${fmt(x.t, 1)} s</span></div>`).join('')}</div>` : '') + `
      <div class="sub">Sesiones · ${ses.length}</div>
      <div class="lista ent-reg-ses">${ses.length ? ses.map(x => { const [c, t] = EST[x.estado] || ['', x.estado]; return `
        <div class="item"><div class="n"><b>Sesión ${esc(x.sesion)}</b><small>${esc(fechaSes(x.sesion))} · ${esc(x.mapa_nombre || x.mapa || '')} · ${x.recorridos ?? x.total ?? '?'} recorridos${x.mb ? ' · ' + x.mb + ' MB' : ''}${x.nota != null ? ` · nota ${fmt(x.nota_antes, 0)} → <b>${fmt(x.nota, 0)}</b>` : ''}</small>${x.dataset ? `<small class="ruta-ds">${esc(x.dataset)}</small>` : ''}</div>
          <span class="etiqueta ${c}">${esc(t)}</span></div>`; }).join('') : '<div class="vacio-txt">Todavía no hay sesiones.</div>'}</div>`;
  }

  let listo = false;
  function preparar() {
    if (listo) return true;
    if (!iniciarGL()) {            // sin WebGL (aceleración por hardware apagada, tarjeta vieja): 2.5D con Canvas 2D
      ctx2 = cv.getContext('2d');
      if (!ctx2) { $('simVacio').hidden = false; $('simVacioTxt').textContent = 'Este navegador no puede dibujar el simulador.'; return false; }
      $('simModo').hidden = false;
    }
    eventosRaton();
    $('simMapa').addEventListener('change', () => { aMano = $('simMapa').value !== mapaReal; cargarMapa($('simMapa').value); });
    $$('#entNivel [data-nivel]').forEach(b => b.addEventListener('click', () => {
      nivelEnt = b.dataset.nivel; $$('#entNivel [data-nivel]').forEach(x => x.classList.toggle('on', x === b));
    }));
    $('bEntrenar').addEventListener('click', entrenar);
  $('bEntReal').addEventListener('click', entrenarReal);
    $$('#entTabs [data-tab]').forEach(b => b.addEventListener('click', () => ponerTab(b.dataset.tab)));
    $('bEntRegistro').addEventListener('click', () => abrirRegistro(true));
    $('bEntRegCerrar').addEventListener('click', () => abrirRegistro(false));
    $('entRegVentana').addEventListener('click', e => { if (e.target === $('entRegVentana')) abrirRegistro(false); });
    addEventListener('keydown', e => { if (regAbierto && e.key === 'Escape') abrirRegistro(false); });
    $('bEntCancelar').addEventListener('click', async () => { await pedir('/sistema/entrenamiento', {accion: 'cancelar'}); tEnt = 0; });
    $('bSimReiniciar').addEventListener('click', () => { if (real) ponerReal(false); if (mundo) construirMundo(mundo); });
    $('bSimReal').addEventListener('click', () => ponerReal(!real));
    $('bSimUbicar').addEventListener('click', () => { ubicando = !ubicando; if (ubicando) ponerCam('arriba'); pintarReal(); });
    atarPad('simPad');
    $('bSimStop').addEventListener('click', () => { Manejo.parar('estop'); avisar('STOP: robot detenido.', 'mal'); });
    $$('#simPerfil [data-vel]').forEach(b => b.addEventListener('click', () => Manejo.ponerVel(+b.dataset.vel)));
    Manejo.ponerVel(Manejo.vel);
    $$('#simQuien [data-q]').forEach(b => b.addEventListener('click', () => { if ((b.dataset.q === 'cosmos') !== CosmosVolante.tiene()) CosmosVolante.alternar(); }));
    RD.on('mision', pintarMando); RD.on('motores', () => { if (real) pintarMando(); });
    RD.on('motores', leerReal); RD.on('consola', leerUbicacion);
    $('bSimLidar').addEventListener('click', () => { verLidar = !verLidar; $('bSimLidar').classList.toggle('on', verLidar); });
    $$('#simCam [data-cam]').forEach(b => b.addEventListener('click', () => ponerCam(b.dataset.cam)));
    listo = true;
    return true;
  }

  window.SimPrueba = {n: () => ({ms: msCuadro, paredes: paredes.length, tris: mallas.robot ? mallas.robot.n / 3 : 0, gl: !!gl}), irA: (x, y) => irA(x, y, 'prueba'), ruta: k => recorrerRuta(k), todas: () => recorrerTodas(), ent: () => ent, repro: () => repro && {archivo: repro.archivo, tr: repro.tr, fin: repro.fin}, real: () => real && {...real}, estado: () => ({robot: {...robot}, plan: !!plan, entregas, choques, mundo: mundo && {w: mundo.w, h: mundo.h, navegable: mundo.navegable}}), azar: entregaAzar, cam: ponerCam};
  registrar('simulador', {
    async entrar(arg) {
      if (!preparar()) return;
      vivo = true; tAnt = 0; cancelAnimationFrame(raf); raf = requestAnimationFrame(cuadro);
      await cargarLista();
      // #simulador/<base> = ese mapa; #simulador solo = la casa real (el unido más nuevo)
      const pedido = arg && /^mapa[23]d_\d{8}_\d{6}$/.test(arg) ? arg : '';
      if (pedido) aMano = pedido !== mapaReal;
      const base = pedido || (aMano ? selBase : mapaReal);
      if (!mundo || base !== selBase || (mundo.demo && base)) await cargarMapa(base);
      else fijarHash(selBase ? '#simulador/' + selBase : '#simulador');
    },
    salir() { if (Manejo.manejando || Manejo.teclas.size) Manejo.parar('foco'); vivo = false; cancelAnimationFrame(raf); cola = []; abrirRegistro(false); },
  });
})();

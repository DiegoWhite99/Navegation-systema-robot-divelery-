"""Puente Orin <-> ESP32-S3 (firmware ~/Documents/ROS/esp32/robot_delivery).

Transporte (ESP_TRANSPORTE en robot.conf):
  cable (desde el 2026-12-09, el del robot)  cable USB con aislamiento galvánico (ADuM3160)
                  entre la Orin y la ESP32: el robot se mueve sin WiFi. ESP_PUERTO = la ruta
                  exacta en /dev/serial/by-id/ (o "auto": solo un puerto by-id de Espressif o del
                  CH341 de la placa; nunca /dev/ttyACM* ni /dev/ttyUSB* a ciegas, que puede ser el
                  LIDAR). Se abre sin mover DTR/RTS (si no, la placa se reinicia). Por cable no se
                  firma: lo que llega por el cable es de confianza para el firmware. "usb" = lo mismo.
  wifi            la ESP32 está unida a la misma WiFi que la Orin (la del lugar o el hotspot);
                  órdenes por UDP, puerto 4210. La Orin la encuentra sola (PING por difusión en
                  cada red de la Orin y a la última IP conocida -> PONG) o usa ESP_IP si se fija.

Órdenes firmadas (firmware v3, ESP_CLAVE_ORDENES en robot.conf): en una red compartida cualquiera
puede mandar paquetes a la ESP32, así que cada orden lleva "s<n> f<firma>" (HMAC-SHA256 de la
clave + la sesión que la placa elige al arrancar + la orden) y un número mayor que el anterior: la
placa no obedece lo que no viene firmado por la Orin ni una orden grabada y reenviada. Sus
respuestas también vienen firmadas, y aquí solo se cree lo que trae la firma de la misma clave
(nadie se puede hacer pasar por la ESP32). Si la placa arranca de nuevo (sesión nueva), el puente
lo nota en la primera respuesta y sigue solo.

Seguridad en capas:
  1. Navegador / panel: al soltar la tecla o perder el foco manda STOP.
  2. Este puente: sin órdenes de manejo por HOMBRE_MUERTO_S -> STOP, repetido hasta que la
     ESP32 lo confirma. Con el enlace caído rechaza las órdenes de movimiento y con el enlace
     lento limita la velocidad a VEL_MAX_LENTO.
  3. ESP32: si no recibe nada en 0.5 s mientras se mueve, o pierde la WiFi, frena sola.

Respuesta en menos de 1 s:
  - Cada orden lleva un número al final ("CTRL FWD 35 s812"). El firmware v2 lo devuelve
    ("OK CTRL FWD 35 s812") y así se mide la ida y vuelta de cada orden y de cada STATUS
    (10 por segundo). El firmware anterior ignora el número: con él se mide con un STATUS a la vez.
  - Si en ENLACE_CAIDO_S no llega ninguna respuesta (o la última tardó más de RTT_CAIDO_S),
    el enlace está caído: se rechazan las órdenes de movimiento y la interfaz lo muestra. Como
    la ESP32 frena sola a los 0.5 s sin órdenes, cada orden se confirma en menos de 1 s o el
    robot ya está quieto.
  - Los paquetes salen marcados como tráfico de control (DSCP CS6): la WiFi de la Orin los
    manda por la cola de voz (WMM AC_VO), delante del video.
  - MOVE lleva un id y se reintenta hasta que la ESP32 lo confirma (no repite un MOVE con el
    mismo id).
"""
import glob
import hashlib
import hmac
import json
import os
import re
import select
import socket
import subprocess
import threading
import time
from collections import deque

try:
    import serial  # pyserial (solo para el modo usb)
except ImportError:
    serial = None

HOMBRE_MUERTO_S = 0.35     # sin teclas por este tiempo -> STOP
# Por cable, el UART entre la ESP32 y el chip USB (CH340): a 921600 un STATUS (~520 caracteres) tarda
# ~6 ms; a 115200 tardaba ~45 ms. Si la placa no contesta a la primera velocidad (firmware de antes),
# se prueba la siguiente. Por el USB nativo del ESP32-S3 la velocidad no importa.
BAUDIOS_CABLE = (921600, 115200)
CAMBIAR_BAUDIOS_S = 1.5    # sin una línea válida en ese tiempo: probar la otra velocidad
PERIODO_ESTADO_S = 0.10    # STATUS a la ESP32: telemetría y medición del enlace (10 por segundo)
PERIODO_ESTADO_CABLE_S = 0.05   # por cable, 20 por segundo: con eso se calcula dónde está el robot (odometría)
ESPERA_RESPUESTA_S = 1.0   # una pregunta sin respuesta en este tiempo cuenta como perdida
ENLACE_LENTO_S = 0.30      # sin oír a la ESP32 este tiempo -> enlace lento
ENLACE_CAIDO_S = 0.80      # sin oír a la ESP32 este tiempo -> enlace caído (no se deja mover)
RTT_LENTO_S = 0.15         # ida y vuelta (p95 de los últimos segundos) más lenta -> enlace lento
RTT_CAIDO_S = 1.0          # la última respuesta tardó más que esto -> enlace caído
PERDIDA_LENTA = 0.05       # más de 5 % de preguntas sin respuesta -> enlace lento
VEL_MAX_LENTO = 30         # % máximo de velocidad con el enlace lento
VENTANA_ESTADO_S = 3.0     # el estado del enlace se decide con los últimos 3 s
VENTANA_S = 60.0           # estadísticas para la interfaz y prueba_enlace
STOP_REPETIR_S = 0.05      # STOP se reenvía cada 50 ms...
STOP_PLAZO_S = 0.6         # ...hasta que la ESP32 lo confirme o pase este plazo
GUARDA_TRAS_STOP_S = 0.2   # tras un STOP de la web/panel, una orden de manejo atrasada no arranca
BUSCAR_CADA_S = 0.5        # PING por difusión mientras no se sabe dónde está la ESP32
REBUSCAR_S = 2.0           # sin respuesta -> volver a buscarla en la red
PUERTO_UDP = 4210
TOS_CONTROL = 0xC0         # DSCP CS6: cola de voz de la WiFi (AC_VO)
PRIORIDAD_SOCKET = 6       # SO_PRIORITY más alta permitida sin privilegios
DIRECCIONES = ("FWD", "REV", "LEFT", "RIGHT")
# Giro en el sitio: solo si la placa lo anuncia ("rot":1 en STATUS). Un firmware que no lo conoce
# responde ERR sin frenar, así que a ese nunca se le manda: el puente frena en su lugar.
GIROS = ("ROTL", "ROTR")
# Sentido adelante/atrás: desde el 2026-12-03 lo corrige el firmware (DIR_*_AVANZAR e
# INVERTIR_HALL_* en robot_freno.ino), así que va en False. True intercambia FWD/REV y el signo
# de MOVE: con el firmware actual invertiría dos veces.
INVERTIR_ADELANTE = False
_INVERSO = {"FWD": "REV", "REV": "FWD"}
_NUMERO_RE = re.compile(r"^s\d+$")
_FIRMA_RE = re.compile(r"^(.*) f([0-9a-f]{16})$")
_SES_RE = re.compile(r'ses(?:=|":")([0-9a-f]{16})')
_ULT_RE = re.compile(r'ult(?:=|":)(\d+)')
ORDENES_LIBRES = ("PING", "STATUS", "STOP")   # la placa las contesta sin firma (frenar nunca es peligroso)
CACHE_IP = os.environ.get("ESP_CACHE_IP") or os.path.expanduser("~/.cache/robot_delivery/esp32_ip")


def puertos_esp32():
    """Puertos by-id que son de la ESP32 (USB nativo de Espressif o el CH341 de la placa).
    Nunca /dev/ttyACM* ni /dev/ttyUSB* sueltos: el LIDAR (CP2102) también es /dev/ttyUSB*."""
    return [x for x in sorted(glob.glob("/dev/serial/by-id/*"))
            if any(k in x for k in ("Espressif", "303a", "ESP32", "1a86", "QinHeng", "CH34"))
            and not any(k in x.lower() for k in ("silicon_labs", "cp210"))]


def _percentil(ordenados, q):
    if not ordenados:
        return None
    return ordenados[min(len(ordenados) - 1, int(round(q * (len(ordenados) - 1))))]


def _ms(segundos):
    return None if segundos is None else round(segundos * 1000, 1)


class PuenteESP32:
    def __init__(self, puerto="auto", baudios=BAUDIOS_CABLE[0], transporte="wifi", esp_ip="",
                 difusion=None, clave=""):
        self.transporte = (transporte or "wifi").lower()
        if self.transporte == "usb":
            self.transporte = "cable"
        self.puerto_conf = puerto or "auto"
        self.baudios = baudios
        self.esp_ip_fija = esp_ip or ""
        self.difusion = difusion       # None: la de cada red de la Orin (ip -4 addr)
        self._difusiones_cache, self._t_difusiones = [], -60.0
        try:
            self.clave = bytes.fromhex(clave.strip()) if clave and clave.strip() else b""
        except ValueError:
            self.clave = b""
            print("esp32_puente: ESP_CLAVE_ORDENES no es hex válido: no se firma nada", flush=True)
        self.ses = None                # sesión de la placa (firmware v3 con clave)
        self.ult_esp = 0               # último número que la placa aceptó
        self.lock_num = threading.Lock()
        self.ultimo_numero = 0
        self.firmas_malas = 0          # respuestas del puerto 4210 sin la firma de esta clave
        self.t_firma_mala = 0.0
        self.rechazos = 0              # órdenes que la placa rechazó (ERR FIRMA / ERR NUMERO)
        self.t_aviso_rechazo = 0.0
        try:
            with open(CACHE_IP) as f:
                self.ip_conocida = f.read().strip()
        except OSError:
            self.ip_conocida = ""
        self.lock = threading.Lock()          # envíos
        self.lock_med = threading.Lock()      # mediciones del enlace
        self.ser = None
        self.sock = None
        self.esp_ip = None
        self.puerto = None
        self.telemetria = {}
        self.t_telemetria = 0.0
        self.t_rx = 0.0             # último paquete recibido de la ESP32
        self.eventos = []
        self.manejando = False
        self.t_ultima_orden = 0.0
        self.ultima_orden = "STOP"
        self.move_pend = None       # (linea, id, intentos, t_ultimo)
        self.move_id = 0
        self.stop_hasta = 0.0       # STOP sin confirmar: se reenvía hasta este instante
        self.t_stop_envio = 0.0
        self.t_parada_cliente = 0.0
        self.error = "buscando la ESP32…"
        # medición del enlace
        self.pendientes = {}        # "s123" -> t_envio
        self.firmware_numera = False  # la ESP32 devuelve el número de cada orden (firmware v2)
        self.sin_numero = 0         # respuestas seguidas sin número (para notar un firmware viejo)
        self.version_fw = ""
        self.gira_en_sitio = False  # la placa anunció "rot":1 (sabe CTRL ROTL/ROTR)
        self.t_status = 0.0
        self.status_espera = None   # firmware sin números: STATUS sin responder (t_envio)
        self.muestras = deque()     # (t_envio, ida_y_vuelta_s | None si se perdió)
        self.cortes = deque()       # (t, segundos sin oír a la ESP32), solo los de más de 0.25 s
        self.ultimo_rtt = None
        self.t_inicio_med = time.monotonic()
        threading.Thread(target=self._bucle, daemon=True).start()

    # ------------------------------------------------------------ conexión
    def _abrir(self):
        if self.transporte == "wifi":
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                try:   # prioridad de control: la WiFi lo manda por la cola de voz
                    s.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, TOS_CONTROL)
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_PRIORITY, PRIORIDAD_SOCKET)
                except OSError:
                    pass
                s.bind(("0.0.0.0", 0))
                s.setblocking(False)
                self.sock = s
                return True
            except OSError as e:
                self.error = f"no pude abrir UDP: {e}"
                return False
        if serial is None:
            self.error = "falta pyserial (pip install pyserial)"
            return False
        p = self.puerto_conf
        if p == "auto":
            cands = puertos_esp32()
            p = cands[0] if cands else None
        if not p:
            self.error = "ESP32 no conectada por el cable (no hay su puerto en /dev/serial/by-id)"
            return False
        if not os.path.exists(p):
            self.error = f"ESP32 no conectada por el cable ({p} no existe)"
            return False
        try:
            # Sin mover DTR/RTS: con el CH341 (y con el USB nativo del ESP32-S3) bajar y subir esas
            # líneas reinicia la placa. Se dejan en bajo ANTES de abrir.
            ser = serial.Serial()
            ser.port, ser.baudrate = p, self.baudios
            ser.timeout, ser.write_timeout = 0, 0.2
            ser.dsrdtr = ser.rtscts = False
            ser.dtr = ser.rts = False
            ser.open()
            self.ser = ser
            self.puerto, self.error = p, ""
            self.t_abierto, self.linea_buena = time.monotonic(), False
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            self._evento(f"ESP32 por cable en {p}")
            return True
        except (OSError, ValueError, serial.SerialException) as e:
            self.ser, self.error = None, f"no pude abrir {p}: {e}"
            return False

    def _abierto(self):
        return self.sock is not None or self.ser is not None

    def _cerrar_usb(self, motivo):
        try:
            if self.ser:
                self.ser.close()
        except OSError:
            pass
        self.ser, self.puerto, self.error = None, None, motivo
        self.manejando = False
        self.telemetria = {}

    def _mandar(self, texto):
        with self.lock:
            try:
                if self.sock is not None:
                    destino = self.esp_ip_fija or self.esp_ip
                    if not destino:
                        return False
                    self.sock.sendto(texto.encode(), (destino, PUERTO_UDP))
                    return True
                if self.ser is not None:
                    self.ser.write((texto + "\n").encode())
                    return True
            except (OSError, ValueError) as e:
                if self.ser is not None:
                    self._cerrar_usb(f"se perdió la conexión con la ESP32 ({e})")
                else:
                    self.error = f"error de red: {e}"
        return False

    def _firma(self, tipo, ses, texto):
        return hmac.new(self.clave, f"{tipo} {ses} {texto}".encode(), hashlib.sha256).hexdigest()[:16]

    def _numero(self):
        with self.lock_num:   # cada orden, un número mayor (y mayor que el último que aceptó la placa)
            self.ultimo_numero = max(self.ultimo_numero + 1, self.ult_esp + 1)
            return f"s{self.ultimo_numero}"

    def _firmable(self, linea):
        """Con clave, lo que no es PING/STATUS/STOP solo sale firmado (hace falta la sesión)."""
        return not self.clave or self.ser is not None or self.ses or linea.split()[0] in ORDENES_LIBRES

    def _con_numero(self, linea, numero):
        texto = f"{linea} {numero}"
        if self.clave and self.ses and self.sock is not None:
            texto += " f" + self._firma("O", self.ses, texto)
        return texto

    def _enviar(self, linea):
        """Orden sin medir (MOVE, RESET…). Con clave va numerada y firmada igual."""
        if not self.clave:
            return self._mandar(linea)
        if not self._firmable(linea):
            return False
        return self._mandar(self._con_numero(linea, self._numero()))

    def _enviar_numerado(self, linea):
        """Manda la orden con un número al final; la respuesta numerada mide la ida y vuelta."""
        if not self._firmable(linea):
            return False
        numero = self._numero()
        t = time.monotonic()
        ok = self._mandar(self._con_numero(linea, numero))
        if ok:
            with self.lock_med:
                self.pendientes[numero] = t
        return ok

    def _difusiones(self):
        """Direcciones de difusión de las redes de la Orin (WiFi del lugar, hotspot, cable)."""
        if self.difusion:
            return [self.difusion]
        ahora = time.monotonic()
        if ahora - self._t_difusiones > 10.0:
            self._t_difusiones = ahora
            try:
                salida = subprocess.run(["ip", "-4", "-o", "addr", "show"], capture_output=True,
                                        text=True, timeout=2).stdout
                self._difusiones_cache = sorted(set(re.findall(r" brd (\d+\.\d+\.\d+\.\d+)", salida)))
            except (OSError, subprocess.SubprocessError):
                pass
        return self._difusiones_cache or ["255.255.255.255"]

    def _buscar(self):
        """Busca la ESP32: PING por difusión en cada red y a la última IP conocida; responde PONG."""
        if self.esp_ip_fija:
            self._mandar("PING")
            return
        destinos = self._difusiones() + ([self.ip_conocida] if self.ip_conocida else [])
        fallas = []
        for d in destinos:
            try:
                self.sock.sendto(b"PING", (d, PUERTO_UDP))
            except OSError as e:
                fallas.append(f"{d}: {e}")
        if fallas and len(fallas) == len(destinos):
            self.error = f"no pude buscar la ESP32 ({fallas[0]}). ¿Hay WiFi?"

    def _evento(self, texto):
        self.eventos = (self.eventos + [f"{time.strftime('%H:%M:%S')} {texto}"])[-8:]

    # ------------------------------------------------------------ hilo principal
    def _bucle(self):
        buf, t_busqueda = b"", 0.0
        while True:
            if not self._abierto():
                if not self._abrir():
                    time.sleep(1.0)
                    continue
            ahora = time.monotonic()
            if self.manejando and ahora - self.t_ultima_orden > HOMBRE_MUERTO_S:
                self.parar("sin teclas")
            if self.sock is not None:
                # wifi: buscarla si no se sabe dónde está o dejó de responder
                sin_oir = ahora - self.t_rx
                if (not (self.esp_ip or self.esp_ip_fija) or sin_oir > REBUSCAR_S) \
                        and ahora - t_busqueda > BUSCAR_CADA_S:
                    t_busqueda = ahora
                    if sin_oir > REBUSCAR_S and self.esp_ip and not self.esp_ip_fija:
                        self.esp_ip = None
                        self.error = "buscando la ESP32 en la red…"
                    self._buscar()
            self._preguntar_estado(ahora)
            self._reintentar_stop(ahora)
            self._reintentar_move(ahora)
            self._vencer_pendientes(ahora)
            try:
                if self.sock is not None:
                    listos, _, _ = select.select([self.sock], [], [], 0.01)
                    if listos:
                        self._recibir_udp()
                else:
                    # select: no se queda esperando 50 ms por lectura (el STOP se repite cada 50 ms)
                    listos, _, _ = select.select([self.ser.fileno()], [], [], 0.01)
                    datos = self.ser.read(4096) if listos else b""
                    if listos and not datos:
                        raise OSError("el cable se desconectó")
                    buf += datos
                    while b"\n" in buf:
                        linea, buf = buf.split(b"\n", 1)
                        linea = linea.decode(errors="replace").strip()
                        # a otra velocidad llega basura: solo una línea que entiende cuenta como oída
                        if linea.startswith(("{", "OK", "PONG", "READY", "EV", "ERR")):
                            if not self.linea_buena:
                                self.baudios = self.ser.baudrate   # al reconectar, abre a la que sirvió
                            self.linea_buena = True
                            self._oido(time.monotonic())
                            self._procesar(linea)
                    if len(buf) > 8192:
                        buf = b""
                    if not self.linea_buena and time.monotonic() - self.t_abierto > CAMBIAR_BAUDIOS_S:
                        otra = BAUDIOS_CABLE[(BAUDIOS_CABLE.index(self.ser.baudrate) + 1) % len(BAUDIOS_CABLE)
                                             if self.ser.baudrate in BAUDIOS_CABLE else 0]
                        self.ser.baudrate = otra      # sin cerrar el puerto: no mueve DTR/RTS
                        self.t_abierto, buf = time.monotonic(), b""
                        self._evento(f"La ESP32 no contesta: pruebo el cable a {otra} baudios")
            except (OSError, ValueError, TypeError) as e:
                if self.ser is not None:
                    self._cerrar_usb(f"se perdió la conexión con la ESP32 ({e})")
                    buf = b""
                else:
                    time.sleep(0.05)

    def _recibir_udp(self):
        while True:
            try:
                datos, (ip, puerto) = self.sock.recvfrom(2048)
            except (BlockingIOError, InterruptedError):
                return
            ahora = time.monotonic()
            lineas = [l.strip() for l in datos.decode(errors="replace").splitlines() if l.strip()]
            if self.clave:   # solo vale lo que trae la firma de esta clave (nadie se hace pasar por la ESP32)
                buenas = [c for c in (self._verificada(l) for l in lineas) if c is not None]
                if len(buenas) < len(lineas) and puerto == PUERTO_UDP:
                    self.firmas_malas += len(lineas) - len(buenas)
                    self.t_firma_mala = ahora
                lineas = buenas
                if not lineas:
                    continue
            if lineas[0].startswith("PONG") and not self.esp_ip_fija and self.esp_ip != ip:
                self.esp_ip = ip
                self._evento(f"ESP32 encontrada en {ip}")
                if ip != self.ip_conocida:
                    self._recordar_ip(ip)
            if ip == (self.esp_ip_fija or self.esp_ip):
                self._oido(ahora)
                for linea in lineas:
                    self._procesar(linea, ahora)

    def _verificada(self, linea):
        """La línea sin la firma, si la firmó la ESP32 con esta clave; si no, None."""
        m = _FIRMA_RE.match(linea)
        if not m:
            return None
        cuerpo, firma = m.groups()
        candidatas = [self.ses] if self.ses else []
        s = _SES_RE.search(cuerpo)
        if s and s.group(1) not in candidatas:
            candidatas.append(s.group(1))       # la placa arrancó de nuevo (o es la primera vez)
        for ses in candidatas:
            if hmac.compare_digest(self._firma("R", ses, cuerpo), firma):
                if ses != self.ses:
                    self._sesion_nueva(ses)
                return cuerpo
        return None

    def _sesion_nueva(self, ses):
        antes = self.ses
        self.ses, self.ult_esp = ses, 0
        with self.lock_med:
            self.pendientes.clear()     # lo firmado con la sesión anterior ya no va a responder
        if antes:
            self._evento("la ESP32 arrancó de nuevo: sigo con su sesión nueva")

    def _recordar_ip(self, ip):
        self.ip_conocida = ip
        try:
            os.makedirs(os.path.dirname(CACHE_IP), exist_ok=True)
            with open(CACHE_IP + ".tmp", "w") as f:
                f.write(ip + "\n")
            os.replace(CACHE_IP + ".tmp", CACHE_IP)
        except OSError:
            pass

    def _ult(self, n):
        try:
            self.ult_esp = max(self.ult_esp, int(n))
        except (TypeError, ValueError):
            pass

    def _oido(self, ahora):
        if self.t_rx and ahora - self.t_rx > 0.25:
            with self.lock_med:
                self.cortes.append((ahora, ahora - self.t_rx))
        self.t_rx = ahora
        self.error = ""

    def _procesar(self, linea, ahora=None):
        if not linea:
            return
        ahora = ahora or time.monotonic()
        if linea.startswith("{"):
            try:
                tel = json.loads(linea)
            except ValueError:
                return
            numero = tel.pop("seq", None)
            tel.pop("ses", None)
            if "ult" in tel:
                self._ult(tel.pop("ult"))
            self.telemetria, self.t_telemetria = tel, ahora
            if tel.get("fw"):
                self.version_fw = str(tel["fw"])
            self.gira_en_sitio = bool(tel.get("rot"))
            if numero is not None:
                self.sin_numero = 0
                self._respondida(str(numero), ahora)
                return
            if self.firmware_numera:
                self.sin_numero += 1
                if self.sin_numero >= 3:   # ya no devuelve números: cargaron otro firmware
                    self.firmware_numera = False
                    self.version_fw = ""
                    with self.lock_med:
                        self.pendientes.clear()
            if self.status_espera is not None:
                self._muestra(self.status_espera, ahora - self.status_espera)
                self.status_espera = None
            return
        partes = linea.split()
        if len(partes) > 1 and _NUMERO_RE.match(partes[-1]):
            self._respondida(partes.pop(), ahora)
            linea = " ".join(partes)
        if linea.startswith("PONG") and len(partes) > 2:
            self.version_fw = partes[2]
        if linea.startswith(("PONG", "ERR FIRMA", "ERR NUMERO")):
            u = _ULT_RE.search(linea)
            if u:
                self._ult(u.group(1))
        if linea.startswith(("ERR FIRMA", "ERR NUMERO")):
            self.rechazos += 1          # pasa al cambiar de sesión: la orden siguiente ya va bien
            if ahora - self.t_aviso_rechazo > 5.0:
                self.t_aviso_rechazo = ahora
                self._evento(f"la ESP32 rechazó una orden ({partes[1].lower()}); se volvió a sincronizar")
            return
        if linea.startswith("OK STOP"):
            self.stop_hasta = 0.0
        if linea.startswith("OK MOVE") and self.move_pend and linea.endswith(" " + self.move_pend[1]):
            self.move_pend = None   # la ESP32 confirmó el MOVE
            return
        if linea.startswith(("EV ", "ERR ", "READY")):
            self._evento(linea)
            if linea == "EV WATCHDOG" or linea.startswith("READY") or \
                    (linea == "EV SIN_WIFI" and self.sock is not None):   # por cable la WiFi no frena
                self.manejando = False

    # ------------------------------------------------------------ medición del enlace
    def _respondida(self, numero, ahora):
        self.firmware_numera = True
        self.status_espera = None
        with self.lock_med:
            t = self.pendientes.pop(numero, None)
        if t is not None:
            self._muestra(t, ahora - t)

    def _muestra(self, t, rtt):
        with self.lock_med:
            self.muestras.append((t, rtt))
            if rtt is not None:
                self.ultimo_rtt = rtt
            limite = time.monotonic() - VENTANA_S
            while self.muestras and self.muestras[0][0] < limite:
                self.muestras.popleft()
            while self.cortes and self.cortes[0][0] < limite:
                self.cortes.popleft()

    def _preguntar_estado(self, ahora):
        if ahora - self.t_status < (PERIODO_ESTADO_CABLE_S if self.transporte == "cable" else PERIODO_ESTADO_S):
            return
        if not self.firmware_numera and self.status_espera is not None:
            return   # firmware sin números: una pregunta a la vez para poder medir
        self.t_status = ahora
        if self._enviar_numerado("STATUS") and not self.firmware_numera:
            self.status_espera = ahora

    def _vencer_pendientes(self, ahora):
        vencidas = []
        with self.lock_med:
            for numero, t in list(self.pendientes.items()):
                if ahora - t > ESPERA_RESPUESTA_S:
                    del self.pendientes[numero]
                    vencidas.append(t)
        if self.firmware_numera:
            for t in vencidas:
                self._muestra(t, None)
        if self.status_espera is not None and ahora - self.status_espera > ESPERA_RESPUESTA_S:
            self._muestra(self.status_espera, None)
            self.status_espera = None

    def _recientes(self, desde):
        with self.lock_med:
            datos = [m for m in self.muestras if m[0] >= desde]
        rtts = [r for _, r in datos if r is not None]
        return rtts, len(datos) - len(rtts)

    def estado_enlace(self, ahora=None):
        """'ok', 'lento' (velocidad limitada) o 'caido' (no se deja mover)."""
        ahora = ahora or time.monotonic()
        if not self._abierto() or not (self.esp_ip_fija or self.esp_ip or self.ser):
            return "caido"
        sin_oir = ahora - self.t_rx
        if sin_oir >= ENLACE_CAIDO_S or (self.ultimo_rtt or 0.0) >= RTT_CAIDO_S:
            return "caido"
        if sin_oir >= ENLACE_LENTO_S:
            return "lento"
        rtts, perdidas = self._recientes(ahora - VENTANA_ESTADO_S)
        total = len(rtts) + perdidas
        if total and perdidas / total > PERDIDA_LENTA:
            return "lento"
        if rtts and _percentil(sorted(rtts), 0.95) > RTT_LENTO_S:
            return "lento"
        return "ok"

    def enlace(self):
        """Medición del enlace con la ESP32 (últimos VENTANA_S segundos)."""
        ahora = time.monotonic()
        with self.lock_med:
            datos = list(self.muestras)
            cortes = [g for t, g in self.cortes if t >= ahora - VENTANA_S]
            inicio = self.t_inicio_med
        rtts = sorted(r for _, r in datos if r is not None)
        perdidas = len(datos) - len(rtts)
        if self.t_rx and ahora - self.t_rx > 0.25:
            cortes.append(ahora - self.t_rx)   # el corte que está pasando ahora también cuenta
        tel = self.telemetria if ahora - self.t_telemetria < ENLACE_CAIDO_S else {}
        estado = self.estado_enlace(ahora)
        return {
            "estado": estado,
            "vel_max": VEL_MAX_LENTO if estado == "lento" else 100,
            "ultimo_ms": _ms(self.ultimo_rtt),
            "min_ms": _ms(rtts[0] if rtts else None),
            "p50_ms": _ms(_percentil(rtts, 0.50)),
            "p95_ms": _ms(_percentil(rtts, 0.95)),
            "p99_ms": _ms(_percentil(rtts, 0.99)),
            "max_ms": _ms(rtts[-1] if rtts else None),
            "respuestas": len(rtts),
            "perdidas": perdidas,
            "perdida_pct": round(100.0 * perdidas / len(datos), 1) if datos else None,
            "sin_respuesta_ms": _ms(ahora - self.t_rx) if self.t_rx else None,
            "mayor_corte_ms": _ms(max(cortes)) if cortes else 0.0,
            "ventana_s": round(min(VENTANA_S, ahora - inicio), 1),
            "rssi_dbm": tel.get("rssi"),
            "canal": tel.get("canal"),
            "reconexiones": tel.get("reconex"),
            "paradas_watchdog": tel.get("wdog"),
            "firmware": self.version_fw or ("v2" if self.firmware_numera else "v1"),
            "mide_cada_orden": self.firmware_numera,
            "gira_en_sitio": self.gira_en_sitio,
            "firma": bool(self.clave),
            "firma_sesion": bool(self.ses),
            "firmas_malas": self.firmas_malas,
            "rechazos": self.rechazos,
            "limites": {"lento_ms": RTT_LENTO_S * 1000, "caido_ms": ENLACE_CAIDO_S * 1000,
                        "perdida_pct": PERDIDA_LENTA * 100, "vel_max_lento": VEL_MAX_LENTO},
        }

    def reiniciar_mediciones(self):
        with self.lock_med:
            self.muestras.clear()
            self.cortes.clear()
            self.t_inicio_med = time.monotonic()

    # ------------------------------------------------------------ reintentos
    def _reintentar_stop(self, ahora):
        if not self.stop_hasta:
            return
        if ahora >= self.stop_hasta:
            self.stop_hasta = 0.0
            if ahora - self.t_rx < 2.0:   # estaba conectada: dejar constancia
                self._evento("STOP sin confirmar (la ESP32 frena sola a los 0.5 s sin órdenes)")
            return
        if ahora - self.t_stop_envio >= STOP_REPETIR_S:
            self.t_stop_envio = ahora
            self._enviar_numerado("STOP")

    def _reintentar_move(self, ahora):
        if not self.move_pend:
            return
        linea, ident, intentos, t = self.move_pend
        if ahora - t < 0.15:
            return
        if intentos >= 5:
            self.move_pend = None
            self._evento("ERR MOVE sin confirmar")
            return
        self._enviar(linea)
        self.move_pend = (linea, ident, intentos + 1, ahora)

    # ------------------------------------------------------------ órdenes
    def manejar(self, direccion, velocidad):
        direccion = str(direccion).upper()
        if direccion in GIROS and not self.gira_en_sitio:
            self.parar("el firmware no gira en el sitio")
            return False
        if direccion not in DIRECCIONES and direccion not in GIROS:
            self.parar("dirección inválida")
            return False
        ahora = time.monotonic()
        estado = self.estado_enlace(ahora)
        if estado == "caido":         # primero: con el enlace caído la respuesta es siempre «no»
            if self.manejando:
                self.parar("enlace caído")
            return False
        if ahora - self.t_parada_cliente < GUARDA_TRAS_STOP_S:
            return True   # orden atrasada que llegó después del STOP: no arranca
        vel = max(0, min(100, int(velocidad)))
        if estado == "lento":
            vel = min(vel, VEL_MAX_LENTO)
        self.t_ultima_orden = ahora
        self.manejando = True
        self.move_pend = None
        self.stop_hasta = 0.0
        self.ultima_orden = f"{direccion} {vel}"
        a_esp = _INVERSO.get(direccion, direccion) if INVERTIR_ADELANTE else direccion
        return self._enviar_numerado(f"CTRL {a_esp} {vel}")

    def parar(self, motivo="STOP"):
        ahora = time.monotonic()
        self.manejando = False
        self.move_pend = None
        self.ultima_orden = "STOP"
        if motivo == "web":
            self.t_parada_cliente = ahora
        self.stop_hasta = ahora + STOP_PLAZO_S   # se reenvía hasta que la ESP32 lo confirme
        self.t_stop_envio = ahora
        return self._enviar_numerado("STOP")

    def mover_cm(self, cm, velocidad=45):
        if self.estado_enlace() == "caido":
            return False
        self.manejando = False
        self.stop_hasta = 0.0
        cm = max(-500.0, min(500.0, float(cm)))
        vel = max(1, min(100, int(velocidad)))
        if self.estado_enlace() == "lento":
            vel = min(vel, VEL_MAX_LENTO)
        self.move_id += 1
        ident = f"m{int(time.time()) % 100000}{self.move_id}"
        cm_esp = -cm if INVERTIR_ADELANTE else cm
        linea = f"MOVE {cm_esp:.1f} {vel} {ident}"
        self.ultima_orden = f"MOVE {cm:.0f} cm"
        self.move_pend = (linea, ident, 1, time.monotonic())
        return self._enviar(linea)

    def accion(self, nombre):
        nombre = str(nombre).upper()
        if nombre not in ("RESET", "IMU", "SYNC", "INVYAW", "UNSTUCK"):
            return False
        return self._enviar(nombre)

    def estado(self):
        ahora = time.monotonic()
        fresca = ahora - self.t_telemetria < ENLACE_CAIDO_S
        conectada = self._abierto() and fresca
        donde = (f"WiFi {self.esp_ip_fija or self.esp_ip}" if self.sock is not None
                 and (self.esp_ip_fija or self.esp_ip) else
                 (f"cable {os.path.basename(self.puerto)}" if self.puerto else None))
        err = "" if conectada else (self.error or "la ESP32 no responde")
        if not conectada and self.clave and ahora - self.t_firma_mala < 3.0:
            err = ("la ESP32 responde sin la firma de esta clave (¿firmware viejo o clave distinta?): "
                   "carga el firmware con cargar_esp32.sh y reinicia robot-web")
        return {"conectada": conectada, "puerto": donde, "transporte": self.transporte,
                "error": err, "orden": self.ultima_orden,
                "telemetria": self.telemetria if fresca else {}, "eventos": self.eventos,
                "telemetria_edad_s": round(ahora - self.t_telemetria, 3) if fresca else None,
                "enlace": self.enlace()}

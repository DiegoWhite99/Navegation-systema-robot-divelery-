"""Unir la Orin a una red WiFi desde Ajustes de la consola (/sistema/wifi/...). Sin ROS ni sudo
(NetworkManager lo permite por polkit).

Conectar corta la conexión del navegador, así que corre en un hilo y se consulta con estado(). Antes
frena el robot. Una red nueva se prueba con un perfil temporal: si no conecta, se borra y se vuelve a la
red anterior; una clave mala no daña lo guardado. La clave nunca se escribe en el registro ni se devuelve."""
import json
import re
import subprocess
import threading
import time
import urllib.request

import consola_sistema as cs

ESPERA_S = 40
_lock = threading.Lock()
_estado = {"fase": "libre", "ssid": None, "texto": "", "ip": None, "t": 0.0}


def _nmcli(*args, timeout=15):
    try:
        r = subprocess.run(("nmcli",) + args, capture_output=True, text=True, timeout=timeout)
        return r.returncode == 0, r.stdout.strip(), r.stderr.strip()
    except (OSError, subprocess.SubprocessError) as e:
        return False, "", type(e).__name__      # sin el comando: podría llevar la clave


def _iface():
    return cs.leer_conf().get("IFACE_WIFI", "wlP1p1s0")


def _guardadas():
    """{ssid: uuid} de las WiFi guardadas para la WiFi interna (sin el hotspot del robot)."""
    hotspot, salida = cs.leer_conf().get("AP_CON", ""), {}
    _, lista, _ = _nmcli("-t", "-f", "UUID,TYPE,NAME", "con", "show")
    for linea in lista.splitlines():
        c = cs._partir_nmcli(linea)
        if len(c) >= 3 and c[1] == "802-11-wireless" and c[2] != hotspot:
            _, ssid, _ = _nmcli("-e", "no", "-g", "802-11-wireless.ssid", "con", "show", "uuid", c[0])
            if ssid:
                salida[ssid] = c[0]
    return salida


def _uuid_activo(iface):
    _, u, _ = _nmcli("-g", "GENERAL.CON-UUID", "dev", "show", iface)
    return u if re.fullmatch(r"[0-9a-f-]{36}", u) else None


def estado():
    with _lock:
        return dict(_estado)


def _poner(**k):
    with _lock:
        _estado.update(k, t=time.time())


def buscar():
    """Escanea de verdad (tarda unos segundos) y da las redes visibles."""
    _nmcli("dev", "wifi", "list", "ifname", _iface(), "--rescan", "yes", timeout=20)
    r = cs.redes_wifi()
    guardadas, hotspot = _guardadas(), cs.leer_conf().get("AP_SSID")
    r["redes"] = [dict(x, guardada=x["ssid"] in guardadas, empresa="802.1X" in x["seguridad"])
                  for x in r["redes"] if x["ssid"] != hotspot]
    return dict(r, ok=True)


def conectar(ssid, clave="", oculta=False):
    """Empieza a conectar. Devuelve el error, o None si arrancó."""
    if not isinstance(ssid, str) or not 1 <= len(ssid.encode()) <= 32 or not ssid.isprintable():
        return "El nombre de la red no es válido."
    clave = clave if isinstance(clave, str) else ""
    if clave and not (8 <= len(clave) <= 63 and clave.isprintable() or re.fullmatch(r"[0-9a-fA-F]{64}", clave)):
        return "La clave de una WiFi tiene entre 8 y 63 caracteres."
    vista = next((x for x in cs.redes_wifi()["redes"] if x["ssid"] == ssid), None)
    seguridad = vista["seguridad"] if vista else ("WPA2" if clave else "abierta")
    if not vista and not oculta:
        return "Esa red ya no se ve. Busca otra vez."
    if "802.1X" in seguridad:
        return "Esa red pide usuario y clave (empresarial): desde aquí solo se unen redes con clave normal o abiertas."
    uuid = _guardadas().get(ssid)
    if seguridad != "abierta" and not clave and not uuid:
        return "Esa red pide clave."
    with _lock:
        if _estado["fase"] == "conectando":
            return "Ya estoy conectando a una red: espera."
        _estado.update(fase="conectando", ssid=ssid, texto=f"Conectando a «{ssid}»…", ip=None, t=time.time())
    threading.Thread(target=_trabajo, args=(ssid, clave, bool(oculta), seguridad, uuid), daemon=True).start()
    return None


def _frenar():
    try:
        puerto = cs.leer_conf().get("PUERTO_WEB", "6395")
        urllib.request.urlopen(urllib.request.Request(
            f"http://127.0.0.1:{puerto}/api/parar", json.dumps({}).encode(),
            {"Content-Type": "application/json"}), timeout=2).read()
    except (OSError, ValueError):
        pass                                    # sin robot-web no hay quien mueva el robot


def _trabajo(ssid, clave, oculta, seguridad, uuid):
    iface = _iface()
    previa, temporal = _uuid_activo(iface), None
    try:
        time.sleep(1.0)                         # que la respuesta alcance a llegar al navegador
        _frenar()
        if clave or not uuid:
            temporal = f"{ssid} (nueva)"
            _nmcli("con", "delete", "id", temporal)
            args = ["con", "add", "type", "wifi", "ifname", iface, "con-name", temporal, "ssid", ssid,
                    "connection.autoconnect", "no"]
            if oculta:
                args += ["802-11-wireless.hidden", "yes"]
            if clave:
                solo_wpa3 = "WPA3" in seguridad and "WPA2" not in seguridad and "WPA1" not in seguridad
                args += ["wifi-sec.key-mgmt", "sae" if solo_wpa3 else "wpa-psk", "wifi-sec.psk", clave]
            bien, _, error = _nmcli(*args)
            if bien:
                bien, _, error = _nmcli("-w", str(ESPERA_S), "con", "up", "id", temporal, "ifname", iface,
                                        timeout=ESPERA_S + 10)
        else:
            bien, _, error = _nmcli("-w", str(ESPERA_S), "con", "up", "uuid", uuid, "ifname", iface,
                                    timeout=ESPERA_S + 10)
        if bien:
            if temporal:
                if uuid:
                    _nmcli("con", "delete", "uuid", uuid)          # la guardada con ese nombre se reemplaza
                _nmcli("con", "modify", "id", temporal, "connection.id", ssid, "connection.autoconnect", "yes",
                       "connection.autoconnect-priority", "100")
            ip = cs._ip(iface)
            _poner(fase="ok", ip=ip, texto=f"Conectado a «{ssid}»" + (f" con la IP {ip}." if ip else "."))
            print(f"WiFi: conectado a «{ssid}» ({ip}).", flush=True)
            return
        if temporal:
            _nmcli("con", "delete", "id", temporal)
        porque = ("la clave no es correcta" if re.search(r"[Ss]ecrets|password|802-1[1x].*supplicant", error)
                  else "no respondió (señal débil o clave incorrecta)")
        volvio = False
        if previa:
            for _ in range(3):
                volvio, _, _ = _nmcli("-w", str(ESPERA_S), "con", "up", "uuid", previa, "ifname", iface,
                                      timeout=ESPERA_S + 10)
                if volvio:
                    break
                time.sleep(3)
        _poner(fase="error", ip=cs._ip(iface), texto=f"No pude unirme a «{ssid}»: {porque}. "
               + ("Volví a la red anterior." if volvio else "No había una red anterior a la cual volver."
                  if not previa else "Tampoco pude volver a la red anterior."))
        print(f"WiFi: falló «{ssid}»; volvió a la anterior: {volvio}.", flush=True)
    except Exception as e:  # noqa: BLE001  (el hilo nunca debe quedarse en «conectando»)
        _poner(fase="error", texto=f"Falló la conexión ({type(e).__name__}).")

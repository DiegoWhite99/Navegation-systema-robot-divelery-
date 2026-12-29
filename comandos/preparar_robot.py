#!/usr/bin/env python3
"""Preparar el Robot Delivery para pruebas autónomas.

Asume que los motores y los sensores Hall ya están conectados y el robot está colgado en el aire.
El script revisa, prepara, compila el firmware, calibra y da el veredicto final. Cada paso se
detiene para que el usuario confirme antes de continuar.

Se invoca desde la skill /preparar-robot o directamente:
    python3 ~/Documents/ROS/comandos/preparar_robot.py
"""
import json
import os
import shutil
import subprocess
import sys
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
CONF_DIR = os.path.expanduser("~/.config/robot_delivery")
CONF = os.environ.get("ROBOT_CONF", os.path.join(CONF_DIR, "robot.conf"))
CALIBRACION_JSON = os.path.join(os.path.dirname(CONF), "calibracion.json")
FIRMWARE_DIR = os.path.join(RAIZ, "esp32", "robot_delivery")
FIRMWARE = os.path.join(FIRMWARE_DIR, "robot_delivery.ino")
CARGAR = os.path.join(RAIZ, "esp32", "cargar_esp32.sh")
CALIBRATION = os.path.join(AQUI, "calibration")
PUERTO_WEB = int(os.environ.get("ROBOT_WEB_PUERTO", "6395"))

VERDE = "\033[32m"
ROJO = "\033[31m"
AMARILLO = "\033[33m"
NEGRITA = "\033[1m"
RESET = "\033[0m"


def leer_conf():
    datos = {}
    try:
        with open(CONF, encoding="utf-8") as f:
            for linea in f:
                linea = linea.strip()
                if "=" in linea and not linea.startswith("#"):
                    k, v = linea.split("=", 1)
                    datos[k.strip()] = v.strip().strip('"').strip("'")
    except OSError:
        pass
    return datos


def titulo(texto):
    print(f"\n{NEGRITA}{'=' * 60}{RESET}")
    print(f"{NEGRITA}  {texto}{RESET}")
    print(f"{NEGRITA}{'=' * 60}{RESET}\n")


def ok(nombre, detalle=""):
    print(f"  {VERDE}✓{RESET} {nombre}  {detalle}")


def mal(nombre, detalle="", consejo=""):
    print(f"  {ROJO}✗{RESET} {nombre}  {detalle}")
    if consejo:
        print(f"    → {consejo}")


def aviso(nombre, detalle="", consejo=""):
    print(f"  {AMARILLO}!{RESET} {nombre}  {detalle}")
    if consejo:
        print(f"    → {consejo}")


def esperar(mensaje="Pulsa Enter para continuar (Ctrl+C para salir)"):
    try:
        input(f"\n{NEGRITA}{mensaje}{RESET}\n")
    except (KeyboardInterrupt, EOFError):
        print("\nAbortado por el usuario.")
        sys.exit(1)


def ejecutar(cmd, capturar=True, timeout=30):
    try:
        r = subprocess.run(cmd, shell=True, capture_output=capturar, text=True, timeout=timeout)
        return r.returncode, r.stdout.strip() if capturar else "", r.stderr.strip() if capturar else ""
    except subprocess.TimeoutExpired:
        return 1, "", "timeout"


def api(ruta, metodo="GET", datos=None):
    import urllib.request
    url = f"http://127.0.0.1:{PUERTO_WEB}{ruta}"
    body = json.dumps(datos).encode() if datos else None
    req = urllib.request.Request(url, data=body, method=metodo)
    if body:
        req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return json.loads(r.read())
    except Exception:
        return None


# ── Paso 1: Revisar y mostrar ──────────────────────────────────────────────

def paso_revisar():
    titulo("PASO 1 · Revisar y mostrar")
    conf = leer_conf()
    problemas = []

    # Red
    ret, red, _ = ejecutar("nmcli -t -f NAME connection show --active 2>/dev/null | head -1")
    ret2, ip, _ = ejecutar("ip -4 -br addr show dev wlP1p1s0 2>/dev/null | awk '{print $3}'")
    if red:
        ok("Red", f"{red} · {ip}")
        if "robotica" not in red.lower():
            aviso("Red", f"conectado a «{red}», no a Robotica")
    else:
        mal("Red", "sin WiFi conectada")
        problemas.append("sin WiFi")

    # Consola
    puerto_consola = conf.get("PANEL_URL_PUERTO", "6080")
    ip_limpia = ip.split("/")[0] if ip else "IP-del-robot"
    url_consola = f"http://{ip_limpia}:{puerto_consola}"
    print(f"\n  {NEGRITA}Consola:{RESET} {url_consola}\n")

    # Energía
    ret, modo, _ = ejecutar("nvpmodel -q 2>/dev/null | sed -n 's/NV Power Mode: //p'")
    if modo == "15W":
        ok("Energía", "modo 15 W")
    else:
        mal("Energía", f"modo {modo or '?'}", "sudo nvpmodel -m 0")
        problemas.append("no está en 15 W")

    # RAM
    ret, ram, _ = ejecutar("awk '/MemAvailable/{printf \"%.1f\",$2/1048576}' /proc/meminfo")
    ok("RAM libre", f"{ram} GB")

    # Servicios
    for srv, nombre in [("robot-web", "Motores (API)"), ("robot-panel-url", "Consola web")]:
        ret, _, _ = ejecutar(f"systemctl is-active --quiet {srv} 2>/dev/null; echo $?")
        # ejecutar con shell devuelve el código del echo
        ret2, estado, _ = ejecutar(f"systemctl is-active {srv} 2>/dev/null")
        if estado == "active":
            ok(nombre, "encendido")
        else:
            mal(nombre, "apagado")
            problemas.append(f"{srv} apagado")

    for srv in ["robot-mapeo"]:
        ret, estado, _ = ejecutar(f"systemctl --user is-active {srv} 2>/dev/null")
        if estado == "active":
            ok("Mapeo (servicio)", "encendido")
        else:
            aviso("Mapeo (servicio)", "apagado")

    # Transporte ESP32
    transporte = conf.get("ESP_TRANSPORTE", "wifi")
    if transporte == "cable":
        ok("ESP32 transporte", "por cable USB")
    else:
        aviso("ESP32 transporte", f"por {transporte}", "para el firmware único, cambiar a cable en robot.conf")
        problemas.append("ESP32 no está por cable")

    # ESP32 vía API
    m = api("/api/motores")
    if m and m.get("conectada"):
        ok("ESP32", f"conectada · firmware {(m.get('enlace') or {}).get('firmware', '?')}")
        tele = m.get("telemetria") or {}
        if tele.get("imuOk"):
            ok("IMU", "responde")
        else:
            mal("IMU", "no responde")
            problemas.append("IMU sin respuesta")
        if tele.get("okIzq"):
            ok("Hall izq.", f"señal válida ({tele.get('rawIzq', '?')})")
        else:
            mal("Hall izq.", f"señal inválida ({tele.get('rawIzq', '?')})")
            problemas.append("Hall izquierdo mal")
        if tele.get("okDer"):
            ok("Hall der.", f"señal válida ({tele.get('rawDer', '?')})")
        else:
            mal("Hall der.", f"señal inválida ({tele.get('rawDer', '?')})")
            problemas.append("Hall derecho mal")
    elif m:
        mal("ESP32", m.get("error", "sin conexión"))
        problemas.append("ESP32 sin conexión")
    else:
        mal("ESP32", "no puedo preguntar (servidor web apagado)")
        problemas.append("servidor web apagado")

    # Cámara
    ret, lsusb, _ = ejecutar("lsusb 2>/dev/null")
    if "2bc5:" in (lsusb or "").lower():
        ok("Cámara", "Orbbec conectada")
    else:
        aviso("Cámara", "Orbbec no detectada", "conéctala a un USB 3 (azul)")

    # LIDAR
    ret, lidar, _ = ejecutar("ls /dev/serial/by-id/ 2>/dev/null | grep -iE 'silicon_labs|cp210' | head -1")
    if lidar:
        ok("LIDAR", "conectado")
    else:
        aviso("LIDAR", "no conectado (para mapeo 2D)")

    # Firmware único
    if os.path.isfile(FIRMWARE):
        ok("Firmware único", os.path.relpath(FIRMWARE, RAIZ))
    else:
        mal("Firmware único", "no existe todavía", "hay que crearlo (Fase 1 del plan)")
        problemas.append("firmware único no existe")

    if problemas:
        print(f"\n  {ROJO}Problemas:{RESET} {', '.join(problemas)}")
    else:
        print(f"\n  {VERDE}Todo en orden.{RESET}")

    return problemas


# ── Paso 2: Preparar ───────────────────────────────────────────────────────

def paso_preparar():
    titulo("PASO 2 · Preparar")
    conf = leer_conf()
    comandos_sudo = []

    # robot-web
    ret, estado, _ = ejecutar("systemctl is-active robot-web 2>/dev/null")
    if estado != "active":
        comandos_sudo.append("sudo systemctl start robot-web")

    # Modo energía
    ret, modo, _ = ejecutar("nvpmodel -q 2>/dev/null | sed -n 's/NV Power Mode: //p'")
    if modo != "15W":
        comandos_sudo.append("sudo nvpmodel -m 0")

    # Transporte
    if conf.get("ESP_TRANSPORTE") != "cable":
        print(f"  {AMARILLO}!{RESET} robot.conf dice ESP_TRANSPORTE={conf.get('ESP_TRANSPORTE', '?')}")
        print(f"    El firmware único va por cable. Cambia ESP_TRANSPORTE=cable en robot.conf")
        print(f"    y reinicia robot-web: sudo systemctl restart robot-web")

    if comandos_sudo:
        print(f"\n  Ejecuta estos comandos (necesitan sudo):\n")
        for cmd in comandos_sudo:
            print(f"    {cmd}")
        esperar("Ejecuta los comandos de arriba y pulsa Enter")
    else:
        ok("Preparación", "todo listo, nada que hacer")


# ── Paso 3: Inyectar el código ─────────────────────────────────────────────

def paso_inyectar():
    titulo("PASO 3 · Inyectar el código (compilar y cargar)")

    if not os.path.isfile(FIRMWARE):
        mal("Firmware", f"{FIRMWARE} no existe")
        print("  Hay que crear el firmware único primero (Fase 1 del plan).")
        return False

    # Compilar
    print("  Compilando el firmware...")
    ret, salida, error = ejecutar(f"cd {os.path.dirname(CARGAR)} && bash cargar_esp32.sh compilar", timeout=120)
    if ret == 0:
        ok("Compilación", "exitosa")
    else:
        mal("Compilación", "falló")
        for linea in (error or salida or "").split("\n")[-5:]:
            if linea.strip():
                print(f"    {linea.strip()}")
        return False

    # Cargar: lo hace el usuario porque necesita sudo
    print(f"\n  El firmware compiló. Para cargarlo en la ESP32 (con las ruedas en el aire):")
    print(f"\n    cd {os.path.dirname(CARGAR)} && sudo bash cargar_esp32.sh\n")
    print(f"  Esto detiene y reinicia robot-web automáticamente.")
    esperar("Carga el firmware y pulsa Enter cuando termine")

    # Verificar que la placa responde con el firmware nuevo
    time.sleep(2)
    m = api("/api/motores")
    if m and m.get("conectada"):
        fw = (m.get("enlace") or {}).get("firmware", "?")
        ok("Firmware cargado", f"ESP32 responde, firmware {fw}")
        return True
    else:
        aviso("Verificación", "la ESP32 no responde todavía", "espera unos segundos y revisa con: calibration")
        return True


# ── Paso 4: Calibrar ───────────────────────────────────────────────────────

def paso_calibrar():
    titulo("PASO 4 · Calibrar")

    # Revisión general
    print("  Corriendo calibration (solo mira)...\n")
    ret, _, _ = ejecutar(f"bash {CALIBRATION}", capturar=False, timeout=30)

    # Prueba de ruedas vía la API
    print(f"\n  Prueba de ruedas (20 %, ruedas en el aire)...")
    r = api("/api/calibracion?revisar=0")
    if r is None:
        mal("Calibración", "no puedo conectar con robot-web")
        return False

    # La prueba de ruedas se pide por POST
    r = api("/api/calibracion/ruedas", "POST", {"en_el_aire": True})
    if r is None:
        mal("Ruedas", "no hay respuesta de la API de calibración")
        return False
    if r.get("error"):
        mal("Ruedas", r["error"])
        return False

    ok("Prueba de ruedas", "terminada")

    # Leer resultado
    try:
        with open(CALIBRACION_JSON, encoding="utf-8") as f:
            cal = json.load(f)
    except (OSError, json.JSONDecodeError):
        cal = {}

    ruedas = cal.get("ruedas") or {}
    nota = ruedas.get("nota_conjunto", "?")
    nivel = ruedas.get("nivel", "?")
    print(f"  Nota: {nota} · Nivel: {nivel}")

    if nivel == "mal":
        mal("Ruedas", f"nota {nota}", "revisa los cables de los motores y sensores Hall")

    # Enlace
    print(f"\n  Midiendo el enlace con la ESP32 (15 s)...")
    r = api("/api/calibracion/enlace", "POST", {})
    if r and not r.get("error"):
        ok("Enlace", "medición iniciada")
        time.sleep(16)
        r = api("/api/calibracion/enlace")
        if r:
            estado = r.get("veredicto", {}).get("nivel", "?")
            texto = r.get("veredicto", {}).get("texto", "")
            if estado == "ok":
                ok("Enlace", texto[:80])
            elif estado == "aviso":
                aviso("Enlace", texto[:80])
            else:
                mal("Enlace", texto[:80])
    else:
        aviso("Enlace", "no se pudo medir", "prueba con: prueba_enlace 15")

    # IMU
    r = api("/api/calibracion/imu", "POST", {})
    if r and not r.get("error"):
        ok("IMU", "calibrada")
    else:
        aviso("IMU", "no se pudo calibrar", str(r.get("error", "")) if r else "sin respuesta")

    return True


# ── Paso 5: Veredicto ──────────────────────────────────────────────────────

def paso_veredicto():
    titulo("PASO 5 · Veredicto")

    pendientes = []

    # Leer calibración
    try:
        with open(CALIBRACION_JSON, encoding="utf-8") as f:
            cal = json.load(f)
    except (OSError, json.JSONDecodeError):
        cal = {}

    ruedas = cal.get("ruedas") or {}
    enlace = cal.get("enlace") or {}
    imu = cal.get("imu") or {}

    nota = ruedas.get("nota_conjunto", "?")
    if nota in ("A", "B"):
        ok("Ruedas", f"nota {nota}")
    elif nota in ("C", "D"):
        aviso("Ruedas", f"nota {nota}", "revisa los cables")
        pendientes.append(f"ruedas nota {nota}")
    else:
        mal("Ruedas", f"nota {nota}")
        pendientes.append(f"ruedas nota {nota}: hay que corregir antes de bajar al piso")

    enlace_nivel = (enlace.get("veredicto") or {}).get("nivel", "?")
    if enlace_nivel == "ok":
        ok("Enlace", "cumple")
    else:
        aviso("Enlace", enlace_nivel)
        pendientes.append(f"enlace {enlace_nivel}")

    if imu.get("ok"):
        ok("IMU", "calibrada")
    else:
        pendientes.append("IMU sin calibrar")

    # ESP32 conectada
    m = api("/api/motores")
    if m and m.get("conectada"):
        ok("ESP32", "conectada")
    else:
        mal("ESP32", "sin conexión")
        pendientes.append("ESP32 sin conexión")

    # Firmware único
    if os.path.isfile(FIRMWARE):
        ok("Firmware", "existe")
    else:
        mal("Firmware", "no existe")
        pendientes.append("firmware único no existe")

    print()
    if not pendientes:
        print(f"  {VERDE}{NEGRITA}¡Listo! Hagamos pruebas en tierra.{RESET}")
        print(f"  Baja el robot del aire y prueba un tramo corto desde la consola.")
    else:
        print(f"  {AMARILLO}{NEGRITA}Todavía falta:{RESET}")
        for p in pendientes:
            print(f"    - {p}")

    return not pendientes


# ── Principal ───────────────────────────────────────────────────────────────

def main():
    print(f"\n{NEGRITA}ROBOT DELIVERY · Preparar para pruebas autónomas{RESET}")
    print(f"  {time.strftime('%d/%m/%Y %H:%M')}")
    print(f"  Reglas: ruedas en el aire, PWM ≤ 744, sudo lo ejecutas tú.\n")

    problemas = paso_revisar()
    esperar("Paso 1 terminado. Pulsa Enter para continuar con la preparación")

    paso_preparar()
    esperar("Paso 2 terminado. Pulsa Enter para compilar y cargar el firmware")

    if paso_inyectar():
        esperar("Paso 3 terminado. Pulsa Enter para calibrar")
    else:
        print("  Corrige los errores y vuelve a correr el script.")
        sys.exit(1)

    paso_calibrar()
    esperar("Paso 4 terminado. Pulsa Enter para ver el veredicto")

    listo = paso_veredicto()
    sys.exit(0 if listo else 1)


if __name__ == "__main__":
    main()

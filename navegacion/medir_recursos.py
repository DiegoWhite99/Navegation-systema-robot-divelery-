#!/usr/bin/env python3
"""Mide la CPU y la RAM de un grupo de procesos (por patrones de su línea de comandos).

  m = Medidor({"slam_toolbox": "async_slam_toolbox_node", "icp": "icp_odometry"})
  m.muestra()  # llamar cada 1-2 s
  m.resumen()  # {nombre: {"cpu_media": %, "cpu_max": %, "ram_mb": PSS máx}, ..., "total": {...}}
CPU en % de UN núcleo (la Orin tiene 6: 600 % = todo). RAM = PSS (lo que de verdad ocupa cada
proceso, repartiendo lo compartido), con RSS de respaldo si no se puede leer smaps_rollup.
También anota la RAM disponible del sistema (MemAvailable) en cada muestra.
"""
import os
import time

HZ = os.sysconf("SC_CLK_TCK")


def _cmdline(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            return f.read().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
        return ""


def _sesion(pid):
    try:
        with open(f"/proc/{pid}/stat") as f:
            return int(f.read().rsplit(")", 1)[1].split()[3])
    except (OSError, IndexError, ValueError):
        return None


def _cpu_ticks(pid):
    try:
        with open(f"/proc/{pid}/stat") as f:
            campos = f.read().rsplit(")", 1)[1].split()
        return int(campos[11]) + int(campos[12])    # utime + stime
    except (OSError, IndexError, ValueError):
        return None


def _ram_mb(pid):
    try:
        with open(f"/proc/{pid}/smaps_rollup") as f:
            for linea in f:
                if linea.startswith("Pss:"):
                    return int(linea.split()[1]) / 1024
    except OSError:
        pass
    try:
        with open(f"/proc/{pid}/status") as f:
            for linea in f:
                if linea.startswith("VmRSS:"):
                    return int(linea.split()[1]) / 1024
    except OSError:
        pass
    return 0.0


def ram_disponible_mb():
    with open("/proc/meminfo") as f:
        for linea in f:
            if linea.startswith("MemAvailable:"):
                return int(linea.split()[1]) / 1024
    return 0.0


class Medidor:
    def __init__(self, patrones, sesiones=None):
        self.patrones = dict(patrones)      # nombre -> texto que aparece en la línea de comandos
        self.sesiones = sesiones            # si se da: solo procesos de esas sesiones (setsid)
        self.previo = {}                    # pid -> (ticks, t)
        self.datos = {n: {"cpu": [], "ram": []} for n in self.patrones}
        self.disponible = []
        self.yo = os.getpid()

    def _pids(self):
        grupos = {n: [] for n in self.patrones}
        for nombre in os.listdir("/proc"):
            if not nombre.isdigit() or int(nombre) == self.yo:
                continue
            if self.sesiones is not None and _sesion(nombre) not in self.sesiones:
                continue
            linea = _cmdline(nombre)
            for n, patron in self.patrones.items():
                if patron in linea and "medir_recursos" not in linea:
                    grupos[n].append(int(nombre))
                    break
        return grupos

    def muestra(self):
        ahora = time.monotonic()
        for n, pids in self._pids().items():
            cpu = ram = 0.0
            for pid in pids:
                ticks = _cpu_ticks(pid)
                if ticks is None:
                    continue
                if pid in self.previo:
                    t0, a0 = self.previo[pid]
                    if ahora > a0:
                        cpu += (ticks - t0) / HZ / (ahora - a0) * 100
                self.previo[pid] = (ticks, ahora)
                ram += _ram_mb(pid)
            if pids:
                self.datos[n]["cpu"].append(cpu)
                self.datos[n]["ram"].append(ram)
        self.disponible.append(ram_disponible_mb())

    def resumen(self, saltar=2):
        """Promedio de CPU sin las primeras `saltar` muestras (arranque) y RAM máxima."""
        out, cpu_t, ram_t = {}, 0.0, 0.0
        for n, d in self.datos.items():
            cpu = d["cpu"][saltar:] or d["cpu"]
            if not cpu:
                continue
            fila = {"cpu_media": round(sum(cpu) / len(cpu), 1), "cpu_max": round(max(cpu), 1),
                    "ram_mb": round(max(d["ram"]), 0)}
            out[n] = fila
            cpu_t += fila["cpu_media"]
            ram_t += fila["ram_mb"]
        out["total"] = {"cpu_media": round(cpu_t, 1), "ram_mb": round(ram_t, 0)}
        if self.disponible:
            out["ram_libre_min_mb"] = round(min(self.disponible), 0)
        return out

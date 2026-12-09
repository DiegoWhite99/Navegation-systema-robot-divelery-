#!/usr/bin/env python3
"""Prueba la firma del firmware (robot_motores/firma_hmac.h) en la Orin, sin la placa: compila el
mismo código C con gcc y lo compara con hmac/hashlib de Python. Vectores del RFC 4231, claves
largas (> 64 bytes), mensajes de 0 a 300 bytes y la firma corta del protocolo, ~1 s.
    python3 esp32/probar_firma.py
"""
import hashlib
import hmac
import os
import random
import subprocess
import sys
import tempfile

AQUI = os.path.dirname(os.path.abspath(__file__))
CABECERA = os.path.join(AQUI, "robot_motores", "firma_hmac.h")
PRUEBA_C = r"""
#include <stdio.h>
#include "firma_hmac.h"
static int hex2(const char* h, uint8_t* out) {
  int n = 0;
  for (; h[0] && h[1] && h[0] != ' ' && h[0] != '\n'; h += 2) { unsigned v; sscanf(h, "%2x", &v); out[n++] = v; }
  return n;
}
int main(void) {
  static char linea[8192]; static uint8_t clave[1024], datos[2048]; uint8_t mac[32]; char corta[17];
  while (fgets(linea, sizeof linea, stdin)) {
    char* esp = linea; while (*esp && *esp != ' ') esp++;
    if (!*esp) continue;
    *esp = 0;
    int nc = (linea[0] == '-') ? 0 : hex2(linea, clave);
    int nd = (esp[1] == '-') ? 0 : hex2(esp + 1, datos);
    hmac_sha256(clave, nc, datos, nd, mac);
    for (int i = 0; i < 32; i++) printf("%02x", mac[i]);
    firma_corta(clave, nc, (const char*)datos, nd, corta);
    printf(" %s %d\n", corta, firmas_iguales(corta, corta));
  }
  return 0;
}
"""

RFC4231 = [   # (clave, datos, HMAC-SHA256 completo)
    (bytes([0x0b] * 20), b"Hi There",
     "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7"),
    (b"Jefe", b"what do ya want for nothing?",
     "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"),
    (bytes([0xaa] * 20), bytes([0xdd] * 50),
     "773ea91e36800e46854db8ebd09181a72959098b3ef8c122d9635514ced565fe"),
    (bytes(range(1, 26)), bytes([0xcd] * 50),
     "82558a389a443c0ea4cc819899f2083a85f0faa3e578f8077a2e3ff46729665b"),
    (bytes([0xaa] * 131), b"Test Using Larger Than Block-Size Key - Hash Key First",
     "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"),
    (bytes([0xaa] * 131), b"This is a test using a larger than block-size key and a larger than block-size data."
     b" The key needs to be hashed before being used by the HMAC algorithm.",
     "9b09ffa71b942fcb27635fbcd5b0e944bfdc63644f0713938a7f51535c3a35e2"),
]


def main():
    with tempfile.TemporaryDirectory() as tmp:
        fuente = os.path.join(tmp, "prueba.c")
        binario = os.path.join(tmp, "prueba")
        open(fuente, "w").write(PRUEBA_C)
        r = subprocess.run(["gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror=implicit-function-declaration",
                            "-I", os.path.dirname(CABECERA), fuente, "-o", binario], capture_output=True, text=True)
        if r.returncode:
            print(r.stderr)
            sys.exit("✗ firma_hmac.h no compila con gcc")
        casos = [(c, d, esperado) for c, d, esperado in RFC4231]
        rnd = random.Random(4231)
        for n in list(range(0, 130)) + [rnd.randrange(130, 1500) for _ in range(60)]:
            clave = bytes(rnd.randrange(256) for _ in range(rnd.choice([1, 16, 32, 63, 64, 65, 100, 200])))
            datos = bytes(rnd.randrange(256) for _ in range(n))
            casos.append((clave, datos, None))
        # el texto que firma el protocolo: "O <sesión> <línea>" / "R <sesión> <línea>"
        clave_proto = bytes.fromhex("8f" * 32)
        for t in ("O 0123456789abcdef CTRL FWD 35 s812", "R 0123456789abcdef OK STOP s9",
                  'R 00000000ffffffff {"seq":"s5","modo":"STOP","ult":5}'):
            casos.append((clave_proto, t.encode(), None))
        entrada = "".join(f"{c.hex() or '-'} {d.hex() or '-'}\n" for c, d, _ in casos)
        salida = subprocess.run([binario], input=entrada, capture_output=True, text=True).stdout.splitlines()
    ok = len(salida) == len(casos)
    malos = 0
    for i, ((clave, datos, esperado), linea) in enumerate(zip(casos, salida)):
        completo, corta, iguales = linea.split()
        py = hmac.new(clave, datos, hashlib.sha256).hexdigest()
        bien = completo == py and corta == py[:16] and iguales == "1" and (esperado is None or esperado == py)
        if not bien:
            malos += 1
            if malos <= 5:
                print(f"  ✗ caso {i}: clave {len(clave)} B, datos {len(datos)} B → C {completo[:16]}… Python {py[:16]}…")
    n_rfc = len(RFC4231)
    print(f"  {'✓' if ok and not malos else '✗'} HMAC-SHA256 en C = Python: {len(casos) - malos}/{len(casos)} casos "
          f"({n_rfc} del RFC 4231, claves de 1 a 200 bytes, mensajes de 0 a 1500 bytes)")
    sys.exit(0 if ok and not malos else 1)


if __name__ == "__main__":
    main()

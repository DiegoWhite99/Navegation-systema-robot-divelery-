// HMAC-SHA256 propio, en C simple: firma las órdenes entre la Orin y la ESP32 sin depender de la
// versión de mbedtls que traiga el soporte ESP32 de Arduino. Se prueba en la Orin (gcc) contra
// hashlib/hmac de Python: esp32/probar_firma.py (vectores del RFC 4231 y casos al azar).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
  uint32_t h[8];
  uint64_t largo;      // bytes agregados
  uint8_t buf[64];
  size_t n;            // bytes en buf
} Sha256;

static const uint32_t SHA256_K[64] = {
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

#define SHA256_ROTR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

static void sha256_bloque(Sha256* s, const uint8_t* p) {
  uint32_t w[64];
  for (int i = 0; i < 16; i++)
    w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) | ((uint32_t)p[4 * i + 2] << 8) | p[4 * i + 3];
  for (int i = 16; i < 64; i++) {
    uint32_t s0 = SHA256_ROTR(w[i - 15], 7) ^ SHA256_ROTR(w[i - 15], 18) ^ (w[i - 15] >> 3);
    uint32_t s1 = SHA256_ROTR(w[i - 2], 17) ^ SHA256_ROTR(w[i - 2], 19) ^ (w[i - 2] >> 10);
    w[i] = w[i - 16] + s0 + w[i - 7] + s1;
  }
  uint32_t a = s->h[0], b = s->h[1], c = s->h[2], d = s->h[3];
  uint32_t e = s->h[4], f = s->h[5], g = s->h[6], h = s->h[7];
  for (int i = 0; i < 64; i++) {
    uint32_t t1 = h + (SHA256_ROTR(e, 6) ^ SHA256_ROTR(e, 11) ^ SHA256_ROTR(e, 25)) + ((e & f) ^ (~e & g))
                  + SHA256_K[i] + w[i];
    uint32_t t2 = (SHA256_ROTR(a, 2) ^ SHA256_ROTR(a, 13) ^ SHA256_ROTR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
    h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
  }
  s->h[0] += a; s->h[1] += b; s->h[2] += c; s->h[3] += d;
  s->h[4] += e; s->h[5] += f; s->h[6] += g; s->h[7] += h;
}

static void sha256_inicio(Sha256* s) {
  static const uint32_t H0[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  memcpy(s->h, H0, sizeof(H0));
  s->largo = 0;
  s->n = 0;
}

static void sha256_agregar(Sha256* s, const uint8_t* d, size_t n) {
  s->largo += n;
  while (n > 0) {
    size_t k = 64 - s->n;
    if (k > n) k = n;
    memcpy(s->buf + s->n, d, k);
    s->n += k; d += k; n -= k;
    if (s->n == 64) { sha256_bloque(s, s->buf); s->n = 0; }
  }
}

static void sha256_fin(Sha256* s, uint8_t salida[32]) {
  uint64_t bits = s->largo * 8;
  s->buf[s->n++] = 0x80;
  if (s->n > 56) {
    while (s->n < 64) s->buf[s->n++] = 0;
    sha256_bloque(s, s->buf);
    s->n = 0;
  }
  while (s->n < 56) s->buf[s->n++] = 0;
  for (int i = 7; i >= 0; i--) s->buf[s->n++] = (uint8_t)(bits >> (8 * i));
  sha256_bloque(s, s->buf);
  for (int i = 0; i < 8; i++) {
    salida[4 * i] = (uint8_t)(s->h[i] >> 24);
    salida[4 * i + 1] = (uint8_t)(s->h[i] >> 16);
    salida[4 * i + 2] = (uint8_t)(s->h[i] >> 8);
    salida[4 * i + 3] = (uint8_t)s->h[i];
  }
}

static void hmac_sha256(const uint8_t* clave, size_t largoClave, const uint8_t* datos, size_t n,
                        uint8_t salida[32]) {
  uint8_t k[64], relleno[64], interno[32];
  Sha256 s;
  memset(k, 0, sizeof(k));
  if (largoClave > 64) {
    sha256_inicio(&s);
    sha256_agregar(&s, clave, largoClave);
    sha256_fin(&s, k);
  } else {
    memcpy(k, clave, largoClave);
  }
  for (int i = 0; i < 64; i++) relleno[i] = k[i] ^ 0x36;
  sha256_inicio(&s);
  sha256_agregar(&s, relleno, 64);
  sha256_agregar(&s, datos, n);
  sha256_fin(&s, interno);
  for (int i = 0; i < 64; i++) relleno[i] = k[i] ^ 0x5c;
  sha256_inicio(&s);
  sha256_agregar(&s, relleno, 64);
  sha256_agregar(&s, interno, 32);
  sha256_fin(&s, salida);
}

// Firma corta del protocolo: los primeros 8 bytes del HMAC, en 16 letras hex minúsculas (+ '\0').
static void firma_corta(const uint8_t* clave, size_t largoClave, const char* texto, size_t n, char salida[17]) {
  static const char DIGITOS_HEX[] = "0123456789abcdef";
  uint8_t mac[32];
  hmac_sha256(clave, largoClave, (const uint8_t*)texto, n, mac);
  for (int i = 0; i < 8; i++) {
    salida[2 * i] = DIGITOS_HEX[mac[i] >> 4];
    salida[2 * i + 1] = DIGITOS_HEX[mac[i] & 15];
  }
  salida[16] = 0;
}

// Compara dos firmas de 16 letras sin cortar en la primera diferencia (no deja medir cuánto acertó).
static int firmas_iguales(const char* a, const char* b) {
  uint8_t d = 0;
  for (int i = 0; i < 16; i++) d |= (uint8_t)(a[i] ^ b[i]);
  return d == 0;
}

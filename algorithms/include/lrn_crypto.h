/* AES-128 with CTR and CMAC (NFR-04). Small software version
 * without dependencies: a 200-byte packet needs about 28 block operations,
 * far below the 100 ms forwarding budget of NFR-15. */
#ifndef LRN_CRYPTO_H
#define LRN_CRYPTO_H
#include "lrn_types.h"

typedef struct { uint8_t rk[176]; } lrn_aes_t;

void lrn_aes_init(lrn_aes_t *a, const uint8_t key[16]);
void lrn_aes_encrypt(const lrn_aes_t *a, const uint8_t in[16], uint8_t out[16]);
/* Encrypts or decrypts in place; the last bytes of the counter block count up. */
void lrn_aes_ctr(const lrn_aes_t *a, const uint8_t nonce[16], uint8_t *data, size_t len);
void lrn_aes_cmac(const lrn_aes_t *a, const uint8_t *msg, size_t len, uint8_t mac[16]);
#endif

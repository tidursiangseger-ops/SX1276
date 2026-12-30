/* telemetry.h - format paket, dipakai KAPAL dan GCS */
#ifndef TELEMETRY_H
#define TELEMETRY_H
#include <stdint.h>

#define RF_FREQ_HZ  915000000UL   /* harus sama di kedua sisi */

/* [0]'I' [1]'T' [2]'S' [3]seq [4..7]lat [8..11]lon
 * [12..13]heading [14..17]pos_x [18..21]pos_y   (big-endian) */
#define PKT_LEN  22
/* balasan GCS: 'I' 'T' 'S' 'A' seq */
#define ACK_LEN  5

typedef struct {
    int32_t  lat;       /* derajat x 10^7 */
    int32_t  lon;       /* derajat x 10^7 */
    uint16_t heading;   /* derajat x 100, 0..35999 */
    int32_t  pos_x;     /* cm dari titik awal, + = timur */
    int32_t  pos_y;     /* cm dari titik awal, + = utara */
} Telemetry;

static inline void put32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u >> 24);
    p[1] = (uint8_t)(u >> 16);
    p[2] = (uint8_t)(u >> 8);
    p[3] = (uint8_t)u;
}

static inline int32_t get32(const uint8_t *p)
{
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                     ((uint32_t)p[2] << 8)  |  (uint32_t)p[3]);
}

static inline void packTelemetry(uint8_t *b, uint8_t seq, const Telemetry *t)
{
    b[0] = 'I'; b[1] = 'T'; b[2] = 'S'; b[3] = seq;
    put32(&b[4], t->lat);
    put32(&b[8], t->lon);
    b[12] = (uint8_t)(t->heading >> 8);
    b[13] = (uint8_t)t->heading;
    put32(&b[14], t->pos_x);
    put32(&b[18], t->pos_y);
}

static inline int unpackTelemetry(const uint8_t *b, uint8_t len, Telemetry *t)
{
    if (len != PKT_LEN || b[0] != 'I' || b[1] != 'T' || b[2] != 'S') return 0;
    t->lat     = get32(&b[4]);
    t->lon     = get32(&b[8]);
    t->heading = (uint16_t)((b[12] << 8) | b[13]);
    t->pos_x   = get32(&b[14]);
    t->pos_y   = get32(&b[18]);
    return 1;
}
#endif

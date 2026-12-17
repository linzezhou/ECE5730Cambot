# include "protocol.h"
# include <string.h>

uint16_t proto_crc16 (const uint8_t *data, size_t n){
    uint16_t crc = 0xFFFF;
    for(int i = 0; i < n; i++){
        crc ^= data[i] << 8;
        for(int b = 0; b < 8; b++){
            crc = (crc & 0x8000) ? (uint16_t) ((crc << 1) ^ 0x1021) : (uint16_t) crc << 1; 
        }
    
    }return crc;
}

size_t proto_encode (const proto_frame_t *f, uint8_t *out, size_t out_cap){
    if(f -> len > PROTO_MAX_PAYLOAD) return 0;
    size_t total = PROTO_CRC_LEN + PROTO_HDR_LEN + f -> len;
    if(out_cap < total ) return 0;
    out[0] = PROTO_SOF0;
    out[1] = PROTO_SOF1;
    out[2] = f -> seq;
    out[3] = f -> type;
    out[4] = f -> len;
    memcpy(&out [5], f -> payload ,f -> len);
    uint16_t crc = proto_crc16 (&out[2], 3 + f -> len);
    out[5 + f -> len] = crc >> 8;
    out[6 + f -> len] = crc & 0xff;
    return total;
}

bool proto_decode (const uint8_t *buf, size_t n, proto_frame_t *f){
    if (n < PROTO_CRC_LEN + PROTO_HDR_LEN) return false;
    if (buf[0] != PROTO_SOF0 || buf[1] != PROTO_SOF1 ) return false;
    uint8_t len = buf[4];
    if (len > PROTO_MAX_PAYLOAD) return false;
    if (n != PROTO_HDR_LEN + PROTO_CRC_LEN +len) return false;
    uint16_t want = (buf[5 + len]<< 8 | buf [6 + len]);
    if (proto_crc16(&buf[2],3 + len) != want) return false;
    f -> seq = buf[2];
    f -> type = buf[3];
    f -> len = len;
    memcpy(f->payload, &buf[5], len);
    return true;
}
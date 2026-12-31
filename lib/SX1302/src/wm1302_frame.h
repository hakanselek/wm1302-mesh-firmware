#pragma once
#include <stddef.h>
#include <stdint.h>
// Endian-independent view of the existing 16-byte Meshtastic wire header.
typedef struct {
    uint32_t to, from, id;
    uint8_t flags, channel, next_hop, relay_node;
    const uint8_t *payload;
    size_t payload_size;
} wm_frame_view;
static inline uint32_t wm_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline int wm_parse_frame(const uint8_t *p, size_t n, wm_frame_view *out)
{
    if (!p || !out || n < 16 || n > 255)
        return -1;
    uint32_t from = wm_le32(p + 4);
    if (!from)
        return -1;
    out->to = wm_le32(p);
    out->from = from;
    out->id = wm_le32(p + 8);
    out->flags = p[12];
    out->channel = p[13];
    out->next_hop = p[14];
    out->relay_node = p[15];
    out->payload = p + 16;
    out->payload_size = n - 16;
    return 0;
}

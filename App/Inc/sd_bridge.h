#ifndef SD_BRIDGE_H
#define SD_BRIDGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int sd_bridge_init(void);  /* 1 = ok */
int sd_bridge_ready(void); /* 1 = ok */
int sd_bridge_read(uint8_t *buf, uint32_t sector, uint32_t count);
int sd_bridge_write(const uint8_t *buf, uint32_t sector, uint32_t count);

#ifdef __cplusplus
}
#endif

#endif /* SD_BRIDGE_H */
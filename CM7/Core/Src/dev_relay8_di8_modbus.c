#include "dev_relay8_di8_modbus.h"
#include "app_config.h"

void relay8_di8_init(relay8_di8_modbus_t *dev, modbus_rtu_t *mb, uint8_t slave_addr,
                     uint16_t coil_base, uint16_t di_base, uint32_t poll_ms)
{
  if (!dev) return;
  dev->mb = mb;
  dev->addr = slave_addr;
  dev->coil_base = coil_base;
  dev->di_base = di_base;
  dev->poll_ms = poll_ms ? poll_ms : 200u;
  dev->next_ms = 0;
  dev->relays = 0;
  dev->inputs = 0;
  dev->valid = 0;
  dev->fail_streak = 0u;
}

void relay8_di8_task(relay8_di8_modbus_t *dev, uint32_t now_ms)
{
  if (!dev || !dev->mb) return;

  if (dev->next_ms != 0 && (int32_t)(now_ms - dev->next_ms) < 0)
    return;

  uint8_t bits[8] = {0};

  /* Read coils (FC01) */
  int rc1 = modbus_rtu_read_bits(dev->mb, dev->addr, 0x01u, dev->coil_base, 8u, bits, 8u);
  if (rc1 == 0)
  {
    uint8_t m = 0;
    for (uint8_t i = 0; i < 8; i++) if (bits[i]) m |= (uint8_t)(1u << i);
    dev->relays = m;
  }
  else
  {
    /*
     * Important: avoid chaining another blocking Modbus transaction in the same poll
     * when the first one already failed (e.g. device missing / bus noise). This keeps
     * CPU time available for LwIP/Ethernet processing and prevents TCP stalls.
     */
    uint8_t s = dev->fail_streak;
    uint32_t next = dev->poll_ms;
    if (s < 7u) s++;
    dev->fail_streak = s;
    if (s > 0u)
    {
      uint8_t sh = s;
      if (sh > 5u) sh = 5u;
      next <<= sh;
      if (next > (uint32_t)APP_MB_OFFLINE_BACKOFF_MAX_MS) next = (uint32_t)APP_MB_OFFLINE_BACKOFF_MAX_MS;
    }
    dev->next_ms = now_ms + next;
    dev->valid = 0u;
    return;
  }

  /* Read discrete inputs (FC02) */
  int rc2 = modbus_rtu_read_bits(dev->mb, dev->addr, 0x02u, dev->di_base, 8u, bits, 8u);
  if (rc2 == 0)
  {
    uint8_t m = 0;
    for (uint8_t i = 0; i < 8; i++) if (bits[i]) m |= (uint8_t)(1u << i);
    dev->inputs = m;
  }

  if (rc2 == 0)
  {
    dev->valid = 1u;
    dev->fail_streak = 0u;
    dev->next_ms = now_ms + dev->poll_ms;
  }
  else
  {
    uint8_t s = dev->fail_streak;
    uint32_t next = dev->poll_ms;
    if (s < 7u) s++;
    dev->fail_streak = s;
    if (s > 0u)
    {
      uint8_t sh = s;
      if (sh > 5u) sh = 5u;
      next <<= sh;
      if (next > (uint32_t)APP_MB_OFFLINE_BACKOFF_MAX_MS) next = (uint32_t)APP_MB_OFFLINE_BACKOFF_MAX_MS;
    }
    dev->next_ms = now_ms + next;
    dev->valid = 0u;
  }
}

int relay8_di8_set_relay(relay8_di8_modbus_t *dev, uint8_t ch_1to8, uint8_t on)
{
  if (!dev || !dev->mb) return -1;
  if (ch_1to8 < 1u || ch_1to8 > 8u) return -2;

  const uint16_t coil = (uint16_t)(dev->coil_base + (uint16_t)(ch_1to8 - 1u));
  int rc = modbus_rtu_write_single_coil(dev->mb, dev->addr, coil, on ? 1u : 0u);
  if (rc == 0)
  {
    const uint8_t bit = (uint8_t)(1u << (ch_1to8 - 1u));
    if (on) dev->relays |= bit;
    else    dev->relays &= (uint8_t)~bit;
  }
  return rc;
}

uint8_t relay8_di8_get_relays(const relay8_di8_modbus_t *dev)
{
  return dev ? dev->relays : 0u;
}

uint8_t relay8_di8_get_inputs(const relay8_di8_modbus_t *dev)
{
  return dev ? dev->inputs : 0u;
}

uint8_t relay8_di8_valid(const relay8_di8_modbus_t *dev)
{
  return dev ? dev->valid : 0u;
}

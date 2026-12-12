#pragma once
#include <stdbool.h>
#include <stdint.h>

bool sim_fram_device_read(uint16_t address, void *data, uint16_t length);
bool sim_fram_device_write(uint16_t address, const void *data, uint16_t length);

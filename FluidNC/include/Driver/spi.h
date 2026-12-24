// Copyright (c) 2022 Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "Pins/PinDetail.h"  // pinnum_t
#include <hal/spi_types.h>     // spi_host_device_t

bool spi_init_bus(spi_host_device_t host_id, pinnum_t sck_pin, pinnum_t miso_pin, pinnum_t mosi_pin, bool dma, int8_t sck_drive_strength, int8_t mosi_drive_strength);
void spi_deinit_bus(spi_host_device_t host_id);

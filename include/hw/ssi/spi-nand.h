/*
 * Generic SPI-NAND flash model
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SSI_SPI_NAND_H
#define HW_SSI_SPI_NAND_H

#include "hw/ssi/ssi.h"
#include "qom/object.h"

#define TYPE_SPI_NAND "spi-nand"
OBJECT_DECLARE_SIMPLE_TYPE(SpiNandState, SPI_NAND)

#endif /* HW_SSI_SPI_NAND_H */

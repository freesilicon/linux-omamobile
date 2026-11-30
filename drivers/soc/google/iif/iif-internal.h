/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Internal module lifecycle declarations for Google Tensor IIF driver.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#ifndef _IIF_INTERNAL_H
#define _IIF_INTERNAL_H

#include <linux/workqueue.h>

extern struct workqueue_struct *iif_wq;

int iif_dma_bridge_module_init(void);
void iif_dma_bridge_module_exit(void);

#endif /* _IIF_INTERNAL_H */

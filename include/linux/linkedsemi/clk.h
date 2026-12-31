/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_LINKEDSEMI_CLK_H
#define _LINUX_LINKEDSEMI_CLK_H

#include <linux/types.h>

struct clk;

int ls2010_clk_gate_force(struct clk *clk, bool enable);

#endif

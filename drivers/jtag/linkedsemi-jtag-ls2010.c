// SPDX-License-Identifier: GPL-2.0
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/jtag.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define DEVICE_NAME    "ls-jtag-ls2010"

/*
 * MJTAG register map:
 *
 *  Offset  Name         Access  Description
 *  0x00    INTR_MSK     R/W     Interrupt mask
 *  0x04    INTR_CLR     W       Interrupt clear
 *  0x08    INTR_STT     R       Interrupt status
 *  0x0c    INTR_RAW     R       Raw interrupt status
 *  0x10    TMS          R/W     16-entry TMS frame FIFO (64B)
 *  0x14    TDI          R/W     16-entry TDI frame FIFO (64B)
 *  0x18    DW           R/W     16-entry DW frame FIFO (64B), [5:0] TCK cycles per frame
 *  0x1c    TDO          R       16-entry TDO frame FIFO (64B)
 *  0x20    FIFO_PUSH    W       BIT(0)=TMS, BIT(1)=TDI, BIT(2)=DW push pulse
 *  0x24    CTRL         R/W     [11:0]=TCK divider, [20:16]=TXD delay, [28:24]=RXD delay
 *  0x28    TRST         R/W     BIT(0): 1=TRST high (released), 0=TRST low (reset)
 *  0x2c    FIFO_WREN    R/W     1=software FIFO write mode, 0=start transfer
 *  0x30    TDO_FT       R/W     [3:0] TDO FIFO almost-full threshold (default 8)
 */

#define MJTAG_INTR_MSK      0x00
#define MJTAG_INTR_CLR      0x04
#define MJTAG_INTR_STT      0x08
#define MJTAG_INTR_RAW      0x0c
#define MJTAG_TMS           0x10
#define MJTAG_TDI           0x14
#define MJTAG_DW            0x18
#define MJTAG_TDO           0x1c
#define MJTAG_FIFO_PUSH     0x20
#define MJTAG_CTRL          0x24
#define MJTAG_TRST          0x28
#define MJTAG_FIFO_WREN     0x2c
#define MJTAG_TDO_FT        0x30

/* Interrupt bits */
#define MJTAG_INTR_ALL          0x1f
#define MJTAG_INTR_TX_FIFO_FULL     BIT(0)
#define MJTAG_INTR_TX_FIFO_EMPTY    BIT(1)
#define MJTAG_INTR_RX_FIFO_FULL     BIT(2)
#define MJTAG_INTR_RX_FIFO_EMPTY    BIT(3)
#define MJTAG_INTR_RX_FIFO_ALMOST_FULL  BIT(4)

/* FIFO_PUSH bits */
#define MJTAG_FIFO_PUSH_TMS BIT(0)
#define MJTAG_FIFO_PUSH_TDI BIT(1)
#define MJTAG_FIFO_PUSH_DW  BIT(2)
#define MJTAG_FIFO_PUSH_ALL (MJTAG_FIFO_PUSH_TMS | \
                 MJTAG_FIFO_PUSH_TDI | \
                 MJTAG_FIFO_PUSH_DW)

/* CTRL fields */
#define MJTAG_CTRL_TCK_DIV_MASK     0x00000fff
#define MJTAG_CTRL_TXD_CAP_DLY_MASK 0x001f0000
#define MJTAG_CTRL_TXD_CAP_DLY_SHIFT    16
#define MJTAG_CTRL_RXD_CAP_DLY_MASK 0x1f000000
#define MJTAG_CTRL_RXD_CAP_DLY_SHIFT    24

/* TRST */
#define MJTAG_TRST_CTL      BIT(0)

/* FIFO_WREN */
#define MJTAG_FIFO_WREN_START   0
#define MJTAG_FIFO_WREN_WRITE   BIT(0)

/*
 * FIFO parameters:
 *   TMS / TDI / DW each have their own 64-byte (16-entry) TX FIFO.
 *   TDO has a 64-byte (16-entry) RX FIFO.
 *   Up to 16 frames can be queued before draining.
 *   TMS/TDI registers are 32-bit, so effective max per frame is 32 bits.
 */
#define MJTAG_FIFO_DEPTH    16
#define MJTAG_FRAME_MAX     32      /* limited by 32-bit TMS/TDI registers */
#define MJTAG_XFER_TIMEOUT_MS    1000

struct ls_jtag_xfer
{
    struct jtag_xfer *xfer;
    u8 *xfer_data;
};

struct ls_jtag {
    struct device *dev;
    void __iomem *base;
    struct clk *clk;
    int irq;
    enum jtag_tapstate current_state;
    struct ls_jtag_xfer *cur_xfer;
    struct completion done;
    struct mutex xfer_lock;
};

static inline u32 ls_jtag_readl(struct ls_jtag *ls_jtag, u32 reg)
{
    return readl(ls_jtag->base + reg);
}

static inline void ls_jtag_writel(struct ls_jtag *ls_jtag, u32 val, u32 reg)
{
    writel(val, ls_jtag->base + reg);
}

static irqreturn_t ls_jtag_isr(int irq, void *dev_id)
{
    struct ls_jtag *ls_jtag = dev_id;
    u32 stt;

    stt = ls_jtag_readl(ls_jtag, MJTAG_INTR_STT);
    if (!stt)
        return IRQ_NONE;

    if (stt & (MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL)) {
        u32 msk = ls_jtag_readl(ls_jtag, MJTAG_INTR_MSK);

        msk &= ~(MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL);
        ls_jtag_writel(ls_jtag, msk, MJTAG_INTR_MSK);
    }

    ls_jtag_writel(ls_jtag, stt, MJTAG_INTR_CLR);

    if (stt & (MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL))
        complete(&ls_jtag->done);

    return IRQ_HANDLED;
}

static int ls_jtag_freq_get(struct jtag *jtag, u32 *freq)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);
    unsigned long pclk;
    u32 div;

    pclk = clk_get_rate(ls_jtag->clk);
    if (!pclk)
        return -EOPNOTSUPP;

    div = ls_jtag_readl(ls_jtag, MJTAG_CTRL) & MJTAG_CTRL_TCK_DIV_MASK;
    if (!div) {
        *freq = 0;
        return -EINVAL;
    }
    *freq = pclk / div;
    return 0;
}

static int ls_jtag_freq_set(struct jtag *jtag, u32 freq)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);
    unsigned long pclk;
    u32 div, ctrl, txd_dly;

    if (!freq)
        return -EINVAL;

    pclk = clk_get_rate(ls_jtag->clk);
    if (!pclk)
        return -EOPNOTSUPP;

    /*
     * TCK = pclk / div. div is written directly to CTRL[11:0].
     * Minimum divider is 2. Use ceiling division to ensure
     * actual TCK <= requested freq.
     */
    div = (pclk + freq - 1) / freq;
    if (div < 2)
        div = 2;
    if (div > MJTAG_CTRL_TCK_DIV_MASK)
        div = MJTAG_CTRL_TCK_DIV_MASK;

    /* TXD cap delay: div / 2 - 1, clamped to the 5-bit field max */
    txd_dly = div / 2 - 1;
    if (txd_dly > 0x1f)
        txd_dly = 0x1f;

    ctrl = ls_jtag_readl(ls_jtag, MJTAG_CTRL);
    ctrl &= ~(MJTAG_CTRL_TCK_DIV_MASK | MJTAG_CTRL_TXD_CAP_DLY_MASK);
    ctrl |= div;
    ctrl |= txd_dly << MJTAG_CTRL_TXD_CAP_DLY_SHIFT;
    ls_jtag_writel(ls_jtag, ctrl, MJTAG_CTRL);

    return 0;
}

static int ls_jtag_status_get(struct jtag *jtag, u32 *state)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);
    *state = ls_jtag->current_state;
    return 0;
}

static int ls_jtag_wait_done(struct ls_jtag *ls_jtag)
{
    if (!wait_for_completion_timeout(&ls_jtag->done,
                                     msecs_to_jiffies(MJTAG_XFER_TIMEOUT_MS))) {
        dev_err(ls_jtag->dev, "transfer timed out\n");
        return -ETIMEDOUT;
    }
    return 0;
}

static void ls_jtag_flush_rx(struct ls_jtag *ls_jtag)
{
    int i;

    for (i = 0; i < MJTAG_FIFO_DEPTH; i++) {
        if (ls_jtag_readl(ls_jtag, MJTAG_INTR_RAW) & MJTAG_INTR_RX_FIFO_EMPTY)
            break;
        ls_jtag_readl(ls_jtag, MJTAG_TDO);
    }
}

static int __ls_jtag_status_set(struct ls_jtag *ls_jtag, const struct tms_cycle *tms)
{
    int ret;

    /* start jtag transfer */
    ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_WRITE, MJTAG_FIFO_WREN);
    ls_jtag_writel(ls_jtag, 0, MJTAG_TDO_FT);
    ls_jtag_writel(ls_jtag, tms->tmsbits, MJTAG_TMS);
    ls_jtag_writel(ls_jtag, 0, MJTAG_TDI);
    ls_jtag_writel(ls_jtag, tms->count, MJTAG_DW);
    ls_jtag_writel(ls_jtag, MJTAG_FIFO_PUSH_ALL, MJTAG_FIFO_PUSH);

    ls_jtag_flush_rx(ls_jtag);
    reinit_completion(&ls_jtag->done);
    ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);
    ls_jtag_writel(ls_jtag, MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL, MJTAG_INTR_MSK);
    ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_START, MJTAG_FIFO_WREN);

    ret = ls_jtag_wait_done(ls_jtag);
    if (ret)
        return ret;

    ls_jtag_readl(ls_jtag, MJTAG_TDO);
    ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);

    return 0;
}

static int ls_jtag_status_set(struct jtag *jtag, struct jtag_tap_state *tapstate)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);
    enum jtag_tapstate from, to;
    const struct tms_cycle *tms;
    int ret;

    mutex_lock(&ls_jtag->xfer_lock);

    from = tapstate->from;
    to = tapstate->endstate;

    if (from == JTAG_STATE_CURRENT)
        from = ls_jtag->current_state;

    /* check state */
    if (to == ls_jtag->current_state) {
        dev_dbg(ls_jtag->dev, "status_set: to == current_state (%d)\n", to);
        ret = 0;
        goto out;
    }

    if (tapstate->reset || to == JTAG_STATE_TLRESET) {
        /* reset tap */
        tms = &_tms_cycle_lookup[ls_jtag->current_state][JTAG_STATE_TLRESET];
        to = JTAG_STATE_TLRESET;
    } else {
        if (from != ls_jtag->current_state) {
            dev_err(ls_jtag->dev, "status_set: from (%d) != current_state (%d)\n", from, ls_jtag->current_state);
            ret = -EINVAL;
            goto out;
        }
        tms = &_tms_cycle_lookup[from][to];
    }

    if (tms->count == 0) {
        dev_err(ls_jtag->dev, "status_set: no path from %d to %d\n", from, to);
        ret = -EINVAL;
        goto out;
    }

    ret = __ls_jtag_status_set(ls_jtag, tms);
    if (!ret)
        /* update current state */
        ls_jtag->current_state = to;

out:
    mutex_unlock(&ls_jtag->xfer_lock);
    return ret;
}

static int ls_jtag_shift_padding(struct ls_jtag *ls_jtag, u8 data, u32 bit_len, bool last_bit)
{
    u32 remain = bit_len;
    int ret;

    while (remain > 0) {
        u32 nframes = min_t(u32, (remain + 31) / 32, MJTAG_FIFO_DEPTH);
        u32 i;

        ls_jtag_writel(ls_jtag, nframes - 1, MJTAG_TDO_FT);
        ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_WRITE, MJTAG_FIFO_WREN);

        for (i = 0; i < nframes; i++) {
            u32 dw  = min_t(u32, remain, 32);
            u32 tms = 0;
            u32 tdi = data ? (dw >= 32 ? U32_MAX :
                              (u32)GENMASK(dw - 1, 0)) : 0;

            if (remain == dw && last_bit)
                tms = BIT(dw - 1);

            ls_jtag_writel(ls_jtag, tms, MJTAG_TMS);
            ls_jtag_writel(ls_jtag, tdi, MJTAG_TDI);
            ls_jtag_writel(ls_jtag, dw, MJTAG_DW);
            ls_jtag_writel(ls_jtag, MJTAG_FIFO_PUSH_ALL, MJTAG_FIFO_PUSH);
            remain -= dw;
        }
        ls_jtag_flush_rx(ls_jtag);
        reinit_completion(&ls_jtag->done);
        ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);
        ls_jtag_writel(ls_jtag, MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL, MJTAG_INTR_MSK);
        ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_START, MJTAG_FIFO_WREN);

        ret = ls_jtag_wait_done(ls_jtag);
        if (ret)
            return ret;

        for (i = 0; i < nframes; i++)
            ls_jtag_readl(ls_jtag, MJTAG_TDO);

        ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);
    }
    return 0;
}

static int ls_jtag_shift_data(struct ls_jtag *ls_jtag, u8 *buf, u32 bit_len, u8 dir, bool last_bit)
{
    u32 remain = bit_len;
    u32 boff = 0;
    int ret;

    while (remain > 0) {
        u32 nframes   = min_t(u32, (remain + 31) / 32, MJTAG_FIFO_DEPTH);
        u8 frame_nb[16];
        u32 batch_off = boff;
        u32 i;

        ls_jtag_writel(ls_jtag, nframes - 1, MJTAG_TDO_FT);
        ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_WRITE, MJTAG_FIFO_WREN);

        for (i = 0; i < nframes; i++) {
            u32 dw = min_t(u32, remain, 32);
            u32 nbytes = DIV_ROUND_UP(dw, 8);
            u32 tms = 0;
            u32 tdi = 0;

            frame_nb[i] = nbytes;

            if (remain == dw && last_bit)
                tms = BIT(dw - 1);

            if (dir & JTAG_WRITE_XFER)
                memcpy(&tdi, buf + boff, nbytes);

            ls_jtag_writel(ls_jtag, tms, MJTAG_TMS);
            ls_jtag_writel(ls_jtag, tdi, MJTAG_TDI);
            ls_jtag_writel(ls_jtag, dw, MJTAG_DW);
            ls_jtag_writel(ls_jtag, MJTAG_FIFO_PUSH_ALL, MJTAG_FIFO_PUSH);

            boff += nbytes;
            remain -= dw;
        }
        ls_jtag_flush_rx(ls_jtag);
        reinit_completion(&ls_jtag->done);
        ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);
        ls_jtag_writel(ls_jtag, MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL, MJTAG_INTR_MSK);
        ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_START, MJTAG_FIFO_WREN);

        ret = ls_jtag_wait_done(ls_jtag);
        if (ret)
            return ret;

        for (i = 0; i < nframes; i++) {
            u32 tdo = ls_jtag_readl(ls_jtag, MJTAG_TDO);
            if (dir & JTAG_READ_XFER)
                memcpy(buf + batch_off, &tdo, frame_nb[i]);
            batch_off += frame_nb[i];
        }

        ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);
    }
    return 0;
}

static int ls_jtag_ir_scan(struct ls_jtag *ls_jtag, struct jtag_xfer *xfer, u8 *xfer_data)
{
    union pad_config pad = { .int_value = xfer->padding };
    int ret;

    ret = ls_jtag_shift_padding(ls_jtag, pad.pad_data, pad.pre_pad_number, false);
    if (ret)
        return ret;
    ret = ls_jtag_shift_data(ls_jtag, xfer_data, xfer->length, xfer->direction, pad.post_pad_number == 0 ? true : false);
    if (ret)
        return ret;
    ret = ls_jtag_shift_padding(ls_jtag, pad.pad_data, pad.post_pad_number, true);
    if (ret)
        return ret;
    ls_jtag->current_state = JTAG_STATE_EXIT1IR;

    return 0;
}

static int ls_jtag_dr_scan(struct ls_jtag *ls_jtag, struct jtag_xfer *xfer, u8 *xfer_data)
{
    union pad_config pad = { .int_value = xfer->padding };
    int ret;

    ret = ls_jtag_shift_padding(ls_jtag, pad.pad_data, pad.pre_pad_number, false);
    if (ret)
        return ret;
    ret = ls_jtag_shift_data(ls_jtag, xfer_data, xfer->length, xfer->direction, pad.post_pad_number == 0 ? true : false);
    if (ret)
        return ret;
    ret = ls_jtag_shift_padding(ls_jtag, pad.pad_data, pad.post_pad_number, true);
    if (ret)
        return ret;
    ls_jtag->current_state = JTAG_STATE_EXIT1DR;

    return 0;
}

static int ls_jtag_xfer(struct jtag *jtag, struct jtag_xfer *xfer, u8 *xfer_data)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);
    enum jtag_tapstate from = xfer->from;
    enum jtag_tapstate to = xfer->type == JTAG_SIR_XFER ? JTAG_STATE_SHIFTIR : JTAG_STATE_SHIFTDR;
    int ret;

    mutex_lock(&ls_jtag->xfer_lock);

    if (from == JTAG_STATE_CURRENT)
        from = ls_jtag->current_state;

    if (from != ls_jtag->current_state) {
        dev_err(ls_jtag->dev, "xfer: from (%d) != current (%d)\n", from, ls_jtag->current_state);
        ret = -EINVAL;
        goto out;
    }

    if (to != ls_jtag->current_state) {
        const struct tms_cycle *t;
        t = &_tms_cycle_lookup[ls_jtag->current_state][to];
        if (t->count == 0) {
            dev_err(ls_jtag->dev, "xfer: no path from %d to %d\n", ls_jtag->current_state, to);
            ret = -EINVAL;
            goto out;
        }
        ret = __ls_jtag_status_set(ls_jtag, t);
        if (ret)
            goto out;
        ls_jtag->current_state = to;
    }

    if (xfer->type == JTAG_SIR_XFER)
        ret = ls_jtag_ir_scan(ls_jtag, xfer, xfer_data);
    else
        ret = ls_jtag_dr_scan(ls_jtag, xfer, xfer_data);
    if (ret)
        goto out;

    /* goto endstate */
    if (xfer->endstate != ls_jtag->current_state) {
        const struct tms_cycle *t;
        t = &_tms_cycle_lookup[ls_jtag->current_state][xfer->endstate];
        if (t->count == 0) {
            dev_err(ls_jtag->dev, "xfer: no path from %d to %d\n", ls_jtag->current_state, xfer->endstate);
            ret = -EINVAL;
            goto out;
        }
        ret = __ls_jtag_status_set(ls_jtag, t);
        if (ret)
            goto out;
        ls_jtag->current_state = xfer->endstate;
    }

    ret = 0;
out:
    mutex_unlock(&ls_jtag->xfer_lock);
    return ret;
}

static int ls_jtag_mode_set(struct jtag *jtag, struct jtag_mode *jtag_mode)
{
    return 0;
}

static int ls_jtag_trst_set(struct jtag *jtag, u32 active)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);

    /*
     * Register: BIT(0)=1 -> TRST high (released)
     *           BIT(0)=0 -> TRST low  (asserted, target in reset)
     * active != 0: assert reset (pull TRST low)
     * active == 0: release reset (drive TRST high)
     */
    ls_jtag_writel(ls_jtag, active ? 0 : MJTAG_TRST_CTL, MJTAG_TRST);

    if (active)
        ls_jtag->current_state = JTAG_STATE_TLRESET;

    return 0;
}

static int ls_jtag_bitbang(struct jtag *jtag, struct bitbang_packet *bitbang,
                           struct tck_bitbang *bitbang_data)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);
    u32 remain = bitbang->length;
    u32 idx = 0;
    int ret = 0;

    mutex_lock(&ls_jtag->xfer_lock);

    while (remain > 0) {
        u32 batch = min_t(u32, remain, MJTAG_FIFO_DEPTH);
        u32 i;

        ls_jtag_writel(ls_jtag, batch - 1, MJTAG_TDO_FT);
        ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_WRITE, MJTAG_FIFO_WREN);

        for (i = 0; i < batch; i++) {
            ls_jtag_writel(ls_jtag, bitbang_data[idx + i].tms, MJTAG_TMS);
            ls_jtag_writel(ls_jtag, bitbang_data[idx + i].tdi, MJTAG_TDI);
            ls_jtag_writel(ls_jtag, 1, MJTAG_DW);
            ls_jtag_writel(ls_jtag, MJTAG_FIFO_PUSH_ALL, MJTAG_FIFO_PUSH);
        }
        ls_jtag_flush_rx(ls_jtag);
        reinit_completion(&ls_jtag->done);
        ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);
        ls_jtag_writel(ls_jtag, MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL, MJTAG_INTR_MSK);
        ls_jtag_writel(ls_jtag, MJTAG_FIFO_WREN_START, MJTAG_FIFO_WREN);

        ret = ls_jtag_wait_done(ls_jtag);
        if (ret)
            break;

        for (i = 0; i < batch; i++)
            bitbang_data[idx + i].tdo = ls_jtag_readl(ls_jtag, MJTAG_TDO) & 1;

        ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);

        idx += batch;
        remain -= batch;
    }

    mutex_unlock(&ls_jtag->xfer_lock);
    return ret;
}

static int ls_jtag_enable(struct jtag *jtag)
{
    struct ls_jtag *ls_jtag = jtag_priv(jtag);
    int ret;

    ls_jtag_writel(ls_jtag, MJTAG_INTR_RX_FIFO_ALMOST_FULL | MJTAG_INTR_RX_FIFO_FULL, MJTAG_INTR_MSK);
    ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_CLR);
    ls_jtag_writel(ls_jtag, MJTAG_TRST_CTL, MJTAG_TRST);
    ret = ls_jtag_freq_set(jtag, 1000000);
    if (ret)
        return ret;

    ls_jtag->current_state = JTAG_STATE_TLRESET;

    return 0;
}

static int ls_jtag_disable(struct jtag *jtag)
{
    return 0;
}

static const struct jtag_ops ls_jtag_ops = {
    .freq_get   = ls_jtag_freq_get,
    .freq_set   = ls_jtag_freq_set,
    .status_get = ls_jtag_status_get,
    .status_set = ls_jtag_status_set,
    .xfer       = ls_jtag_xfer,
    .mode_set   = ls_jtag_mode_set,
    .trst_set   = ls_jtag_trst_set,
    .bitbang    = ls_jtag_bitbang,
    .enable     = ls_jtag_enable,
    .disable    = ls_jtag_disable,
};

static int ls_jtag_hw_init(struct platform_device *pdev, struct ls_jtag *ls_jtag)
{
    struct device *dev = &pdev->dev;
    struct resource *res;
    int irq, err;

    res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
    if (!res) {
        dev_err(dev, "no memory resource\n");
        return -ENODEV;
    }
    ls_jtag->base = devm_ioremap_resource(dev, res);
    if (IS_ERR(ls_jtag->base))
        return PTR_ERR(ls_jtag->base);

    ls_jtag->clk = devm_clk_get(dev, "jtag-master-clk");
    if (IS_ERR(ls_jtag->clk)) {
        dev_err(ls_jtag->dev, "jtag-master-clk get failed\n");
        return PTR_ERR(ls_jtag->clk);
    }
    err = clk_prepare_enable(ls_jtag->clk);
    if (err) {
        dev_err(dev, "jtag-master-clk enable failed: %d\n", err);
        return err;
    }

    irq = platform_get_irq(pdev, 0);
    if (irq < 0) {
        dev_err(dev, "no IRQ available\n");
        err = irq;
        goto err_clk_disable;
    }

    err = devm_request_irq(dev, irq, ls_jtag_isr, 0, DEVICE_NAME, ls_jtag);
    if (err) {
        dev_err(dev, "request_irq failed: %d\n", err);
        goto err_clk_disable;
    }
    ls_jtag->irq = irq;
    dev_dbg(dev, "JTAG master at 0x%pa initialized\n", &res->start);
    return 0;

err_clk_disable:
    clk_disable_unprepare(ls_jtag->clk);
    return err;
}

static void ls_jtag_hw_deinit(struct ls_jtag *ls_jtag)
{
    ls_jtag_writel(ls_jtag, MJTAG_INTR_ALL, MJTAG_INTR_MSK);
    ls_jtag_writel(ls_jtag, 0, MJTAG_TRST);
    clk_disable_unprepare(ls_jtag->clk);
}


static int ls_jtag_probe(struct platform_device *pdev)
{
    struct device *dev = &pdev->dev;
    struct ls_jtag *ls_jtag;
    struct jtag *jtag;
    int ret;

    jtag = jtag_alloc(dev, sizeof(*ls_jtag), &ls_jtag_ops);
    if (!jtag)
        return -ENOMEM;

    ls_jtag = jtag_priv(jtag);
    ls_jtag->dev = dev;

    init_completion(&ls_jtag->done);
    mutex_init(&ls_jtag->xfer_lock);

    ret = ls_jtag_hw_init(pdev, ls_jtag);
    if (ret)
        goto err_free;

    ret = devm_jtag_register(dev, jtag);
    if (ret) {
        dev_err(dev, "jtag_register failed: %d\n", ret);
        goto err_deinit;
    }

    ret = ls_jtag_enable(jtag);
    if (ret) {
        dev_err(dev, "jtag enable failed: %d\n", ret);
        goto err_deinit;
    }

    platform_set_drvdata(pdev, jtag);

    dev_dbg(dev, "LS JTAG master probed\n");
    return 0;

err_deinit:
    ls_jtag_hw_deinit(ls_jtag);
err_free:
    jtag_free(jtag);
    return ret;
}

static void ls_jtag_remove(struct platform_device *pdev)
{
    struct jtag *jtag = platform_get_drvdata(pdev);
    struct ls_jtag *ls_jtag = jtag_priv(jtag);


    ls_jtag_hw_deinit(ls_jtag);
    jtag_free(jtag);
}

static const struct of_device_id ls_jtag_match[] = {
    { .compatible = "linkedsemi,ls2010-jtag" },
    {}
};
MODULE_DEVICE_TABLE(of, ls_jtag_match);

static struct platform_driver ls_jtag_driver = {
    .driver = {
        .name       = DEVICE_NAME,
        .of_match_table = ls_jtag_match,
    },
    .probe  = ls_jtag_probe,
    .remove = ls_jtag_remove,
};
module_platform_driver(ls_jtag_driver);


MODULE_DESCRIPTION("LinkedSemi JTAG Master Driver");
MODULE_AUTHOR("Zhenye Tang");
MODULE_LICENSE("GPL");

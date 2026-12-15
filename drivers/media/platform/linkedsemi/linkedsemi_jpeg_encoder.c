/*
 * LinkedSemi JPEG Encoder Video Capture Driver - Core Implementation
 *
 * Implements a V4L2 video capture device for JPEG encoder in LinkedSemi BMC.
 * The encoder receives data from other hardware devices and outputs JPEG.
 *
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/delay.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/v4l2-dv-timings.h>
#include <media/v4l2-dv-timings.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include "linkedsemi_jpeg_qetable.h"
#include "linkedsemi_jpeg_htable.h"
#include "linkedsemi_jpeg_encoder.h"

unsigned int modeset = 1;
module_param(modeset, int, 0644);
MODULE_PARM_DESC(modeset, "do modeset once probed (0=no, 1=yes)");

unsigned int debug = 0;
module_param(debug, int, 0644);
MODULE_PARM_DESC(debug, "Debug level (0=off,1=info,2=debug,3=reg ops)");

unsigned int enable_on_start = 0;
module_param(enable_on_start, int, 0644);
MODULE_PARM_DESC(enable_on_start, "enable on start");

unsigned int modenum = 1;
module_param(modenum, int, 0644);
MODULE_PARM_DESC(modenum, "default modenum to be used");

#define STOP_TIMEOUT            msecs_to_jiffies(1000)
#define FRAME_TIMEOUT           msecs_to_jiffies(100)

#define INTR_WDMA               BIT(6)
#define INTR_VSYNC              BIT(1)
#define INTR_LINE_MEET          BIT(0)


/*
 * VIDEO_MODE_DETECT_DONE:	a flag raised if signal lock
 * VIDEO_RES_CHANGING:		a flag raised if res_change work on-going
 * VIDEO_RES_DETECT:		a flag raised if res. detection on-going
 * VIDEO_STREAMING:		a flag raised if user requires stream-on
 * VIDEO_FRAME_ENCODING:	a flag raised if hw working on a frame
 * VIDEO_STOPPED:		a flag raised if device release
 * VIDEO_CLOCKS_ON:		a flag raised if clk is on
 */
enum linkedsemi_video_encoder_status {
	VIDEO_MODE_DETECT_DONE,
	VIDEO_RES_CHANGING,
	VIDEO_RES_DETECT,
	VIDEO_STREAMING,
	VIDEO_FRAME_ENCODING,
	VIDEO_STOPPED,
	VIDEO_CLOCKS_ON,
};


/* ------------------------------------------------------------------------
 *  low level helpers
 */

static void linkedsemi_jpeg_dump_htable(struct linkedsemi_ve *lsve)
{
	int size = sizeof(htable) / sizeof(htable[0]);
	int i;

	dev_info(lsve->dev, "huffman table: \n");

	for(i = 0; i < size; i++) {
		dev_info(lsve->dev, "0x%x\n",
			 lsve->hwfuncs->jpeg_rreg32(lsve, 4 * i));
	}
}

static void linkedsemi_jpeg_dump_qtable(struct linkedsemi_ve *lsve)
{
	int size = sizeof(qetable) / sizeof(qetable[0]);
	int i;

	dev_info(lsve->dev, "qe table: \n");

	for(i = 0; i < size; i++) {
		dev_info(lsve->dev, "0x%x\n",
			 lsve->hwfuncs->jpeg_rreg32(lsve, 4 * i));
	}
}

static void linkedsemi_jpeg_upload_qtable(struct linkedsemi_ve *lsve)
{
	unsigned int n = sizeof(qetable) / sizeof(qetable[0]);
	unsigned int resolution;
	unsigned int i;

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "uploading quantization table, size: %d\n", n);

	resolution = (lsve->height << 12) | lsve->width;

	// [11:0] hsize, [23:12] vsize, 24 sw_res, 25 lsve_en, 26 qmem, 27 hmem, 28 map
	lsve->hwfuncs->vpn_wreg32(lsve, 0x1c28, BIT(26) | resolution);

	for(i = 0; i < n; ++i) {
		lsve->hwfuncs->jpeg_wreg32(lsve, 0x0004*i, qetable[i]);
	}

	//[11:0] hsize, [23:12] vsize, 24 sw_res, 25 lsve_en,26 qmem ,27 hmem ,28 map
	lsve->hwfuncs->vpn_wreg32(lsve, 0x1c28, resolution);
}

static void linkedsemi_jpeg_upload_htable(struct linkedsemi_ve *lsve)
{
	unsigned int n = sizeof(htable) / sizeof(htable[0]);
	unsigned int resolution;
	unsigned int i;

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "uploading huffman table, size: %d\n", n);

	resolution = (lsve->height << 12) | lsve->width;

	// [11:0] hsize,[23:12] vsize ,24 sw_res , 25 lsve_en,26 qmem ,27 hmem ,28 map
	lsve->hwfuncs->vpn_wreg32(lsve, 0x1c28, BIT(27) | resolution);

	for(i = 0; i < n; ++i) {
		lsve->hwfuncs->jpeg_wreg32(lsve, 0x0004*i, htable[i]);
	}

	lsve->hwfuncs->vpn_wreg32(lsve, 0x1c28, resolution);
}


/* ------------------------------------------------------------------------
 *  disable/enable interrupts function
 */

static void
linkedsemi_video_enable_interrupts(struct linkedsemi_ve *lsve, u32 intrs)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;
	u32 intr_status = hwfuncs->vpn_rreg32(lsve, 0x4004);
	u32 intr_mask = ~intrs & 0x00ffffff;

	/* otc line number (odd) */
	hwfuncs->vpn_wreg32(lsve, 0x0c08, 0xFFFFFFFF);

	lsve->intr_mask = intr_mask;
	hwfuncs->vpn_wreg32(lsve, 0x400c, intr_mask);
	// release existing intrs
	hwfuncs->vpn_wreg32(lsve, 0x4004, intr_status);

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "enable interrupt, mask: 0x%x, interrupt status: 0x%x\n",
		 intr_mask, intr_status);
}

static void linkedsemi_video_disable_interrupts(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;
	u32 intr_status = hwfuncs->vpn_rreg32(lsve, 0x4004);
	u32 intr_mask = 0x00ffffff;

	hwfuncs->vpn_wreg32(lsve, 0x0c08, 0xFFFFFFFF);

	hwfuncs->vpn_wreg32(lsve, 0x400c, intr_mask);
	// release existing intr
	hwfuncs->vpn_wreg32(lsve, 0x4004, intr_status);

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "disable interrupt, mask: 0x%x, interrupt status: 0x%x\n",
		 intr_mask, intr_status);
}


static void linkedsemi_jpeg_config_core_ip(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *pfns = lsve->hwfuncs;
	unsigned int restart_interval = lsve->restart_interval;
	unsigned int ncol = lsve->ncol;
	unsigned int nmcu;

	// nmcu for YUV 4:4:4 each MCU is 8x8
	// 1920x1080 / 8x8 = 'h7E8F , 800x600 / 8x8 = 'h7E8F,
	switch (lsve->subsample) {
	case V4L2_JPEG_CHROMA_SUBSAMPLING_444:
		pfns->jpeg_wreg32(lsve, 0x0810, 0x00);
		nmcu = (lsve->width * lsve->height) / (8 * 8);
		break;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_422:
		pfns->jpeg_wreg32(lsve, 0x0810, 0x10);
		nmcu = (lsve->width * lsve->height) / (16 * 8);
		break;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_420:
		pfns->jpeg_wreg32(lsve, 0x0810, 0x30);
		nmcu = (lsve->width * lsve->height) / (16 * 16);
		break;
	default:
		/* TODO: not support yet */
		return;
	}

	pfns->jpeg_wreg32(lsve, 0x0808, nmcu - 1);

	if (restart_interval) {
		// insert Restart Marker in how many MCUS(nrst+1),
		// 0 : y nrst y nrst cb nrst cr nrst y nrst ... ,
		// 1 : y y nrst cb cr nrst
		// 3 : y y cb cr nrst
		pfns->jpeg_wreg32(lsve, 0x080C, restart_interval - 1);

		// bit[2] Restart Marker, [1:0] Ncol = 0x10 (3 - 1)
		pfns->jpeg_wreg32(lsve, 0x0804, BIT(2) | (ncol - 1));
	} else {
		pfns->jpeg_wreg32(lsve, 0x080C, 0);
		pfns->jpeg_wreg32(lsve, 0x0804, ncol - 1);
	}

	//
	// [7:4]nblock0  1 (+1) (ncol b'10 = 2+1 = 3 y ) , 4:2:2 1 , 4:4:4 0
	// [3:2] QT0  0_qetable.dat  ,,  [1]HA0 0A_htable.dat  ,,  [1]HD0 0D_htable.dat

	switch (lsve->subsample) {
	case V4L2_JPEG_CHROMA_SUBSAMPLING_444:
		pfns->jpeg_wreg32(lsve, 0x0810, 0x00);
		break;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_422:
		pfns->jpeg_wreg32(lsve, 0x0810, 0x10);
		break;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_420:
		pfns->jpeg_wreg32(lsve, 0x0810, 0x30);
		break;
	default:
		/* TODO: not support yet */
		return;
	}

	// [7:4]nblock1  0 (+1)                          , 4:2:2 0 , 4:4:4 0
	// [3:2] QT1  1_qetable.dat  ,,  [1]HA0 1A_htable.dat  ,,  [1]HD0 1D_htable.dat
	pfns->jpeg_wreg32(lsve, 0x0814, 0x0000007);

	// [7:4]nblock2  0 (+1)                          , 4:2:2 0 , 4:4:4 0
	// [3:2] QT2  1_qetable.dat  ,,  [1]HA0 1A_htable.dat  ,,  [1]HD0 1D_htable.dat
	pfns->jpeg_wreg32(lsve, 0x0818, 0x0000007);

	// [7:4]nblock3  ,,   [3:2] QT3
	pfns->jpeg_wreg32(lsve, 0x081c, 0x0000000);

	pfns->upload_qtable(lsve);

	pfns->upload_htable(lsve);

	pfns->kickoff(lsve);
}


/* --------------------------------------------------------------------------
 * wdma Operations
 */

static void linkedsemi_wdma_start(struct linkedsemi_ve *lsve,
				  dma_addr_t daddr,
				  bool do_full_modeset)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;

	if (lsve->format == V4L2_PIX_FMT_JPEG)
		daddr += linkedsemi_jpeg_header_size(lsve);

	v4l2_dbg(2, debug, &lsve->v4l2_dev, "wdma write daddr: 0x%llx\n",
		 daddr);

	if (do_full_modeset) {
		hwfuncs->vpn_wreg32(lsve, 0x9000, 0x01); //
		hwfuncs->vpn_wreg32(lsve, 0x9004, 0x03); //outstand

		hwfuncs->vpn_wreg32(lsve, 0x900c, daddr);

		hwfuncs->vpn_wreg32(lsve, 0x9010, lsve->width * 3); // width
		hwfuncs->vpn_wreg32(lsve, 0x9014, lsve->width * 3); // stride
		hwfuncs->vpn_wreg32(lsve, 0x9024, lsve->height);    // lines
		// [3] 8bit, [2:0] 0 4:4:4
		hwfuncs->vpn_wreg32(lsve, 0x9028, 0x00000000);
		/* jpeg mode enable + channel 0 enable */
		hwfuncs->vpn_wreg32(lsve, 0x9008, BIT(2) | BIT(0));
	} else {
		/*
		 * if no significant changes, just flip the dma address only
		 * for example when capture frames in a fixed configuration
		 */
		hwfuncs->vpn_wreg32(lsve, 0x900c, daddr);
	}
}

static void linkedsemi_wdma_stop(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;

	hwfuncs->vpn_wreg32(lsve, 0x9000, 0x00);
	hwfuncs->vpn_wreg32(lsve, 0x9004, 0x00);
	hwfuncs->vpn_wreg32(lsve, 0x9008, 0x00);

	v4l2_dbg(2, debug, &lsve->v4l2_dev, "wdma stop\n");
}

/*
 * enable color space conversion (RGB -> YCbCr) submodule
 */
static void linkedsemi_jpeg_config_csc(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;
	/*
	 * [31:16] cpu_mtx_r0c0 : 3x3 颜色矩阵
	 * [15:5]  not used
	 * [4:0]   CSC model
	 */
	u32 r0c0 = 0x1322;
	u32 r0c1 = 0x2591;
	u32 r0c2 = 0x074b;

	u32 r1c0 = 0x8b02;
	u32 r1c1 = 0x95b2;
	u32 r1c2 = 0x20b4;

	u32 r2c0 = 0x20b4;
	u32 r2c1 = 0x9B64;
	u32 r2c2 = 0x854F;

	// 0x074b_2591
	// 0x95b2_8b02
	// 0x20B4_20B4
	// 0x9B64_854F
#if 0
	hwfuncs->vpn_wreg32(lsve, 0x1c60, (r0c0 << 16) | 0);
	// because there some order issue in reading those four regs ...
	hwfuncs->vpn_wreg32(lsve, 0x1c64, (r0c2 << 16) | r0c1);
	hwfuncs->vpn_wreg32(lsve, 0x1c68, (r1c1 << 16) | r1c0);
	hwfuncs->vpn_wreg32(lsve, 0x1c6c, (r2c0 << 16) | r1c2);
	hwfuncs->vpn_wreg32(lsve, 0x1c70, (r2c2 << 16) | r2c1);
#else
	hwfuncs->vpn_wreg32(lsve, 0x1c60, (r0c0 << 16) | 0x02);
	hwfuncs->vpn_wreg32(lsve, 0x1c64, (r0c1 << 16) | r0c2);
	hwfuncs->vpn_wreg32(lsve, 0x1c68, (r1c0 << 16) | r1c1);
	hwfuncs->vpn_wreg32(lsve, 0x1c6c, (r1c2 << 16) | r2c0);
	hwfuncs->vpn_wreg32(lsve, 0x1c70, (r2c1 << 16) | r2c2);
#endif
}

static void linkedsemi_jpeg_config_misc(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;

	/* capture: need delay 8 lines for wait compression completion */
	hwfuncs->vpn_wreg32(lsve, 0x1c2c, 0x20000);

	// Main Scaler Y direction move down
	// Main Scaler Y-offset from output video
	// has impact on jpeg compression
	// otherwise jpeg compression will not completion,
	// the wdma will receive no interrupt
	hwfuncs->vpn_wreg32(lsve, 0x0c70, 0x80080000);
}

#define JENC_HW_ENABLE          BIT(31)
#define JENC_HW_BYTE_CNT        BIT(30)
#define JENC_HW_BYPASS_CFC      BIT(29)
#define JENC_HW_PACK_8_TO_24    BIT(28)
#define JENC_EN                 BIT(25)
#define JENC_HW_SOFT_RESET      BIT(24)

static void linkedsemi_jpeg_hw_turn_on(struct linkedsemi_ve *lsve)
{
	u32 val = lsve->height << 12 | lsve->width;

	val |= JENC_HW_ENABLE | JENC_HW_PACK_8_TO_24 | JENC_EN;

	lsve->hwfuncs->vpn_wreg32(lsve, 0x1c28, val);

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "jpeg encoding turned on\n");
}

static void linkedsemi_jpeg_hw_turn_off(struct linkedsemi_ve *lsve)
{
	u32 val = lsve->hwfuncs->vpn_rreg32(lsve, 0x1c28);

	val &= ~(JENC_HW_ENABLE | JENC_EN);

	lsve->hwfuncs->vpn_wreg32(lsve, 0x1c28, val);

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "jpeg encoding turned off\n");
}

static void linkedsemi_video_bufs_done(struct linkedsemi_ve *lsve,
				       enum vb2_buffer_state state);

static void linkedsemi_jpeg_hw_reset(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;
	u32 val = hwfuncs->vpn_rreg32(lsve, 0x1c28);

	linkedsemi_video_bufs_done(lsve, VB2_BUF_STATE_ERROR);

	hwfuncs->vpn_wreg32(lsve, 0x1c28, val | JENC_HW_SOFT_RESET);
	udelay(100);
	hwfuncs->vpn_wreg32(lsve, 0x1c28, val);
	udelay(100);

	lsve->hwfuncs->turn_off(lsve);

	linkedsemi_jpeg_config_csc(lsve);

	linkedsemi_jpeg_config_misc(lsve);

	linkedsemi_jpeg_config_core_ip(lsve);

	lsve->hwfuncs->turn_on(lsve);

	/* TODO: does vpn need reset as well ? */
	v4l2_dbg(1, debug, &lsve->v4l2_dev, "jpeg hw reset\n");
}

static void linkedsemi_jpeg_kickoff(struct linkedsemi_ve *lsve)
{
	// seems useless with out engineer's modify
	// [0] start/stop
	lsve->hwfuncs->jpeg_wreg32(lsve, 0x0800, 0x0000001);
}

static void linkedsemi_scratch_vram_base(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;
	struct resource *pr = &lsve->memres;
	u32 daddr;

	/* scratch the very VRAM base address */
	if (pr->start && resource_size(pr)) {
		daddr = pr->start;
	} else {
		daddr = 0xC0000000;
		dev_err(lsve->dev, "VRAM resource not prepared yet\n");
	}

	hwfuncs->vpn_wreg32(lsve, 0x9810, daddr);
	hwfuncs->vpn_wreg32(lsve, 0x9814, daddr);

	hwfuncs->vpn_wreg32(lsve, 0x983c, daddr);
	hwfuncs->vpn_wreg32(lsve, 0x9840, daddr);
	hwfuncs->vpn_wreg32(lsve, 0x9844, daddr);

	dev_info(lsve->dev, "%s: %d\n", __func__, __LINE__);
}

static void linkedsemi_ve_early_init(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;

	/*
	 * Enable relevant hardware modules first before
	 * do any further operation.
	 *
	 * TODO: we probably should only enable those actually
	 * get used for powersaving purpose.
	 */
	hwfuncs->vpn_wreg32(lsve, 0x1c00, 0xffffffff);

	hwfuncs->vpn_wreg32(lsve, 0x0c04, 0x10000004);

	/* background color */
	hwfuncs->vpn_wreg32(lsve, 0x0874, 0x80000000);

	linkedsemi_scratch_vram_base(lsve);

	/* initial disable the hardware interrupts */
	linkedsemi_video_disable_interrupts(lsve);

	/*
	 * initial disable the wdma hardware on start
	 */
	linkedsemi_wdma_stop(lsve);

	lsve->hwfuncs->turn_off(lsve);

	/* Initialize hardware */
	linkedsemi_jpeg_config_csc(lsve);

	linkedsemi_jpeg_config_misc(lsve);

	linkedsemi_jpeg_config_core_ip(lsve);

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s: %d\n", __func__, __LINE__);
}

static void
linkedsemi_ve_update_active_timing(struct linkedsemi_ve *lsve,
				   struct video_mode *dispmode)
{
	struct v4l2_bt_timings *timing = &lsve->active_timings;

	timing->width = dispmode->hactive;
	timing->hbackporch = dispmode->hback_porch;
	timing->hfrontporch = dispmode->hfront_porch;
	timing->hsync = dispmode->hsync;

	timing->height = dispmode->vactive;
	timing->vbackporch = dispmode->vback_porch;
	timing->vfrontporch = dispmode->vfront_porch;
	timing->vsync = dispmode->vsync;

	timing->interlaced = V4L2_DV_PROGRESSIVE;
	timing->polarities = V4L2_DV_VSYNC_POS_POL | V4L2_DV_HSYNC_POS_POL;

	timing->pixelclock = dispmode->pixelclock;
}


static void linkedsemi_ve_late_init(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;
	struct device *dev = lsve->dev;
	unsigned int w = lsve->width;
	unsigned int h = lsve->height;

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s: %d\n", __func__, __LINE__);

	/* driver private buffers */
	lsve->fb_id = 3;

#if defined(LARGE_DMA_ALLOCATION_IS_GOOD)
	ls_bo_alloc(dev, w, h, 4, ls_bo_clear, &lsve->fb[0]);
	ls_bo_alloc(dev, w, h, 4, ls_bo_draw_h, &lsve->fb[1]);
	ls_bo_alloc(dev, w, h, 4, ls_bo_draw_v, &lsve->fb[2]);
	ls_bo_alloc(dev, w, h, 4, ls_bo_draw_s, &lsve->fb[3]);
#endif

	/* important */
	ls_bo_alloc(dev, 4096, 1, 1, NULL, &lsve->jfif);


	if (modeset) {
		hwfuncs->modeset(lsve);

		if (enable_on_start) {
			linkedsemi_wdma_start(lsve, 0xC2000000, true);
			linkedsemi_jpeg_hw_turn_on(lsve);
		}
	}

	/* enable interrupts, ready to work */
	linkedsemi_video_enable_interrupts(lsve,
					   INTR_WDMA |
					   INTR_LINE_MEET |
					   INTR_VSYNC);
}

static void linkedsemi_ve_fini(struct linkedsemi_ve *lsve)
{
	linkedsemi_video_disable_interrupts(lsve);

#if defined(LARGE_DMA_ALLOCATION_IS_GOOD)
	ls_bo_free(lsve->dev, &lsve->fb[0]);
	ls_bo_free(lsve->dev, &lsve->fb[1]);
	ls_bo_free(lsve->dev, &lsve->fb[2]);
	ls_bo_free(lsve->dev, &lsve->fb[3]);
#endif

	ls_bo_free(lsve->dev, &lsve->jfif);
}


static void linkedsemi_vpn_rdma_config(struct linkedsemi_ve *lsve,
				       dma_addr_t daddr)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;

	hwfuncs->vpn_wreg32(lsve, 0x9800, 0x00000003);
	hwfuncs->vpn_wreg32(lsve, 0x9804, 0x00000002);
	hwfuncs->vpn_wreg32(lsve, 0x9804, 0x00000004);
	hwfuncs->vpn_wreg32(lsve, 0x980c, daddr);

	hwfuncs->vpn_wreg32(lsve, 0x9818, lsve->width * 4);
	hwfuncs->vpn_wreg32(lsve, 0x9824, lsve->width * 4);
	hwfuncs->vpn_wreg32(lsve, 0x9830, lsve->height);
	/*
	 * 0 : one channel enabled to scan one memory region
	 * 4 : osd 32bits
	 * 0 : 4:4:4
	 * => 00_100_000b => 0x20
	 */
	hwfuncs->vpn_wreg32(lsve, 0x9834, 0x00000020); //  8888 x1/x4
	/* Channel 1 enable */
	hwfuncs->vpn_wreg32(lsve, 0x9808, 0x01);
}

static void linkedsemi_vpn_otc_enable(struct linkedsemi_ve *lsve)
{
	lsve->hwfuncs->vpn_wreg32(lsve, 0x0c00, 0xc70400e1);
}

static void linkedsemi_vpn_otc_disable(struct linkedsemi_ve *lsve)
{
	lsve->hwfuncs->vpn_wreg32(lsve, 0x0c00, 0xc70400e0);
}

static void linkedsemi_modeset_all(struct linkedsemi_ve *lsve)
{
	int ret;

	ret = linkedsemi_video_modeset(lsve, &lsve->dispmode);
	if (!ret) {
		/*
		 * update the active timings once we have successfully
		 * upgrade the hardware. Which act as tracking hw states
		 * purpose.
		 */
		linkedsemi_ve_update_active_timing(lsve, &lsve->dispmode);
	}
}

static const struct linkedsemi_ve_hw_funcs linkedsemi_ve_hwops = {
	.early_init = linkedsemi_ve_early_init,
	.late_init = linkedsemi_ve_late_init,
	.fini = linkedsemi_ve_fini,
	.turn_on = linkedsemi_jpeg_hw_turn_on,
	.turn_off = linkedsemi_jpeg_hw_turn_off,
	.otc_enable = linkedsemi_vpn_otc_enable,
	.otc_disable = linkedsemi_vpn_otc_disable,
	.config_rdma = linkedsemi_vpn_rdma_config,
	.config_csc = linkedsemi_jpeg_config_csc,
	.upload_qtable = linkedsemi_jpeg_upload_qtable,
	.upload_htable = linkedsemi_jpeg_upload_htable,
	.dump_qtable = linkedsemi_jpeg_dump_qtable,
	.dump_htable = linkedsemi_jpeg_dump_htable,
	.kickoff = linkedsemi_jpeg_kickoff,
	.reset = linkedsemi_jpeg_hw_reset,
	.modeset = linkedsemi_modeset_all,

	.vpn_rreg32 = linkedsemi_vpn_rreg32,
	.vpn_wreg32 = linkedsemi_vpn_wreg32,
	.jpeg_rreg32 = linkedsemi_jpeg_rreg32,
	.jpeg_wreg32 = linkedsemi_jpeg_wreg32,
};


/* ---------------------------------------------------------------------------
 * buffer queue maintainance
 */

static bool
linkedsemi_video_buffer_queue_is_empty(struct linkedsemi_ve *lsve)
{
	bool ret = false;
	unsigned long flags;

	spin_lock_irqsave(&lsve->lock, flags);
	if (list_empty(&lsve->buffer_list))
		ret = true;
	spin_unlock_irqrestore(&lsve->lock, flags);

	return ret;
}

/* get the head entry in the queue, return NULL if no entry left */
static struct linkedsemi_jpeg_buffer *
linkedsemi_video_buffer_queue_head(struct linkedsemi_ve *lsve)
{
	struct linkedsemi_jpeg_buffer *buf;
	unsigned long flags;

	spin_lock_irqsave(&lsve->lock, flags);
	if (list_empty(&lsve->buffer_list))
		buf = NULL;
	else
		buf = list_first_entry(&lsve->buffer_list,
				       struct linkedsemi_jpeg_buffer,
				       link);
	spin_unlock_irqrestore(&lsve->lock, flags);

	return buf;
}

static void
linkedsemi_video_buffer_queue_add(struct linkedsemi_ve *lsve,
				  struct linkedsemi_jpeg_buffer *jbuf)
{
	unsigned long flags;

	/* add at the tail */
	spin_lock_irqsave(&lsve->lock, flags);
	list_add_tail(&jbuf->link, &lsve->buffer_list);
	spin_unlock_irqrestore(&lsve->lock, flags);
}

static void
linkedsemi_video_buffer_queue_remove(struct linkedsemi_ve *lsve,
				     struct linkedsemi_jpeg_buffer *jbuf)
{
	unsigned long flags;

	spin_lock_irqsave(&lsve->lock, flags);
	list_del(&jbuf->link);
	spin_unlock_irqrestore(&lsve->lock, flags);
}

static int linkedsemi_ve_start_capture(struct linkedsemi_ve *lsve, bool new)
{
	struct linkedsemi_jpeg_buffer *buf;
	dma_addr_t daddr;

	buf = linkedsemi_video_buffer_queue_head(lsve);
	if (!buf) {
		/* should not happen ... */
		dev_err(lsve->dev, "No buffers in the queue, can't start\n");
		return -EPROTO;
	}

	daddr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);

	if (new) {
		linkedsemi_wdma_start(lsve, daddr, true);
		linkedsemi_jpeg_hw_turn_on(lsve);
	} else {
		linkedsemi_wdma_start(lsve, daddr, false);
	}

	set_bit(VIDEO_FRAME_ENCODING, &lsve->state);

	return 0;
}

static int linkedsemi_ve_stop_capture(struct linkedsemi_ve *lsve)
{
	lsve->hwfuncs->turn_off(lsve);

	linkedsemi_wdma_stop(lsve);

	clear_bit(VIDEO_FRAME_ENCODING, &lsve->state);

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "stop capture\n");

	return 0;
}

/* --------------------------------------------------------------------------
 * Resize: need do this when the host do modeset (set new display mode)
 */

static int linkedsemi_bo_realloc(struct linkedsemi_ve *lsve)
{
#if defined(LARGE_DMA_ALLOCATION_IS_GOOD)
	struct ls_bo fb0;
	struct ls_bo fb1;
	struct ls_bo fb2;
	struct ls_bo fb3;

	ls_bo_alloc(lsve->dev, lsve->width, lsve->height, 4, ls_bo_clear, &fb0);
	ls_bo_alloc(lsve->dev, lsve->width, lsve->height, 4, ls_bo_draw_h, &fb1);
	ls_bo_alloc(lsve->dev, lsve->width, lsve->height, 4, ls_bo_draw_v, &fb2);
	ls_bo_alloc(lsve->dev, lsve->width, lsve->height, 4, ls_bo_draw_s, &fb3);

	// do some adjustment if hardware is in using the bo

	ls_bo_free(lsve->dev, &lsve->fb[0]);
	ls_bo_free(lsve->dev, &lsve->fb[1]);
	ls_bo_free(lsve->dev, &lsve->fb[2]);
	ls_bo_free(lsve->dev, &lsve->fb[3]);

	lsve->fb[0] = fb0;
	lsve->fb[1] = fb1;
	lsve->fb[2] = fb2;
	lsve->fb[3] = fb3;
#endif

	return 0;
}

static void linkedsemi_video_resize(struct linkedsemi_ve *lsve)
{
	struct v4l2_bt_timings *timing = &lsve->active_timings;
	unsigned int w, h;

	// 4 byte per pixel
	w = lsve->hwfuncs->vpn_rreg32(lsve, 0x9818) / 4;
	h = lsve->hwfuncs->vpn_rreg32(lsve, 0x9830);

	if (h < 480 || h > 1200 || w < 640 || w > 2048) {
		dev_err(lsve->dev, "unsupported resolution: %ux%u\n", w, h);
		return;
	}

	if ((w != timing->width) || (h != timing->height)) {
		v4l2_dbg(1, debug, &lsve->v4l2_dev,
			 "host display mode %ux%u differ from local %ux%u\n",
			 w, h, timing->width, timing->height);

		// do update then ...
		lsve->width = w;
		lsve->height = h;
		lsve->max_compressed_size = (w * h * 3) / 2;

		/* TODO: resize */
		timing->width = w;
		timing->height = h;

		linkedsemi_bo_realloc(lsve);
	}
}


/* --------------------------------------------------------------------------
 * VB2 Queue Operations
 */

static int
linkedsemi_vb2_queue_setup(struct vb2_queue *q,
			   unsigned int *num_buffers,
			   unsigned int *num_planes,
			   unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct linkedsemi_ve *lsve = vb2_get_drv_priv(q);

	if (*num_planes) {
		if (sizes[0] < lsve->max_compressed_size)
			return -EINVAL;

		return 0;
	}

	*num_planes = 1;
	sizes[0] = lsve->max_compressed_size;

	return 0;
}

static int linkedsemi_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct linkedsemi_ve *lsve = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < lsve->max_compressed_size)
		return -EINVAL;

	return 0;
}

static void linkedsemi_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct linkedsemi_ve *lsve = vb2_get_drv_priv(vb->vb2_queue);
	struct linkedsemi_jpeg_buffer *jbuf = to_linkedsemi_jpeg_buffer(vbuf);
	bool was_empty = linkedsemi_video_buffer_queue_is_empty(lsve);

	linkedsemi_video_buffer_queue_add(lsve, jbuf);

	v4l2_dbg(3, debug, &lsve->v4l2_dev, "Buffer%d enqueued\n", vb->index);

	if (test_bit(VIDEO_STREAMING, &lsve->state)) {
		if (was_empty) {
			v4l2_dbg(1, debug, &lsve->v4l2_dev,
				 "buffer queue was empty before\n");
			if (!test_bit(VIDEO_FRAME_ENCODING, &lsve->state)) {
				v4l2_dbg(1, debug, &lsve->v4l2_dev,
					 "JPEG IP was idle, fire now\n");
				linkedsemi_ve_start_capture(lsve, true);
			}
		}
	}
}


static void linkedsemi_video_bufs_done(struct linkedsemi_ve *lsve,
				       enum vb2_buffer_state state)
{
	struct linkedsemi_jpeg_buffer *buf;
	unsigned long flags;

	spin_lock_irqsave(&lsve->lock, flags);
	list_for_each_entry(buf, &lsve->buffer_list, link)
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	INIT_LIST_HEAD(&lsve->buffer_list);
	spin_unlock_irqrestore(&lsve->lock, flags);
}


static int
linkedsemi_vb2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct linkedsemi_ve *lsve = vb2_get_drv_priv(q);
	int ret;

	lsve->sequence = 0;
	lsve->start_time = ktime_get();

	set_bit(VIDEO_STREAMING, &lsve->state);

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "Userspace request to start encoding, %u buffers queued\n",
		 count);

	/* initial state is seen as new configuration arrived */
	ret = linkedsemi_ve_start_capture(lsve, true);
	if (ret) {
		linkedsemi_video_bufs_done(lsve, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	return 0;
}

static void linkedsemi_vb2_stop_streaming(struct vb2_queue *q)
{
	struct linkedsemi_ve *lsve = vb2_get_drv_priv(q);
	s64 ms, second;
	int rc;

	clear_bit(VIDEO_STREAMING, &lsve->state);

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "Userspace request to stop encoding\n");

	/* wait hardware finished encoding before quit */
	rc = wait_event_timeout(lsve->wait,
				!test_bit(VIDEO_FRAME_ENCODING, &lsve->state),
				STOP_TIMEOUT);
	if (!rc) {
		dev_warn(lsve->dev, "Timed out when stopping streaming\n");

		/*
		 * Need to force stop any DMA and try and get HW into a good
		 * state for future calls to start streaming again.
		 */
		// linkedsemi_jpeg_update_regs(lsve);
	}

	lsve->now_time = ktime_get();

	ms = ktime_ms_delta(lsve->now_time, lsve->start_time);
	second = ms / 1000;
	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%lld.%lld second eclipsed, %lld frames produced\n",
		 second, ms - second * 1000, lsve->sequence);

	linkedsemi_video_bufs_done(lsve, VB2_BUF_STATE_ERROR);
}

/*
 * If user explicitly request a complete jpeg file rather than raw ECS
 * data, we should pack it with respect to the JFIF file specification.
 */
static void linkedsemi_vb2_buf_finish(struct vb2_buffer *vb)
{
	struct linkedsemi_ve *lsve;

	if (vb->state != VB2_BUF_STATE_DONE)
		return;

	lsve = vb2_get_drv_priv(vb->vb2_queue);
	if (lsve->format == V4L2_PIX_FMT_JPGL)
		return;

	if (lsve->format == V4L2_PIX_FMT_JPEG) {
		struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
		struct linkedsemi_jpeg_buffer *jbuf = to_linkedsemi_jpeg_buffer(vbuf);

		jbuf->base = vb2_plane_vaddr(vb, 0);
		jbuf->off = 0;

		linkedsemi_jpeg_write_header(lsve, jbuf);

		linkedsemi_jpeg_write_footer(lsve, jbuf);

		v4l2_dbg(3, debug, &lsve->v4l2_dev,
			 "Buffer%d finished, base vaddr: %p, offset: %u\n",
		         vb->index, jbuf->base, jbuf->off);
	}
}

static const struct vb2_ops linkedsemi_video_vb2_ops = {
	.queue_setup = linkedsemi_vb2_queue_setup,
	.buf_prepare = linkedsemi_vb2_buf_prepare,
	.buf_queue = linkedsemi_vb2_buf_queue,
	.buf_finish = linkedsemi_vb2_buf_finish,
	.start_streaming = linkedsemi_vb2_start_streaming,
	.stop_streaming = linkedsemi_vb2_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

/* -------------------------------------------------------------------------
 *  file operations
 */

static int linkedsemi_video_open(struct file *file)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);
	int ret = 0;

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%s: open by process: %s (pid: %d)\n",
		 __func__, current->comm, current->pid);

	mutex_lock(&lsve->video_lock);

	ret = v4l2_fh_open(file);
	if (ret)
		goto err_out;

	if (v4l2_fh_is_singular_file(file)) {
		/* Set timings since the device is being opened for the first time */
		linkedsemi_video_resize(lsve);
	}

err_out:
	mutex_unlock(&lsve->video_lock);

	return ret;
}

static int linkedsemi_video_release(struct file *file)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);
	int ret = 0;

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%s: released by process: %s (pid: %d)\n",
		 __func__, current->comm, current->pid);

	mutex_lock(&lsve->video_lock);

	if (v4l2_fh_is_singular_file(file)) {
		set_bit(VIDEO_STOPPED, &lsve->state);
		clear_bit(VIDEO_FRAME_ENCODING, &lsve->state);

		if (cancel_delayed_work_sync(&lsve->resize_worker))
			v4l2_dbg(1, debug, &lsve->v4l2_dev,
				 "dwork was pending, canceled now\n");

		lsve->state = 0;
	}

	ret = _vb2_fop_release(file, NULL);

	mutex_unlock(&lsve->video_lock);

	return ret;
}


static const struct v4l2_file_operations linkedsemi_video_v4l2_fops = {
	.owner = THIS_MODULE,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.open = linkedsemi_video_open,
	.release = linkedsemi_video_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

/**
 * V4L2 IOCTL Operations
 */

static int linkedsemi_vidioc_querycap(struct file *file, void *priv,
				      struct v4l2_capability *cap)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);

	strscpy(cap->driver, LINKEDEMI_VIDEO_DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "LinkedSemi JPEG Encoder", sizeof(cap->card));
	sprintf(cap->bus_info, "platform:%s", dev_name(lsve->dev));

	return 0;
}


static int linkedsemi_vidioc_enum_fmt_vid_cap(struct file *file,
					      void *priv,
					      struct v4l2_fmtdesc *f)
{
	/* Supported pixel formats - JPEG output only */
	static const struct v4l2_fmtdesc linkedsemi_video_formats[] = {
		{
			.index = 0,
			.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
			.flags = V4L2_FMT_FLAG_COMPRESSED,
			.description = "Standard JPEG Compressed Image",
			.pixelformat = V4L2_PIX_FMT_JPEG,
		},
		{
			.index = 1,
			.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
			.flags = V4L2_FMT_FLAG_COMPRESSED,
			.description = "Raw JPEG Compressed Data (ECS)",
			.pixelformat = V4L2_PIX_FMT_JPGL,
		}
	};

	const unsigned int num_formats = ARRAY_SIZE(linkedsemi_video_formats);

	if (f->index >= num_formats)
		return -EINVAL;

	*f = linkedsemi_video_formats[f->index];
	return 0;
}

static int linkedsemi_vidioc_get_format(struct file *file,
					void *priv,
					struct v4l2_format *fmt)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);
	struct v4l2_pix_format *pix = &fmt->fmt.pix;

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%s: type: 0x%x, %ux%u\n",
		 __func__, fmt->type, lsve->width, lsve->height);

	pix->width = lsve->width;
	pix->height = lsve->height;
	pix->pixelformat = lsve->format;
	pix->bytesperline = 0;
	pix->sizeimage = lsve->max_compressed_size;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	return 0;
}

static int linkedsemi_vidioc_valid_format(struct linkedsemi_ve *lsve,
					  struct v4l2_format *fmt)
{
	struct v4l2_pix_format *pix = &fmt->fmt.pix;

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s: trying %ux%u %s\n",
		 __func__, pix->width, pix->height,
		linkedsemi_jpeg_format_to_str(pix->pixelformat));

	switch (fmt->type) {
		case V4L2_BUF_TYPE_VIDEO_CAPTURE:
			break;
		default:
			return -EINVAL;
	}

	if ((pix->width > 1920) || (pix->height > 1080))
		return -EINVAL;
	if ((pix->width < 640) || (pix->height < 480))
		return -EINVAL;

	switch (pix->pixelformat) {
	case V4L2_PIX_FMT_MJPEG:
	case V4L2_PIX_FMT_JPEG:
	case V4L2_PIX_FMT_JPGL:
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int linkedsemi_vidioc_try_fmt_vid_cap(struct file *file,
					     void *priv,
					     struct v4l2_format *fmt)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);
	struct v4l2_pix_format *pix = &fmt->fmt.pix;
	int ret;

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%s: type: 0x%x\n", __func__, fmt->type);

	ret = linkedsemi_vidioc_valid_format(lsve, fmt);
	if (ret) {
		return ret;
	}

	pix->width = clamp(pix->width, 640, 1920);
	pix->height = clamp(pix->height, 480, 1080);
	pix->pixelformat = lsve->format;
	pix->bytesperline = 0;
	pix->sizeimage = pix->width * pix->height * 3 / 2;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->pixelformat = V4L2_PIX_FMT_JPEG;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;

	return 0;
}

static int linkedsemi_vidioc_set_format(struct file *file,
					void *priv,
					struct v4l2_format *fmt)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);
	struct v4l2_pix_format *pix = &fmt->fmt.pix;
	int ret;

	if (vb2_is_busy(&lsve->queue)) {
		v4l2_dbg(1, debug, &lsve->v4l2_dev, "busy\n");
		return -EBUSY;
	}

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s: %ux%u %s\n",
		 __func__, pix->width, pix->height,
		linkedsemi_jpeg_format_to_str(pix->pixelformat));

	ret = linkedsemi_vidioc_valid_format(lsve, fmt);
	if (ret) {
		return ret;
	}

	switch (pix->pixelformat) {
	case V4L2_PIX_FMT_MJPEG:
	case V4L2_PIX_FMT_JPEG:
		lsve->format = V4L2_PIX_FMT_JPEG;
		break;
	case V4L2_PIX_FMT_JPGL:
		lsve->format = V4L2_PIX_FMT_JPGL;
		break;
	default:
		lsve->format = V4L2_PIX_FMT_JPEG;
		return -EINVAL;
	}


	/* TODO: check */
	lsve->width = pix->width;
	lsve->height = pix->height;

	return 0;
}

static int linkedsemi_vidioc_get_parm(struct file *file,
				     void *fh,
				     struct v4l2_streamparm *a)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);

	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.readbuffers = 1;
	a->parm.capture.timeperframe.numerator = 1;
	a->parm.capture.timeperframe.denominator = lsve->frame_rate;

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s\n", __func__);

	return 0;
}

static int linkedsemi_vidioc_set_parm(struct file *file, void *fh,
				      struct v4l2_streamparm *a)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);
	unsigned int rate = 0;

	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.readbuffers = 1;

	if (a->parm.capture.timeperframe.numerator) {
		u32 den = a->parm.capture.timeperframe.denominator;
		u32 num = a->parm.capture.timeperframe.numerator;

		rate = den / num;
		v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s: den=%u, num=%u\n",
			 __func__, den, num);
	}

	if (!rate) {
		rate = 60;
		a->parm.capture.timeperframe.denominator = 60;
		a->parm.capture.timeperframe.numerator = 1;
	}

	lsve->frame_rate = rate;

	return 0;
}

static int
linkedsemi_vidioc_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *evs)
{
	struct v4l2_device *v4l2_dev = fh->vdev->v4l2_dev;

	v4l2_dbg(1, debug, v4l2_dev, "%s: subscribe event type %u\n",
		 __func__, evs->type);

	switch (evs->type) {
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, evs);
	}

	return v4l2_ctrl_subscribe_event(fh, evs);
}

/* -------------------------------------------------------------------------*/

static int linkedsemi_video_enum_input(struct file *file,
				       void *fh,
				       struct v4l2_input *inp)
{
	struct linkedsemi_ve *video = video_drvdata(file);

	if (inp->index)
		return -EINVAL;

	strscpy(inp->name, "Host video capture", sizeof(inp->name));
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	inp->capabilities = V4L2_IN_CAP_DV_TIMINGS;

	if (test_bit(VIDEO_FRAME_ENCODING, &video->state))
		inp->status = 0;
	else
		inp->status = V4L2_IN_ST_NO_SIGNAL;

	return 0;
}

static int linkedsemi_video_get_input(struct file *file,
				      void *fh,
				      unsigned int *i)
{
	*i = 0;

	return 0;
}

static int linkedsemi_video_set_input(struct file *file,
				      void *fh,
				      unsigned int i)
{
	if (i)
		return -EINVAL;

	return 0;
}

static int linkedsemi_video_enum_framesizes(struct file *file,
					    void *fh,
					    struct v4l2_frmsizeenum *fsize)
{
	// struct linkedsemi_ve *video = video_drvdata(file);

	if (fsize->index)
		return -EINVAL;

	switch (fsize->pixel_format) {
	case V4L2_PIX_FMT_JPEG:
		break;
	case V4L2_PIX_FMT_JPGL:
		break;
	default:
		return -EINVAL;
	}

	// fsize->discrete.width = video->width;
	// fsize->discrete.height = video->height;
	// fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	fsize->stepwise.min_width = 640;
	fsize->stepwise.max_width = 1920;
	fsize->stepwise.step_width = 1;
	fsize->stepwise.min_height = 480;
	fsize->stepwise.max_height = 1200;
	fsize->stepwise.step_height = 1;

	return 0;
}

static int
linkedsemi_video_enum_frameintervals(struct file *file,
				     void *fh,
				     struct v4l2_frmivalenum *fival)
{
	struct linkedsemi_ve *video = video_drvdata(file);

	if (fival->index)
		return -EINVAL;

	if (fival->width != video->active_timings.width ||
	    fival->height != video->active_timings.height)
		return -EINVAL;

	switch (fival->pixel_format) {
	case V4L2_PIX_FMT_JPEG:
		break;
	case V4L2_PIX_FMT_JPGL:
		break;
	default:
		return -EINVAL;
	}

	fival->type = V4L2_FRMIVAL_TYPE_CONTINUOUS;

	fival->stepwise.min.denominator = 60;
	fival->stepwise.min.numerator = 1;
	fival->stepwise.max.denominator = 1;
	fival->stepwise.max.numerator = 1;
	fival->stepwise.step = fival->stepwise.max;

	return 0;
}

/* ---------------------------------------------------------------------------
 * Digital Video timings etc
 */

static const struct v4l2_dv_timings_cap linkedsemi_dv_timings_cap = {
	.type = V4L2_DV_BT_656_1120,
	.bt = {
		.min_width = 640,
		.min_height = 480,
		.max_width = 1920,
		.max_height = 1200,
		.min_pixelclock = 6574080, /* 640 x 480 x 24Hz */
		.max_pixelclock = 148500000, /* 1920 x 1080 x 60Hz */
		.standards = V4L2_DV_BT_STD_CEA861 |
			     V4L2_DV_BT_STD_DMT |
			     V4L2_DV_BT_STD_CVT |
			     V4L2_DV_BT_STD_GTF,
		.capabilities = V4L2_DV_BT_CAP_PROGRESSIVE |
			        V4L2_DV_BT_CAP_REDUCED_BLANKING |
			        V4L2_DV_BT_CAP_CUSTOM,
	},
};

static int
linkedsemi_vidioc_dv_timings_cap(struct file *file,
				 void *fh,
				 struct v4l2_dv_timings_cap *cap)
{
	*cap = linkedsemi_dv_timings_cap;

	return 0;
}


static int
linkedsemi_vidioc_enum_dv_timings(struct file *file,
				  void *fh,
				  struct v4l2_enum_dv_timings *timings)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);
	v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s\n", __func__);

	return v4l2_enum_dv_timings_cap(timings,
					&linkedsemi_dv_timings_cap,
					NULL, NULL);
}

static int linkedsemi_vidioc_query_dv_timings(struct file *file,
					      void *fh,
					      struct v4l2_dv_timings *timings)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);

	/*
	 * This blocks only if the driver is currently in the process of
	 * detecting a new resolution; in the event of no signal or timeout
	 * this function is woken up.
	 */
	if (file->f_flags & O_NONBLOCK) {
		if (test_bit(VIDEO_RES_CHANGING, &lsve->state))
			return -EAGAIN;
	} else {
		int rc;
		rc = wait_event_interruptible(lsve->wait,
					      !test_bit(VIDEO_RES_CHANGING, &lsve->state));
		if (rc)
			return -EINTR;
	}

	// timings->type = V4L2_DV_BT_STD_DMT;
	timings->type = V4L2_DV_BT_656_1120;
	timings->bt = lsve->active_timings;

	// TODO: track input status
	return 0;
}

static int
linkedsemi_vidioc_get_dv_timings(struct file *file,
				 void *fh,
				 struct v4l2_dv_timings *timings)
{
	struct linkedsemi_ve *lsve = video_drvdata(file);

	timings->type = V4L2_DV_BT_656_1120;
	timings->bt = lsve->active_timings;

	return 0;
}

static int
linkedsemi_video_set_dv_timings(struct file *file,
				void *fh,
				struct v4l2_dv_timings *timings)
{
	struct linkedsemi_ve *video = video_drvdata(file);

	v4l2_dbg(1, debug, &video->v4l2_dev, "set new timings(%dx%d)\n",
		 timings->bt.width, timings->bt.height);

	if (timings->bt.width == video->active_timings.width &&
	    timings->bt.height == video->active_timings.height)
		return 0;

	if (vb2_is_busy(&video->queue))
		return -EBUSY;

	video->active_timings = timings->bt;

	// linkedsemi_video_set_resolution(video);

	video->width = timings->bt.width;
	video->height = timings->bt.height;
	video->max_compressed_size = video->width * video->height * 3 / 2;

	timings->type = V4L2_DV_BT_656_1120;

	return 0;
}


static const struct v4l2_ioctl_ops linkedsemi_video_ioctls = {
	.vidioc_querycap = linkedsemi_vidioc_querycap,
	.vidioc_enum_fmt_vid_cap = linkedsemi_vidioc_enum_fmt_vid_cap,
	.vidioc_g_fmt_vid_cap = linkedsemi_vidioc_get_format,
	.vidioc_s_fmt_vid_cap = linkedsemi_vidioc_set_format,
	.vidioc_try_fmt_vid_cap = linkedsemi_vidioc_try_fmt_vid_cap,

	.vidioc_g_parm = linkedsemi_vidioc_get_parm,
	.vidioc_s_parm = linkedsemi_vidioc_set_parm,

	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,

	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,

	.vidioc_enum_input = linkedsemi_video_enum_input,
	.vidioc_g_input = linkedsemi_video_get_input,
	.vidioc_s_input = linkedsemi_video_set_input,

	.vidioc_enum_framesizes = linkedsemi_video_enum_framesizes,
	.vidioc_enum_frameintervals = linkedsemi_video_enum_frameintervals,

	.vidioc_s_dv_timings = linkedsemi_video_set_dv_timings,
	.vidioc_g_dv_timings = linkedsemi_vidioc_get_dv_timings,

	.vidioc_dv_timings_cap = linkedsemi_vidioc_dv_timings_cap,
	.vidioc_query_dv_timings = linkedsemi_vidioc_query_dv_timings,
	.vidioc_enum_dv_timings = linkedsemi_vidioc_enum_dv_timings,

	.vidioc_subscribe_event = linkedsemi_vidioc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

#define LSVE_IRQ_MSG_MODESET       0xFFAA0000
#define LSVE_IRQ_MSG_START         0xFFBB0000
#define LSVE_IRQ_MSG_STOP          0xFFEE0000
#define LSVE_IRQ_MSG_RESET         0xFFCC0000

static bool linkedsemi_video_is_resolution_changed(struct linkedsemi_ve *lsve)
{
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;
	unsigned int w, h;

	w = hwfuncs->vpn_rreg32(lsve, 0x9818);
	h = hwfuncs->vpn_rreg32(lsve, 0x9830);

	if (w != (lsve->width * 4))
		return true;

	if (h != lsve->height)
		return true;

	/* hack for testing purpose */
	lsve->scratch = hwfuncs->vpn_rreg32(lsve, 0x0c08);
	if ((lsve->scratch & 0xFFFF0000) == LSVE_IRQ_MSG_MODESET) {
		return true;
	}

	return false;
}


static void linkedsemi_resize_worker_func(struct work_struct *work)
{
	struct delayed_work *dwork = to_delayed_work(work);
	struct linkedsemi_ve *lsve = container_of(dwork, struct linkedsemi_ve, resize_worker);

	/* Exit early in case no clients remain */
	if (test_bit(VIDEO_STOPPED, &lsve->state)) {
		v4l2_dbg(1, debug, &lsve->v4l2_dev,
			 "video hw stopped: all clients have been gone\n");
		goto done;
	}

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "resolution changed\n");

	/* Issue resolution changed event */
	static const struct v4l2_event resev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};
	v4l2_event_queue(&lsve->vdev, &resev);

	linkedsemi_video_resize(lsve);

done:
	clear_bit(VIDEO_RES_CHANGING, &lsve->state);
	wake_up_interruptible_all(&lsve->wait);
}

/* ---------------------------------------------------------------------------
 * IRQ
 */

/* redefine/hack line meet interrupt as resolution changed irq */
static void linkedsemi_video_line_meet_handler(struct linkedsemi_ve *lsve)
{
	/* check if video resolution changed */
	if (linkedsemi_video_is_resolution_changed(lsve)) {
		v4l2_dbg(1, debug, &lsve->v4l2_dev,
			 "video resolution changed\n");

		set_bit(VIDEO_RES_CHANGING, &lsve->state);

		clear_bit(VIDEO_FRAME_ENCODING, &lsve->state);

		linkedsemi_video_bufs_done(lsve, VB2_BUF_STATE_ERROR);

		schedule_delayed_work(&lsve->resize_worker, 0);
	}

	/* clear the line meet interrupt, which is oneshot style */
	lsve->hwfuncs->vpn_wreg32(lsve, 0x0c08, 0xFFFFFFFF);

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "LINEMEET interrupt at %x, command code=%x\n",
		 lsve->scratch & 0xFFFF, lsve->scratch >> 16);
}

static unsigned int
linkedsemi_jpeg_compressed_size(struct linkedsemi_ve *lsve,
				struct linkedsemi_jpeg_buffer *buf)
{
	unsigned int size = lsve->hwfuncs->vpn_rreg32(lsve, 0x1c14);

	buf->ecs_size = size;

	if (lsve->format == V4L2_PIX_FMT_JPEG) {
		/* JPEG Header + raw stream (ecs) + terminator (0xFF 0xD9) */
		size = size + linkedsemi_jpeg_header_size(lsve) + 2;
	}

	vb2_set_plane_payload(&buf->vb.vb2_buf, 0, size);

	v4l2_dbg(2, debug, &lsve->v4l2_dev,
		"size: ecs=%u total=%u\n", buf->ecs_size, size);

	return size;
}

static irqreturn_t linkedsemi_video_isr(int irq, void *data)
{
	struct linkedsemi_ve *lsve = (struct linkedsemi_ve *)data;
	const struct linkedsemi_ve_hw_funcs *hwfuncs = lsve->hwfuncs;

	u32 status;

	status = hwfuncs->vpn_rreg32(lsve, 0x4004);

	/*
	 * write "1" to clear ALL interrupt
	 */
	hwfuncs->vpn_wreg32(lsve, 0x4004, status);

	WRITE_ONCE(lsve->intr_status, status);

	if (status & INTR_WDMA) {
		atomic64_inc(&lsve->wdma_finish_counter);
		v4l2_dbg(2, debug, &lsve->v4l2_dev, "WDMA INT: %llu\n",
			 atomic64_read(&lsve->wdma_finish_counter));

		if (lsve->dirty) {
			u32 ncol = lsve->ncol - 1;
			u32 interval = lsve->restart_interval;

			// bit[2] enable restart marker
			// bit[1:0] Ncol (3 - 1) for RGB image
			if (interval) {
				hwfuncs->jpeg_wreg32(lsve, 0x0804, BIT(2) | ncol);
				hwfuncs->jpeg_wreg32(lsve, 0x080C, interval - 1);
			} else {
				hwfuncs->jpeg_wreg32(lsve, 0x0804, ncol);
				hwfuncs->jpeg_wreg32(lsve, 0x080C, 0);
			}

			lsve->dirty = false;
		}
	}

	if (status & INTR_LINE_MEET) {
		atomic64_inc(&lsve->line_meet_counter);
		v4l2_dbg(2, debug, &lsve->v4l2_dev, "LINEMEET INT: %llu\n",
			atomic64_read(&lsve->line_meet_counter));
	}

	if (status & INTR_VSYNC) {
		u64 vsync = atomic64_inc_return(&lsve->vsync_counter);

		if (lsve->has_waiter) {
			wake_up_interruptible_all(&lsve->wait);
			lsve->has_waiter = false;
		}

		v4l2_dbg(3, debug, &lsve->v4l2_dev, "VSYNC INT: %llu\n",
			 vsync);
	}

	atomic64_inc(&lsve->interrupt_counter);

	v4l2_dbg(4, debug, &lsve->v4l2_dev, "irq status: 0x%x\n", status);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t
linkedsemi_video_irq_threaded_handler(int irq, void *dev_id)
{
	struct linkedsemi_ve *lsve = (struct linkedsemi_ve *)dev_id;
	u32 intr_status = READ_ONCE(lsve->intr_status);

	WRITE_ONCE(lsve->intr_status, 0x0);

	/* wdma0 write complete interrupt */
	if (intr_status & INTR_WDMA) {
		/* current buffer */
		struct linkedsemi_jpeg_buffer *cbuf;

		/*
		 * To achieve reduced framerate and save network bandwidth
		 *
		 * hack here to hold the buffer, block it back to userspace
		 * until the very next frame. Reduced 50% equivalently
		 */
		if ((lsve->frame_rate >= 29) && (lsve->frame_rate <= 31)) {
			if (atomic64_read(&lsve->wdma_finish_counter) & 0x01)
				goto fini_wdma_handling;
		}

		cbuf = linkedsemi_video_buffer_queue_head(lsve);
		if (!cbuf) {
			/* should not be empty here... */
			v4l2_dbg(1, debug, &lsve->v4l2_dev,
				 "buffer queue is empty, stop\n");
			linkedsemi_ve_stop_capture(lsve);
			goto fini_wdma_handling;
		}

		linkedsemi_jpeg_compressed_size(lsve, cbuf);

		cbuf->vb.vb2_buf.timestamp = ktime_get_ns();
		cbuf->vb.sequence = lsve->sequence++;
		cbuf->vb.field = V4L2_FIELD_NONE;

		linkedsemi_video_buffer_queue_remove(lsve, cbuf);
		vb2_buffer_done(&cbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);

		if (test_bit(VIDEO_STREAMING, &lsve->state)) {
			int ret;

			ret = linkedsemi_ve_start_capture(lsve, false);
			if (ret) {
				v4l2_dbg(1, debug, &lsve->v4l2_dev,
					 "No idle buffer queued\n");
				linkedsemi_ve_stop_capture(lsve);
			}
		}
	}

fini_wdma_handling:
	if (intr_status & INTR_LINE_MEET)
		linkedsemi_video_line_meet_handler(lsve);

	return IRQ_HANDLED;
}


/* --------------------------------------------------------------------------
 * Initial
 */

/* default format & working mode etc */
static int linkedsemi_video_get_default_parameters(struct linkedsemi_ve *lsve)
{
	struct video_mode *bvm = &lsve->dispmode;
	struct device *dev = lsve->dev;
	struct device_node *dn = dev->of_node;
	unsigned int framerate;
	int ret;

	/* default format & boot resolution etc */
	if (modenum) {
		bvm->hback_porch = 148;
		bvm->hfront_porch = 88;
		bvm->hsync = 44;
		bvm->hactive = 1920;

		bvm->vback_porch = 36;
		bvm->vfront_porch = 4;
		bvm->vsync = 5;
		bvm->vactive = 1080;

		bvm->pixelclock = 148500000;
	} else {
		bvm->hback_porch = 88;
		bvm->hfront_porch = 40;
		bvm->hsync = 128;
		bvm->hactive = 800;

		bvm->vback_porch = 23;
		bvm->vfront_porch = 1;
		bvm->vsync = 4;
		bvm->vactive = 600;

		bvm->pixelclock = 40000000;
	}

	lsve->width = bvm->hactive;
	lsve->height = bvm->vactive;
	lsve->max_compressed_size = (lsve->width * lsve->height * 3) / 2;

	ret = of_property_read_u32(dn, "framerate", &framerate);
	if (!ret && (framerate >= 15) && (framerate <= 120)) {
		lsve->frame_rate = framerate;
	} else {
		lsve->frame_rate = 60;
	}

	/* default compression format */
	const char *jpgfmt = NULL;
	ret = of_property_read_string(dn, "format", &jpgfmt);
	if (ret || (jpgfmt == NULL))
		lsve->format = V4L2_PIX_FMT_JPEG;
	else if (!strncmp(jpgfmt, "jpeg", 4))
		lsve->format = V4L2_PIX_FMT_JPEG;
	else if (!strncmp(jpgfmt, "jpgl", 4))
		lsve->format = V4L2_PIX_FMT_JPGL;
	else
		lsve->format = V4L2_PIX_FMT_JPEG;


	const char *subsampling = NULL;
	ret = of_property_read_string(dn, "subsampling", &subsampling);
	if (ret || (subsampling == NULL))
		lsve->subsample = V4L2_JPEG_CHROMA_SUBSAMPLING_444;
	else if (!strncmp(subsampling, "yuv444", 6))
		lsve->subsample = V4L2_JPEG_CHROMA_SUBSAMPLING_444;
	else if (!strncmp(subsampling, "yuv420", 6))
		lsve->subsample = V4L2_JPEG_CHROMA_SUBSAMPLING_420;
	else if (!strncmp(subsampling, "yuv422", 6))
		lsve->subsample = V4L2_JPEG_CHROMA_SUBSAMPLING_422;
	else
		lsve->subsample = V4L2_JPEG_CHROMA_SUBSAMPLING_444;

	ret = of_property_read_u32(dn, "restart_interval", &lsve->restart_interval);
	if (ret) {
		lsve->restart_interval = 0;
	}

	dev_info(dev, "restart interval: %u\n", lsve->restart_interval);

	/* Y, Cb, Cr */
	lsve->ncol = 3;

	return 0;
}

/* ---------------------------------------------------------------------------
 * ctrls: for control comppression quality and chroma subsampling etc
 */

static int linkedsemi_ctrl_op_set(struct v4l2_ctrl *ctrl)
{
	struct linkedsemi_ve *lsve = container_of(ctrl->handler,
						  struct linkedsemi_ve,
						  ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_JPEG_COMPRESSION_QUALITY:
		lsve->jpeg_quality = ctrl->val;
		v4l2_dbg(1, debug, &lsve->v4l2_dev, "set jpeg quality: %u\n",
			 lsve->jpeg_quality);
		break;
	case V4L2_CID_JPEG_CHROMA_SUBSAMPLING:
		/*
		 * hardware support has some problem for other subsampling,
		 *
		 * Ignore userspace request here as this has impact on JFIF
		 * header generation. So it will always hardcode to YUV444
		 * at probe time.
		 */

#if 0
		lsve->subsample = ctrl->val;
		if (test_bit(VIDEO_STREAMING, &lsve->state))
			linkedsemi_jpeg_update_regs(lsve);
#endif
		v4l2_dbg(1, debug, &lsve->v4l2_dev, "chroma subsamling: %s\n",
			 linkedsemi_jpeg_subsample_to_str(ctrl->val));
		break;
	case V4L2_CID_JPEG_RESTART_INTERVAL:
		lsve->restart_interval = ctrl->val;
		lsve->dirty = true;
		v4l2_dbg(1, debug, &lsve->v4l2_dev, "restart interval: %u\n",
			 ctrl->val);
#if 0
		if (test_bit(VIDEO_STREAMING, &lsve->state))
			linkedsemi_jpeg_update_regs(lsve);
#endif
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int linkedsemi_ctrl_op_get(struct v4l2_ctrl *ctrl)
{
	struct linkedsemi_ve *lsve = container_of(ctrl->handler,
						  struct linkedsemi_ve,
						  ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_JPEG_COMPRESSION_QUALITY:
		ctrl->val = lsve->jpeg_quality;
		break;
	case V4L2_CID_JPEG_CHROMA_SUBSAMPLING:
		ctrl->val = lsve->subsample;
		break;
	case V4L2_CID_JPEG_RESTART_INTERVAL:
		ctrl->val = lsve->restart_interval;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops linkedsemi_video_ctrl_ops = {
	.s_ctrl = linkedsemi_ctrl_op_set,
	.g_volatile_ctrl = linkedsemi_ctrl_op_get,
};

static void linkedsemi_video_ctrls_init(struct linkedsemi_ve *lsve)
{
	struct v4l2_ctrl_handler *handler = &lsve->ctrl_handler;
	struct v4l2_device *v4l2_dev = &lsve->v4l2_dev;

	v4l2_ctrl_handler_init(handler, 3);

	v4l2_ctrl_new_std(handler,
			  &linkedsemi_video_ctrl_ops,
			  V4L2_CID_JPEG_RESTART_INTERVAL,
			  0, 100, 1, 0);

	v4l2_ctrl_new_std(handler,
			  &linkedsemi_video_ctrl_ops,
			  V4L2_CID_JPEG_COMPRESSION_QUALITY,
			  0, 99, 1, 50);

	v4l2_ctrl_new_std_menu(handler,
			       &linkedsemi_video_ctrl_ops,
			       V4L2_CID_JPEG_CHROMA_SUBSAMPLING,
			       V4L2_JPEG_CHROMA_SUBSAMPLING_420,
			       ~(BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_444) |
			         BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_422) |
			         BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_420)),
			       V4L2_JPEG_CHROMA_SUBSAMPLING_444);

	v4l2_dev->ctrl_handler = handler;
}

static void linkedsemi_video_ctrls_fini(struct linkedsemi_ve *lsve)
{
	v4l2_ctrl_handler_free(&lsve->ctrl_handler);
}

/* --------------------------------------------------------------------------
 * clock
 */

#if defined(LINKEDSEMI_VIDEO_CLK)

static int linkedsemi_video_clk_init(struct linkedsemi_ve *video)
{
	struct device *dev = video->dev;
	int ret;

	video->sysclk = devm_clk_get(dev, "sysclk");
	if (IS_ERR(video->sysclk)) {
		ret = PTR_ERR(video->sysclk);
		dev_err(dev, "Failed to get sysclk: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(video->sysclk);
	if (ret) {
		dev_err(dev, "prepare enable failed\n");
		return ret;
	}

	video->state = VIDEO_CLOCKS_ON;

	msleep(50);

	dev_info(dev, "sysclk rate=%ld\n", clk_get_rate(video->sysclk));

	return ret;
}

static void linkedsemi_video_clk_fini(struct linkedsemi_ve *video)
{
	struct clk *sysclk = video->sysclk;

	clk_disable_unprepare(sysclk);

	dev_info(video->dev, "Release sysclk\n");
}

#endif

/* ---------------------------------------------------------------------------
 * memory
 */

static int linkedsemi_get_vram_res(struct linkedsemi_ve *lsve)
{
	struct device *dev = lsve->dev;
	struct resource *pr = &lsve->memres;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np) {
		dev_err(dev, "No memory region\n");
		return -ENODEV;
	}

	ret = of_address_to_resource(np, 0, pr);
	of_node_put(np);
	if (ret) {
		dev_err(dev, "No memory address assigned to the region\n");
		return ret;
	}

	dev_info(dev, "VRAM: 0x%llx@%llx\n", pr->start, resource_size(pr));

	return 0;
}


/* ---------------------------------------------------------------------------
 * Probe
 */

static int linkedsemi_jpeg_driver_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct linkedsemi_ve *lsve;
	int ret;

	lsve = devm_kzalloc(dev, sizeof(*lsve), GFP_KERNEL);
	if (!lsve)
		return -ENOMEM;

	lsve->dev = dev;
	lsve->hwfuncs = &linkedsemi_ve_hwops;

#if defined(LINKEDSEMI_VIDEO_CLK)
	ret = linkedsemi_video_clk_init(lsve);
	if (ret)
		return ret;
#endif

	atomic64_set(&lsve->vsync_counter, 0);
	atomic64_set(&lsve->line_meet_counter, 0);
	atomic64_set(&lsve->wdma_finish_counter, 0);
	atomic64_set(&lsve->interrupt_counter, 0);

	spin_lock_init(&lsve->lock);
	mutex_init(&lsve->video_lock);
	init_waitqueue_head(&lsve->wait);

	INIT_LIST_HEAD(&lsve->buffer_list);

	INIT_DELAYED_WORK(&lsve->resize_worker, linkedsemi_resize_worker_func);

	linkedsemi_video_get_default_parameters(lsve);

	/* Map VPN register space */
	lsve->regs_vpn = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lsve->regs_vpn)) {
		dev_err(dev, "Failed to map registers\n");
		return PTR_ERR(lsve->regs_vpn);
	}

	/* Map jpeg register space */
	lsve->regs_jpeg = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(lsve->regs_jpeg)) {
		dev_err(dev, "Failed to map registers\n");
		return PTR_ERR(lsve->regs_jpeg);
	}

	ret = linkedsemi_get_vram_res(lsve);
	if (ret)
		return ret;

	lsve->irq = platform_get_irq(pdev, 0);
	if (lsve->irq < 0) {
		dev_err(dev, "No IRQ resource\n");
		return lsve->irq;
	}

	dev_info(dev, "IRQ: %d\n", lsve->irq);

	/* Register IRQ handler */
	ret = devm_request_threaded_irq(dev,
					lsve->irq,
					linkedsemi_video_isr,
					linkedsemi_video_irq_threaded_handler,
					IRQF_ONESHOT,
					LINKEDEMI_VIDEO_DRIVER_NAME,
					lsve);
	if (ret < 0) {
		dev_err(dev, "Failed to request IRQ\n");
		return ret;
	}

	lsve->hwfuncs->early_init(lsve);

	/* Initialize V4L2 device */
	ret = v4l2_device_register(dev, &lsve->v4l2_dev);
	if (ret < 0) {
		dev_err(dev, "Failed to register V4L2 device\n");
		return ret;
	}


	/* Initialize video device */
	lsve->vdev.queue = &lsve->queue;
	lsve->vdev.fops = &linkedsemi_video_v4l2_fops;
	lsve->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE |
				 V4L2_CAP_READWRITE |
				 V4L2_CAP_STREAMING;
	lsve->vdev.ioctl_ops = &linkedsemi_video_ioctls;
	lsve->vdev.release = video_device_release_empty;
	lsve->vdev.v4l2_dev = &lsve->v4l2_dev;
	lsve->vdev.vfl_type = VFL_TYPE_VIDEO;
	lsve->vdev.vfl_dir = VFL_DIR_RX;
	set_bit(V4L2_FL_USES_V4L2_FH, &lsve->vdev.flags);
	video_set_drvdata(&lsve->vdev, lsve);
	snprintf(lsve->vdev.name, sizeof(lsve->vdev.name), "%s",
		 LINKEDEMI_VIDEO_DRIVER_NAME);

	/* Initialize VB2 queue */
	/*
	 * V4L2_BUF_TYPE_VIDEO_CAPTURE : Capture side
	 * V4L2_BUF_TYPE_VIDEO_OUTPUT : Output side
	 */
	lsve->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	lsve->queue.io_modes = VB2_MMAP | VB2_READ | VB2_DMABUF;
	lsve->queue.dev = dev;
	lsve->queue.lock = &lsve->video_lock;
	lsve->queue.ops = &linkedsemi_video_vb2_ops;
	lsve->queue.mem_ops = &vb2_dma_contig_memops;
	lsve->queue.drv_priv = lsve;
	lsve->queue.buf_struct_size = sizeof(struct linkedsemi_jpeg_buffer);
	lsve->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	lsve->queue.min_queued_buffers = 1;

	ret = vb2_queue_init(&lsve->queue);
	if (ret < 0) {
		dev_err(dev, "Failed to init VB2 queue\n");
		goto err_v4l2;
	}

	linkedsemi_video_ctrls_init(lsve);

	lsve->hwfuncs->late_init(lsve);

	/* Register video device */
	ret = video_register_device(&lsve->vdev, VFL_TYPE_VIDEO, -1);
	if (ret < 0) {
		dev_err(dev, "Failed to register video device\n");
		goto err_v4l2;
	}

	linkedsemi_video_debugfs_create(lsve);

	platform_set_drvdata(pdev, lsve);

	dev_info(dev, "registered as %s\n",
		 video_device_node_name(&lsve->vdev));

	return 0;

err_v4l2:
	v4l2_device_unregister(&lsve->v4l2_dev);
	return ret;
}

static void wait_one_more_frame(struct linkedsemi_ve *lsve)
{
	unsigned long long old = atomic64_read(&lsve->vsync_counter);
	int rc;

	rc = wait_event_timeout(lsve->wait,
				atomic64_read(&lsve->vsync_counter) > old,
				FRAME_TIMEOUT);
	if (!rc) {
		dev_warn(lsve->dev, "Timeout while waiting frame finish\n");
	}

	lsve->has_waiter = true;
}

static void linkedsemi_video_wait_frames_finished(struct linkedsemi_ve *lsve)
{
	unsigned int count = 0;

	wait_one_more_frame(lsve);

	do {
		/*
		 * Ensure that all userspace requested buffers has been
		 * filled with jpeg with current configuration before quit
		 */
		if (linkedsemi_video_buffer_queue_is_empty(lsve)) {
			v4l2_dbg(1, debug, &lsve->v4l2_dev, "all finished\n");
			break;
		}

		mdelay(1);
	} while (++count < 50);
}

static void linkedsemi_video_hw_cleanup(struct linkedsemi_ve *lsve)
{
	lsve->hwfuncs->turn_off(lsve);

	linkedsemi_wdma_stop(lsve);

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%lld line meet\n", atomic64_read(&lsve->line_meet_counter));
	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%lld wdma finished\n", atomic64_read(&lsve->wdma_finish_counter));
	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%lld vsync\n", atomic64_read(&lsve->vsync_counter));
	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "%lld interrupt in total\n", atomic64_read(&lsve->interrupt_counter));

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "\n\n\n");
}

static void linkedsemi_jpeg_driver_remove(struct platform_device *pdev)
{
	struct linkedsemi_ve *lsve = platform_get_drvdata(pdev);

	linkedsemi_video_wait_frames_finished(lsve);

	linkedsemi_video_hw_cleanup(lsve);

	linkedsemi_video_ctrls_fini(lsve);

	linkedsemi_video_debugfs_remove(lsve);

	video_unregister_device(&lsve->vdev);
	v4l2_device_unregister(&lsve->v4l2_dev);

	lsve->hwfuncs->fini(lsve);

#if defined(LINKEDSEMI_VIDEO_CLK)
	linkedsemi_video_clk_fini(lsve);
#endif

	mutex_destroy(&lsve->video_lock);
}

static const struct of_device_id linkedsemi_video_of_match[] = {
	{ .compatible = "linkedsemi,video" },
	{ /* end of table */ },
};
MODULE_DEVICE_TABLE(of, linkedsemi_video_of_match);

struct platform_driver linkedsemi_jpeg_driver = {
	.driver = {
		.name = LINKEDEMI_VIDEO_DRIVER_NAME,
		.of_match_table = linkedsemi_video_of_match,
	},
	.probe = linkedsemi_jpeg_driver_probe,
	.remove = linkedsemi_jpeg_driver_remove,
};

module_platform_driver(linkedsemi_jpeg_driver);

MODULE_DESCRIPTION("LinkedSemi JPEG Driver");
MODULE_VERSION("1.0");
MODULE_LICENSE("GPL v2");

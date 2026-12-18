#ifndef __LINKEDSEMI_JPEG_ENCODER_H__
#define __LINKEDSEMI_JPEG_ENCODER_H__

/*
 * LinkedSemi Video JPEG encoder header
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/interrupt.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/delay.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-ctrls.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include "linkedsemi_bo.h"

#define LINKEDEMI_VIDEO_DRIVER_NAME     "linkedsemi-video"

// #define LS_JPEG_HEADER_SEPERATE_DQT     1
// #define LS_JPEG_HEADER_DUMP             1
// #define  LARGE_DMA_ALLOCATION_IS_GOOD   1
#define  LINKEDSEMI_VSYNC_OFFSET           9

#define LS_JPEG_HEADER_COM_LEN             (2 + 2 + 13)

#if defined(LS_JPEG_HEADER_SEPERATE_DQT)
#define LS_JPEG_HEADER_SIZE                (607 + LS_JPEG_HEADER_COM_LEN + 4)
#else
#define LS_JPEG_HEADER_SIZE                (607 + LS_JPEG_HEADER_COM_LEN)
#endif

#define LS_JPEG_RESTART_MARKER_SIZE        6

#define LSVE_NUM_SRC_BUFFER                4


struct bufer_key {
	u32 w;
	u32 h;
	u32 size;
	u32 fmt;
	u32 subsample;
	u32 restart_interval;
};

struct video_mode {
	u32 pixelclock; /* pixelclock in Hz */

	u32 hactive;
	u32 hfront_porch;
	u32 hback_porch;
	u32 hsync;  /* hsync width, in number of pixel clock periods */

	u32 vactive;
	u32 vfront_porch;
	u32 vback_porch;
	u32 vsync;

	u32 frame_rate;
	u32 valid;
	// enum display_flags flags; /* display flags */
};

struct linkedsemi_ve;

struct linkedsemi_ve_hw_funcs {
	void (*early_init)(struct linkedsemi_ve *lsve);
	void (*late_init)(struct linkedsemi_ve *lsve);
	void (*fini)(struct linkedsemi_ve *lsve);
	void (*turn_on)(struct linkedsemi_ve *lsve);
	void (*turn_off)(struct linkedsemi_ve *lsve);
	void (*otc_enable)(struct linkedsemi_ve *lsve);
	void (*otc_disable)(struct linkedsemi_ve *lsve);
	void (*config_rdma)(struct linkedsemi_ve *lsve, dma_addr_t daddr);
	void (*config_csc)(struct linkedsemi_ve *lsve);
	void (*upload_qtable)(struct linkedsemi_ve *lsve);
	void (*upload_htable)(struct linkedsemi_ve *lsve);
	void (*dump_qtable)(struct linkedsemi_ve *lsve);
	void (*dump_htable)(struct linkedsemi_ve *lsve);
	void (*kickoff)(struct linkedsemi_ve *lsve);
	void (*reset)(struct linkedsemi_ve *lsve);
	void (*modeset)(struct linkedsemi_ve *lsve);

	u32 (*vpn_rreg32)(struct linkedsemi_ve *lsve, u32 offset);
	void (*vpn_wreg32)(struct linkedsemi_ve *lsve, u32 offset, u32 val);

	u32 (*jpeg_rreg32)(struct linkedsemi_ve *lsve, u32 offset);
	void (*jpeg_wreg32)(struct linkedsemi_ve *lsve, u32 offset, u32 val);
};

struct linkedsemi_ve {
	const struct linkedsemi_ve_hw_funcs *hwfuncs;
	struct clk *sysclk;

	/* V4L2 components */
	struct v4l2_device v4l2_dev;
	struct video_device vdev;

	struct v4l2_ctrl_handler ctrl_handler;

	/* Buffer queue - CAPTURE only (output to user) */
	struct vb2_queue queue;

	/* Hardware resources */
	void __iomem *regs_vpn;
	void __iomem *regs_jpeg;

	/* memory resource */
	struct resource memres;

	int irq;
	u32 intr_status;
	u32 intr_mask;

	wait_queue_head_t wait;

	struct delayed_work resize_worker;

	struct v4l2_bt_timings active_timings;

	/* Synchronization */
	spinlock_t lock;

	/* v4l2 and videobuf2 lock */
	struct mutex video_lock;

	/* List of active buffers */
	struct list_head buffer_list;

	/* Device state */
	struct device *dev;
	unsigned int width;
	unsigned int height;
	unsigned int format;
	unsigned int frame_rate;
	unsigned int jpeg_quality;
	unsigned int restart_interval;
	/* number of color components */
	unsigned int ncol;
	enum v4l2_jpeg_chroma_subsampling subsample;

	unsigned int max_compressed_size;

	/* stage of the jpeg encoder working at */
	unsigned long state;
	/* compressed frame counter */
	unsigned long long sequence;

	unsigned int scratch;

	struct video_mode dispmode;

	atomic64_t vsync_counter;
	atomic64_t line_meet_counter;
	atomic64_t wdma_finish_counter;
	atomic64_t interrupt_counter;
	ktime_t now_time;
	ktime_t start_time;

	struct dentry *debugfs_dir;
	struct dentry *debugfs_entry[LSVE_NUM_SRC_BUFFER];

	/* source buffers used by RDMA */
	struct ls_bo fb[LSVE_NUM_SRC_BUFFER];

	struct ls_bo jfif;
	struct bufer_key hbkey;

	unsigned int fb_id;

	bool has_waiter;
	bool dirty;
};

static inline unsigned int
linkedsemi_jpeg_header_size(struct linkedsemi_ve *lsve)
{
	if (lsve->restart_interval)
		return (LS_JPEG_HEADER_SIZE + LS_JPEG_RESTART_MARKER_SIZE);

	return LS_JPEG_HEADER_SIZE;
}

static inline const char *
linkedsemi_jpeg_format_to_str(unsigned int format)
{
	switch (format)
	{
	case V4L2_PIX_FMT_MJPEG:
		return "MJPEG";
	case V4L2_PIX_FMT_JPEG:
		return "JPEG";
	case V4L2_PIX_FMT_JPGL:
		return "JPGL";
	default:
		break;
	}
	return "Unknown";
}

static inline const char *
linkedsemi_jpeg_subsample_to_str(enum v4l2_jpeg_chroma_subsampling subsample)
{
	switch (subsample)
	{
	case V4L2_JPEG_CHROMA_SUBSAMPLING_444:
		return "YUV444";
	case V4L2_JPEG_CHROMA_SUBSAMPLING_422:
		return "YUV422";
	case V4L2_JPEG_CHROMA_SUBSAMPLING_420:
		return "YUV420";
	case V4L2_JPEG_CHROMA_SUBSAMPLING_411:
		return "YUV411";
	case V4L2_JPEG_CHROMA_SUBSAMPLING_410:
		return "YUV410";
	case V4L2_JPEG_CHROMA_SUBSAMPLING_GRAY:
		return "GRAY";
	default:
		break;
	}
	return "Unknown";
}

#if defined(DEBUG)
static inline void
linkedsemi_vpn_wreg32(struct linkedsemi_ve *lsve, u32 offset, u32 val)
{
	writel(val, lsve->regs_vpn + offset);

	v4l2_dbg(3, debug, &lsve->v4l2_dev, "write %03x[%08x]\n",
		 offset, readl(lsve->regs + offset));
}

static inline u32
linkedsemi_vpn_rreg32(struct linkedsemi_ve *lsve, u32 offset)
{
	u32 val = readl(lsve->regs_vpn + offset);

	v4l2_dbg(3, debug, &lsve->v4l2_dev, "read %03x[%08x]\n",
		 offset, val);
	return val;
}
#else
static inline void
linkedsemi_vpn_wreg32(struct linkedsemi_ve *lsve, u32 offset, u32 val)
{
	writel(val, lsve->regs_vpn + offset);
}

static inline u32
linkedsemi_vpn_rreg32(struct linkedsemi_ve *lsve, u32 offset)
{
	return readl(lsve->regs_vpn + offset);
}
#endif

static inline u32
linkedsemi_jpeg_rreg32(struct linkedsemi_ve *lsve, u32 offset)
{
	return readl(lsve->regs_jpeg + offset);
}

static inline void
linkedsemi_jpeg_wreg32(struct linkedsemi_ve *lsve, u32 offset, u32 val)
{
	writel(val, lsve->regs_jpeg + offset);
}

struct linkedsemi_jpeg_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head link;

	unsigned char *base;
	unsigned int ecs_size;
	unsigned int off;
};

#define to_linkedsemi_jpeg_buffer(x) \
	container_of((x), struct linkedsemi_jpeg_buffer, vb)

void linkedsemi_jpeg_write_header(struct linkedsemi_ve *lsve,
				  struct linkedsemi_jpeg_buffer *jb);
void linkedsemi_jpeg_write_footer(struct linkedsemi_ve *lsve,
				  struct linkedsemi_jpeg_buffer *jb);

void linkedsemi_video_debugfs_remove(struct linkedsemi_ve *lsve);
void linkedsemi_video_debugfs_create(struct linkedsemi_ve *lsve);

int linkedsemi_video_modeset(struct linkedsemi_ve *lsve,
                             struct video_mode *vm);

#endif

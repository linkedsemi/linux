/*
 * LinkedSemi JPEG Encoder Driver - debugfs and selftest
 */

#include <linux/debugfs.h>

#include "linkedsemi_jpeg_encoder.h"

extern unsigned int debug;
extern unsigned int enable_on_start;

/* selftest and debug purpose */

int linkedsemi_video_modeset(struct linkedsemi_ve *lsve, struct video_mode *vm)
{
	u32 htotal = vm->hactive + vm->hback_porch +
		     vm->hfront_porch + vm->hsync;
	u32 vtotal = vm->vactive + vm->vback_porch +
		     vm->vfront_porch + vm->vsync;
	u32 hsync_start = 1;
	// 1 + 128 = 0x81
	u32 hsync_end = hsync_start + vm->hsync;
	// 1 + 128 + 88 = 217 = 0xd9
	u32 href_start = hsync_end + vm->hback_porch;
	// 1 + 128 + 88 + 800 = 1027 = 0x3f9
	u32 href_end = href_start + vm->hactive;
	u32 in_s_res;
	u32 out_s_res;

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "htotal: %u, vtotal: %u\n",
		 vtotal, htotal);

	lsve->hwfuncs->otc_disable(lsve);

	// 0x420 = 1056, 0x274 = 628
	linkedsemi_vpn_wreg32(lsve, 0x0c0c, (vtotal << 16) | htotal);

	// HSYNC end:start = 128 + 1 | 0 + 1 = 0x81 << 16 | 0x01
	linkedsemi_vpn_wreg32(lsve, 0x0c38, (hsync_end << 16) | hsync_start);
	linkedsemi_vpn_wreg32(lsve, 0x0c3c, (href_end << 16) | href_start);

	u32 vsync_start = 0;
	// 0 + 4
	u32 vsync_end = vsync_start + vm->vsync;
	// 0 + 4 + 23 = 27 = 0x1b
	u32 vref_start = vsync_end + vm->vback_porch;
	// 0 + 4 + 23 + 600 = 627 = 0x273
	u32 vref_end = vref_start + vm->vactive;

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "hsync start: %u, hsync end: %u, hactive start: %u, hactive end: %u\n",
		 hsync_start, hsync_end, href_start, href_end);

	v4l2_dbg(1, debug, &lsve->v4l2_dev,
		 "vsync start: %u, vsync end: %u, vactive start: %u, vactive end: %u\n",
		 vsync_start, vsync_end, vref_start, vref_end);

	// HREF     end       :   start
	// 800 + 88 + 128 + 1 : 88 + 128 + 1 = 1017 : 217
	// 0x3f9 << 16        :  0xd9
	// linkedsemi_vpn_wreg32(lsve, 0x0c3c, 0x03f900d9);

	// linkedsemi_vpn_wreg32(lsve, 0x0c44, 0x00040000);
	// linkedsemi_vpn_wreg32(lsve, 0x0c4c, 0x0273001b);
	linkedsemi_vpn_wreg32(lsve, 0x0c44, (vsync_end << 16) | vsync_start);

#if defined(LINKEDSEMI_VSYNC_OFFSET)
	u32 vref = ((vref_end - LINKEDSEMI_VSYNC_OFFSET) << 16) |
		    (vref_start - LINKEDSEMI_VSYNC_OFFSET);

	linkedsemi_vpn_wreg32(lsve, 0x0c4c, vref);
#else
	linkedsemi_vpn_wreg32(lsve, 0x0c4c, (vref_end << 16) | vref_start);
#endif

	linkedsemi_vpn_wreg32(lsve, 0x0ca0, 0x00000031);
	linkedsemi_vpn_wreg32(lsve, 0x0ca4, 0x00008000);

	linkedsemi_vpn_wreg32(lsve, 0x0c8c, 0x80550000 | (vm->hactive - 0x55));
	linkedsemi_vpn_wreg32(lsve, 0x0c90, 0x80010000 | (vm->vactive - 0x01));
	/** OSD */
	linkedsemi_vpn_wreg32(lsve, 0x9c4c, 0x8fff84ff); //[12:8] 8888

	/* scaler */
	in_s_res = ((vm->hactive - 0x01) << 16) | (vm->vactive - 0x01);
	out_s_res = ((vm->hactive - 0x01) << 16) | (vm->vactive - 0x01);

	linkedsemi_vpn_wreg32(lsve, 0x9D00, 0x00000400);
	linkedsemi_vpn_wreg32(lsve, 0x9D04, in_s_res);
	linkedsemi_vpn_wreg32(lsve, 0x9D08, out_s_res);

	//linkedsemi_vpn_wreg32(lsve, 0x98cc, 0x80000000);
	//POST

	// linkedsemi_vpn_wreg32(lsve, 0x08B0, 0x3AC10004);
	// linkedsemi_vpn_wreg32(lsve, 0x08B0, 0x3AC10040);
	linkedsemi_vpn_wreg32(lsve, 0x08B0, 0x3AC10010);
	linkedsemi_vpn_wreg32(lsve, 0x08B8, 0x00000001);

	/* MIX CONTROL */
	linkedsemi_vpn_wreg32(lsve, 0x0874, 0x800003ff);
	// linkedsemi_vpn_wreg32(lsve, 0x0874, 0xc00003ff);
	linkedsemi_vpn_wreg32(lsve, 0x0878, 0x000082ff);


	linkedsemi_vpn_wreg32(lsve, 0x1c1c, 0x8); //isw
	linkedsemi_vpn_wreg32(lsve, 0x1c20, 0x1); //osw

	//  linkedsemi_vpn_wreg32(lsve, 0x1c5c, 0xc1fff77f); //cap
	linkedsemi_vpn_wreg32(lsve, 0x1c5c, 0xc1fff31f); //cap
	linkedsemi_vpn_wreg32(lsve, 0x1c34, 0xc0808080); //regen /vs latch /pat

	if (enable_on_start) {
		lsve->hwfuncs->config_rdma(lsve, 0xC0000000);
	} else {
#if defined(LARGE_DMA_ALLOCATION_IS_GOOD)
		lsve->hwfuncs->config_rdma(lsve, lsve->fb[lsve->fb_id].daddr);
#else
		lsve->hwfuncs->config_rdma(lsve, 0xC0000000);
#endif
	}

	lsve->hwfuncs->otc_enable(lsve);

	v4l2_dbg(1, debug, &lsve->v4l2_dev, "%s\n", __func__);

	return 0;
}

/* ------------------------------------------------------------------------ */

static int linkedsemi_video_debugfs_show(struct seq_file *s, void *data)
{
	struct linkedsemi_ve *lsve = s->private;
	u32 val;

	seq_puts(s, "\n");
	seq_puts(s, "Capture:\n");

	seq_printf(s, "  %-20s:\t%s\n", "Format: ",
		   lsve->format == V4L2_PIX_FMT_JPEG ?
		   "Standard JPEG (V4L2_PIX_FMT_JPEG)" : "Raw JPEG ECS");

	seq_printf(s, "  %-20s:\t%d\n", "Width", lsve->width);
	seq_printf(s, "  %-20s:\t%d\n", "Height", lsve->height);
	seq_printf(s, "  %-20s:\t%d\n", "Compression rate", lsve->frame_rate);
	seq_printf(s, "  %-20s:\t%d\n", "JPEG quality", lsve->jpeg_quality);
	seq_printf(s, "  %-20s:\t%s\n", "Subsampling",
		   linkedsemi_jpeg_subsample_to_str(lsve->subsample));

	seq_printf(s, "  %-20s:\t%u\n", "Restart interval",
		   lsve->restart_interval);

	seq_printf(s, "  %-20s:\t%u\n", "Color Components",
		   lsve->ncol);

	seq_printf(s, "  %-20s:\t%u\n", "jpeg header size",
		   linkedsemi_jpeg_header_size(lsve));

	seq_printf(s, "  %-20s:\t%llu\n", "Frame#", lsve->sequence);

	seq_puts(s, "\n");


	val = linkedsemi_vpn_rreg32(lsve, 0x1c28);
	seq_printf(s, "  %-20s:\t0x%x\n", "JENC CTRL REG: ", val);

	val = linkedsemi_vpn_rreg32(lsve, 0x0c08);
	seq_printf(s, "  %-20s:\t0x%x\n", "JENC LINEMEET REG: ", val);

	seq_puts(s, "\n");

	seq_printf(s, "  %-20s:\t%lu\n", "buffer entries: ",
		   list_count_nodes(&lsve->buffer_list));

	seq_printf(s, "  %-20s:\t%lld\n", "VSync: ", atomic64_read(&lsve->vsync_counter));
	seq_printf(s, "  %-20s:\t%lld\n", "LineMeet: ", atomic64_read(&lsve->line_meet_counter));
	seq_printf(s, "  %-20s:\t%lld\n", "WDMA finish: ", atomic64_read(&lsve->wdma_finish_counter));
	seq_printf(s, "  %-20s:\t%lld\n", "ALL interrupts: ", atomic64_read(&lsve->interrupt_counter));


	seq_printf(s, "  %-20s:\t0x%x\n", "RDMA daddr: ",
		   lsve->hwfuncs->vpn_rreg32(lsve, 0x980c));
	seq_printf(s, "  %-20s:\t0x%x\n", "WDMA daddr: ",
		   lsve->hwfuncs->vpn_rreg32(lsve, 0x900c));

	return 0;
}


static int
linkedsemi_video_info_open(struct inode *inode, struct file *file)
{
	struct linkedsemi_ve *lsve = inode->i_private;

	return single_open(file, linkedsemi_video_debugfs_show, lsve);
}

static const struct file_operations linkedsemi_video_info_fops = {
	.owner = THIS_MODULE,
	.open = linkedsemi_video_info_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

/* operate manually */

static int linkedsemi_lsve_man_op_show(struct seq_file *m, void *data)
{
	seq_puts(m, "reset: reset the jpeg encoder\n");
	seq_puts(m, "modeset: redo the modeset\n");
	seq_puts(m, "flip: flip src fb buffer\n");
	seq_puts(m, "random: do a random draw on src fb buffer\n");
	seq_puts(m, "stop: stop the jpeg ip core\n");
	seq_puts(m, "start: run the jpeg compression\n");

	return 0;
}

static int linkedsemi_lsve_man_op_open(struct inode *inode, struct file *file)
{
	struct linkedsemi_ve *lsve = inode->i_private;

	return single_open(file, linkedsemi_lsve_man_op_show, lsve);
}

static ssize_t linkedsemi_lsve_man_op_write(struct file *file,
					    const char __user *ubuf,
					    size_t len,
					    loff_t *offp)
{
	struct seq_file *m = file->private_data;
	struct linkedsemi_ve *lsve = m->private;
	const struct linkedsemi_ve_hw_funcs *pfns = lsve->hwfuncs;
	char buf[16];

	if (len > sizeof(buf) - 1)
		return -EINVAL;

	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;

	buf[len] = '\0';

	if (sysfs_streq(buf, "flip")) {
		++lsve->fb_id;
		if (lsve->fb_id >= LSVE_NUM_SRC_BUFFER)
			lsve->fb_id = 0;

		lsve->hwfuncs->config_rdma(lsve, lsve->fb[lsve->fb_id].daddr);
	} else if (sysfs_streq(buf, "random")) {
		ls_bo_draw_random(&lsve->fb[lsve->fb_id]);
	} else if (sysfs_streq(buf, "stop")) {
		pfns->turn_off(lsve);
	} else if (sysfs_streq(buf, "start")) {
		pfns->turn_on(lsve);
	} else if (sysfs_streq(buf, "reset")) {
		/* should meant soft reset  */
		pfns->reset(lsve);
	} else if (sysfs_streq(buf, "modeset")) {
		pfns->modeset(lsve);
	} else if (sysfs_streq(buf, "clear")) {
		struct resource *pr = &lsve->memres;
		int size = lsve->width * lsve->height * 4;
		void __iomem *base = ioremap(pr->start, size * 2);

		memset_io(base, 0, size);
		memset_io(base + size, 0xFF, size);

		iounmap(base);
	} else if (sysfs_streq(buf, "draw")) {
		struct resource *pr = &lsve->memres;
		int size = lsve->width * lsve->height * 4;
		void __iomem *base = ioremap(pr->start + 0x3000000, size);

		linkedsemi_debug_draw_square(base, lsve->width, lsve->height);
		iounmap(base);
	}

	return len;
}

static const struct file_operations linkedsemi_video_man_op_fops = {
	.owner = THIS_MODULE,
	.open = linkedsemi_lsve_man_op_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = linkedsemi_lsve_man_op_write,
};

static ssize_t linkedsemi_video_linemeet_write(struct file *file,
					       const char __user *ubuf,
					       size_t len,
					       loff_t *offp)
{
	struct seq_file *m = file->private_data;
	struct linkedsemi_ve *lsve = m->private;
	unsigned long val;
	char buf[32];
	int ret;

	if (len > sizeof(buf) - 1)
		return -EINVAL;

	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;

	buf[len] = '\0';

	ret = kstrtoul(buf, 0, &val);
	if (ret) {
		dev_err(lsve->dev, "kstrtoul failed: %s\n", buf);
		return ret;
	}

	linkedsemi_vpn_wreg32(lsve, 0x0c08, val);

	return len;
}

static int linkedsemi_video_linemeet_show(struct seq_file *m, void *data)
{
	struct linkedsemi_ve *lsve = m->private;
	u32 val = linkedsemi_vpn_rreg32(lsve, 0x0c08);

	seq_printf(m, "LINE MEET REG: 0x%x\n", val);

	return 0;
}

static int linkedsemi_video_linemeet_open(struct inode *inode, struct file *file)
{
	struct linkedsemi_ve *lsve = inode->i_private;

	return single_open(file, linkedsemi_video_linemeet_show, lsve);
}

static const struct file_operations linkedsemi_video_linemeet_fops = {
	.owner = THIS_MODULE,
	.open = linkedsemi_video_linemeet_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = linkedsemi_video_linemeet_write,
};

void linkedsemi_video_debugfs_remove(struct linkedsemi_ve *lsve)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(lsve->debugfs_entry); i++) {
		debugfs_remove_recursive(lsve->debugfs_entry[i]);
		lsve->debugfs_entry[i] = NULL;
	}

	debugfs_remove(lsve->debugfs_dir);
	lsve->debugfs_dir = NULL;
}


void linkedsemi_video_debugfs_create(struct linkedsemi_ve *lsve)
{
	lsve->debugfs_dir = debugfs_create_dir("linkedsemi-video", NULL);

	debugfs_create_u64("frames", 0444, lsve->debugfs_dir,
			   &lsve->sequence);

	debugfs_create_u32("ncol", 0444, lsve->debugfs_dir,
			   &lsve->ncol);

	debugfs_create_u32("restart_interval", 0444, lsve->debugfs_dir,
			   &lsve->restart_interval);

	debugfs_create_u32("framerate", 0644, lsve->debugfs_dir,
			   &lsve->frame_rate);

	debugfs_create_u32("index", 0644, lsve->debugfs_dir,
			   &lsve->fb_id);

	lsve->debugfs_entry[0] = debugfs_create_file("info",
						     0444,
						     lsve->debugfs_dir,
						     lsve,
						     &linkedsemi_video_info_fops);

	/* Manual operations */
	lsve->debugfs_entry[1] = debugfs_create_file("ops",
						     0644,
						     lsve->debugfs_dir,
						     lsve,
						     &linkedsemi_video_man_op_fops);

	/* Line meet */
	lsve->debugfs_entry[2] = debugfs_create_file("linemeet",
						     0644,
						     lsve->debugfs_dir,
						     lsve,
						     &linkedsemi_video_linemeet_fops);
}

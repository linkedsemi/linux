/*
 * LinkedSemi JPEG Encoder Driver - Raw ECS packing
 */

#include "linkedsemi_jpeg_encoder.h"
#include "linkedsemi_jpeg_header.h"
#include "linkedsemi_bo.h"

extern unsigned int debug;

/*
 *  JFIF (JPEG File Interchange Format)
 *
 *  文件整体顺序：
 *
 *  SOI(FF D8) -> APP0(FF E0) -> [可选JFXX扩展APP0] -> 帧头SOF ->
 *  量化表DQT -> 哈夫曼表DHT -> SOS扫描起始 -> 压缩码流 -> EOI(FF D9)
 *
 */

static void write_byte(unsigned char val, struct ls_bo *bo)
{
	ls_bo_write_byte(bo, val);
}

static void write_word(unsigned short val, struct ls_bo *bo)
{
	ls_bo_write_word(bo, val);
}

static void write_marker(unsigned char code, struct ls_bo *bo)
{
	ls_bo_write_marker(bo, code);
}

// 写入 COM (comment) 标记段
static void ls_write_com(struct ls_bo *bo)
{
	const char com[] = "LINKEDSEMI(C)";
	unsigned int size = strlen(com);

	write_marker(0xFE, bo);
	// 段长度
	write_word(2 + size, bo);

	ls_bo_write_array(bo, com, size);
}


// 写入 APP0 (JFIF) 标记段
static void write_APP0(struct ls_bo *fp)
{
	write_marker(0xE0, fp); // APP0 标记代码
	write_word(16, fp);     // 段长度 = 16 字节 (固定)
				// 写入 "JFIF\0" 标识符
	write_byte('J', fp);
	write_byte('F', fp);
	write_byte('I', fp);
	write_byte('F', fp);
	write_byte(0, fp);
	// 写入 JFIF 版本号 (主版本 1, 次版本 1)
	write_byte(1, fp);
	write_byte(1, fp);
	// 写入密度单位 (0 = 无单位，仅宽高比)
	write_byte(0, fp);
	// 写入 X, Y 密度 (设为 1)
	write_word(1, fp);
	write_word(1, fp);
	// 写入缩略图宽高 (设为 0)
	write_byte(0, fp);
	write_byte(0, fp);
}

/*
 * JFIF baseline JPEG 规范只使用 8bit 量化表；
 * 16bit 量化表一般只用于无损 / 渐进 JPEG，普通 jpg 几乎遇不到。
 */
// 一个 DQT 段塞 2 张量化表实现
static void write_DQT(struct ls_bo *jb, const unsigned char qtable[])
{
	// DQT 标记代码
	write_marker(0xDB, jb);

	// 计算段长度: 2(长度字段) + 每个表(1字节信息 + 64字节数据)
	// 一个 DQT 段塞 2 张量化表
	write_word(2 + (1 + 64) * 2, jb);

	// 写入亮度量化表 (ID 0)
	write_byte(0x00, jb);    // 信息字节: 精度 0 (8位), 表 ID 0
	ls_bo_write_array(jb, &qtable[0], 64);

	// 写入色度量化表 (ID 1)
	write_byte(0x01, jb);    // 信息字节: 精度 0 (8位), 表 ID 1
	ls_bo_write_array(jb, &qtable[64], 64);
}

// 一个 DQT 段塞 1 张量化表实现
static void ls_write_separate_dqt(struct ls_bo *jb,
				  unsigned char id,
				  const unsigned char qtable[],
				  unsigned int qsize)
{
	if (qsize != 64) {
		pr_err("qsize: %u != 64\n", qsize);
		return;
	}

	// DQT 标记代码
	write_marker(0xDB, jb);

	// 计算段长度: 2(长度字段) + 每个表(1字节信息 + 64字节数据)
	write_word(2 + 1 + 64, jb);

	// 写入量化表 (信息字节: 精度 0: 8位, ID = 0 亮度, ID = 1 色度)
	write_byte(id, jb);
	ls_bo_write_array(jb, qtable, qsize);
}


// 写入 SOF0 (帧开始 - 基线 DCT) 标记段
static void write_SOF0(struct ls_bo *fp,
		       unsigned short width,
		       unsigned short height,
		       unsigned int subsample)
{
	write_marker(0xC0, fp); // SOF0 标记代码
	// 计算段长度: 2(长度) + 1(精度) + 2(高) + 2(宽) + 1(分量数) + 每个分量 3 字节信息
	write_word(2 + 1 + 2 + 2 + 1 + 3 * 3, fp); // 假设固定为 3 分量
	write_byte(8, fp);       // 图像精度 = 8 位
	write_word(height, fp);  // 图像高度
	write_word(width, fp);   // 图像宽度
	write_byte(3, fp);       // 颜色分量数 = 3 (Y, Cb, Cr)

	// 写入 Y 分量信息 (ID=1)
	switch (subsample) {
	case V4L2_JPEG_CHROMA_SUBSAMPLING_420:
		write_byte(1, fp);       // 分量 ID = 1
		write_byte(0x22, fp);    // 采样因子: 水平=2, 垂直=2 (对应 4:2:0 的 Y)
		write_byte(0, fp);       // 使用的量化表 ID = 0
		break;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_422:
		write_byte(1, fp);       // 分量 ID = 1
		write_byte(0x21, fp);    // 采样因子: 水平=2, 垂直=1 (对应 4:2:2 的 Y)
		write_byte(0, fp);       // 使用的量化表 ID = 0
		break;
	default :
	case V4L2_JPEG_CHROMA_SUBSAMPLING_444:
		write_byte(1, fp);       // 分量 ID = 1
		write_byte(0x11, fp);    // 采样因子: 水平=1, 垂直=1 (对应 4:4:4 的 Y)
		write_byte(0, fp);       // 使用的量化表 ID = 0
		break;
	}

	// 写入 Cb 分量信息 (ID=2)
	write_byte(2, fp);       // 分量 ID = 2
	write_byte(0x11, fp);    // 采样因子: 水平=1, 垂直=1 (对应 4:2:0 的 Cb)
	write_byte(1, fp);       // 使用的量化表 ID = 1 (色度)

	// 写入 Cr 分量信息 (ID=3)
	write_byte(3, fp);       // 分量 ID = 3
	write_byte(0x11, fp);    // 采样因子: 水平=1, 垂直=1 (对应 4:2:0 的 Cr)
	write_byte(1, fp);       // 使用的量化表 ID = 1 (色度)
}


// 写入 DHT (定义霍夫曼表) 标记段
static void write_DHT(struct ls_bo *fp)
{
	int i;
	// 先计算 DHT 段的总长度
	// 长度 = 2(长度字段) + 4 * (1字节信息 + 16字节bits数组 + N字节values数组)
	int dc_lum_nvals = 0;
	for(i=1; i<=16; ++i)
		dc_lum_nvals += STD_DC_LUM_BITS[i];
	int ac_lum_nvals = 0;
	for(i=1; i<=16; ++i)
		ac_lum_nvals += STD_AC_LUM_BITS[i];
	int dc_chr_nvals = 0;
	for(i=1; i<=16; ++i)
		dc_chr_nvals += STD_DC_CHROM_BITS[i];
	int ac_chr_nvals = 0;
	for(i=1; i<=16; ++i)
		ac_chr_nvals += STD_AC_CHROM_BITS[i];
	unsigned short length = 2 + (1 + 16 + dc_lum_nvals) + (1 + 16 + ac_lum_nvals) +
		(1 + 16 + dc_chr_nvals) + (1 + 16 + ac_chr_nvals);

	write_marker(0xC4, fp); // DHT 标记代码
	write_word(length, fp); // 写入总长度


	// --- 写入 DC 亮度霍夫曼表 (类型 0, ID 0) ---
	write_byte(0x00, fp); // 信息字节: 类型=0 (DC), 表 ID=0
#if 1
	// 写入 bits 数组
	for (i = 1; i <= 16; ++i)
	{
		write_byte(STD_DC_LUM_BITS[i], fp);
	}

	// 写入 values 数组
	for (i = 0; i < dc_lum_nvals; ++i)
	{
		write_byte(STD_DC_LUM_VAL[i], fp);
	}
#else
	ls_bo_write_array(fp, &STD_DC_LUM_BITS[1], 16);
	ls_bo_write_array(fp, STD_DC_LUM_VAL, dc_lum_nvals);
#endif


	// --- 写入 AC 亮度霍夫曼表 (类型 1, ID 0) ---
	write_byte(0x10, fp); // 信息字节: 类型=1 (AC), 表 ID=0
	for (i = 1; i <= 16; ++i)
		write_byte(STD_AC_LUM_BITS[i], fp);

	for (i = 0; i < ac_lum_nvals; ++i)
		write_byte(STD_AC_LUM_VAL[i], fp);

	// --- 写入 DC 色度霍夫曼表 (类型 0, ID 1) ---
	write_byte(0x01, fp); // 信息字节: 类型=0 (DC), 表 ID=1
	for (i = 1; i <= 16; ++i)
		write_byte(STD_DC_CHROM_BITS[i], fp);
	for (i = 0; i < dc_chr_nvals; ++i)
		write_byte(STD_DC_CHROM_VAL[i], fp);

	// --- 写入 AC 色度霍夫曼表 (类型 1, ID 1) ---
	write_byte(0x11, fp); // 信息字节: 类型=1 (AC), 表 ID=1
	for (i = 1; i <= 16; ++i)
		write_byte(STD_AC_CHROM_BITS[i], fp);

	for (i = 0; i < ac_chr_nvals; ++i)
		write_byte(STD_AC_CHROM_VAL[i], fp);
}

// 写入 DRI (Define Restart Interval) 标记段
static void write_DRI(struct ls_bo *fp, unsigned short interval)
{
	if (!interval)
		return;

	// 先计算 DRI 段的总长度
	// 长度 = 4 = 2 + 2
	write_marker(0xDD, fp);
	write_word(0x04, fp);
	// 每隔一个 MCU 就有一个 Restart Marker
	write_word(interval, fp);
}

// 写入 SOS (扫描开始) 标记段
static void write_SOS(struct ls_bo *fp)
{
	// SOS 标记代码
	write_marker(0xDA, fp);

	// 计算段长度: 2(长度) + 1(扫描分量数) + 每个分量 2 字节(ID+表ID) + 3 字节(谱选择)
	write_word(2 + 1 + 3 * 2 + 3, fp);
	write_byte(3, fp); // 本次扫描包含的分量数 = 3

	// 指定 Y 分量 (ID=1) 使用的霍夫曼表
	write_byte(1, fp); // 分量选择器 = 1 (Y)
	write_byte(0x00, fp); // DC 表 ID=0, AC 表 ID=0

	// 指定 Cb 分量 (ID=2) 使用的霍夫曼表
	write_byte(2, fp); // 分量选择器 = 2 (Cb)
	write_byte(0x11, fp); // DC 表 ID=1, AC 表 ID=1

	// 指定 Cr 分量 (ID=3) 使用的霍夫曼表
	write_byte(3, fp); // 分量选择器 = 3 (Cr)
	write_byte(0x11, fp); // DC 表 ID=1, AC 表 ID=1

	// 写入谱选择参数 (对于基线 DCT，通常是固定的)
	write_byte(0, fp);   // 谱选择开始 (Ss) = 0 (DC)
	write_byte(63, fp);  // 谱选择结束 (Se) = 63 (最后一个 AC 系数)
	write_byte(0, fp);   // 逐次逼近位位置高位(Ah)=0, 低位(Al)=0
}

static void linkedsemi_jpeg_copy_header(struct linkedsemi_ve *lsve,
					struct linkedsemi_jpeg_buffer *jbuf)
{
	struct ls_bo *bo = &lsve->jfif;
	unsigned int size = ls_bo_bytes_used(bo);

	memcpy(jbuf->base, ls_bo_cpu_addr(bo), size);
	jbuf->off += size;

#if defined(LS_JPEG_HEADER_DUMP)
	dev_info(lsve->dev, "jpeg header size: %u\n", size);

	ls_bo_dump(bo, 0, size);
#endif
}


void linkedsemi_jpeg_write_header(struct linkedsemi_ve *lsve,
				  struct linkedsemi_jpeg_buffer *jbuf)
{
	struct bufer_key *key = &lsve->hbkey;

	if ((lsve->width != key->w) ||
	    (lsve->height != key->h) ||
	    (linkedsemi_jpeg_header_size(lsve) != key->size) ||
	    (lsve->format != key->fmt) ||
	    (lsve->subsample != key->subsample) ||
	    (lsve->restart_interval != key->restart_interval)) {
		/* cache miss:  then */
		struct ls_bo *jb = &lsve->jfif;

		v4l2_dbg(1, debug, &lsve->v4l2_dev, "Regenerate jfif header: "
			 "%ux%u, %s %s %s restart marker, %u bytes\n",
			 lsve->width, lsve->height,
			 linkedsemi_jpeg_format_to_str(lsve->format),
			 linkedsemi_jpeg_subsample_to_str(lsve->subsample),
			 lsve->restart_interval ? "has" : "no",
			 linkedsemi_jpeg_header_size(lsve));

		jb->offset = 0;

		// SOI (图像开始)
		write_marker(0xD8, jb);

#if defined(LS_JPEG_HEADER_COM_LEN)
		ls_write_com(jb);
#endif

		write_APP0(jb);

#if defined(LS_JPEG_HEADER_SEPERATE_DQT)
		ls_write_separate_dqt(jb, 0, y_qdtable, ARRAY_SIZE(y_qdtable));
		ls_write_separate_dqt(jb, 1, cbcr_qdtable, ARRAY_SIZE(cbcr_qdtable));
#else
		write_DQT(jb, qdtable);
#endif

		// SOF0 (帧开始) - 基线JPEG (Baseline Sequential DCT)
		write_SOF0(jb, lsve->width, lsve->height, lsve->subsample);
		// DHT (霍夫曼表)
		write_DHT(jb);
		// DRI
		if (lsve->restart_interval)
			write_DRI(jb, lsve->restart_interval);

		// SOS (扫描开始) SOS 之后紧跟着就是压缩的图像数据了
		write_SOS(jb);

		key->w = lsve->width;
		key->h = lsve->height;
		key->size = linkedsemi_jpeg_header_size(lsve);
		key->fmt = lsve->format;
		key->subsample = lsve->subsample;
		key->restart_interval = lsve->restart_interval;
	}

	linkedsemi_jpeg_copy_header(lsve, jbuf);

	v4l2_dbg(3, debug, &lsve->v4l2_dev, "%s: offset: %u\n",
		 __func__, jbuf->off);
}

void linkedsemi_jpeg_write_footer(struct linkedsemi_ve *lsve,
				  struct linkedsemi_jpeg_buffer *jbuf)
{
	/* skip jpeg ecs body data */
	jbuf->off += jbuf->ecs_size;

	// Write EOI marker
	jbuf->base[jbuf->off++] = 0xFF;
	jbuf->base[jbuf->off++] = 0xD9;

	v4l2_dbg(3, debug, &lsve->v4l2_dev, "%s: offset: %u\n",
		 __func__, jbuf->off);
}

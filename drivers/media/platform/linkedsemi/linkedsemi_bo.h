#ifndef __LINKEDSEMI_BO_H__
#define __LINKEDSEMI_BO_H__

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/dma-mapping.h>
#include <linux/random.h>


struct ls_bo {
	dma_addr_t daddr;
	void *vaddr;
	unsigned int width;
	unsigned int height;
	unsigned int bpp;
	unsigned int size;
	unsigned int offset;
};

typedef void (*pfn_draw_func)(struct ls_bo *bo,
			      unsigned int w,
			      unsigned int h,
			      const unsigned int *table,
			      unsigned int num);

static inline unsigned int ls_bo_bytes_used(struct ls_bo *bo)
{
	return bo->offset;
}

static inline void *ls_bo_cpu_addr(struct ls_bo *bo)
{
	return bo->vaddr;
}

static inline void ls_bo_write_byte(struct ls_bo *bo, unsigned char val)
{
	unsigned char *vaddr = (unsigned char *)bo->vaddr;

	vaddr[bo->offset++] = val;
}

static inline void ls_bo_write_word(struct ls_bo *bo, unsigned short val)
{
	unsigned char *vaddr = (unsigned char *)bo->vaddr;

	// 先写高位字节, 再写低位字节
	vaddr[bo->offset++] = (val >> 8) & 0xFF;
	vaddr[bo->offset++] = val & 0xFF;
}

static inline void ls_bo_write_marker(struct ls_bo *bo, unsigned char code)
{
	unsigned char *vaddr = (unsigned char *)bo->vaddr;

	vaddr[bo->offset++] = 0xFF;
	vaddr[bo->offset++] = code;
}

static inline void ls_bo_write_array(struct ls_bo *bo,
				     const unsigned char *array,
				     unsigned int size)
{
	memcpy(bo->vaddr + bo->offset, array, size);
	bo->offset += size;
}

int ls_bo_alloc(struct device *dev,
		unsigned int w,
		unsigned int h,
		unsigned int byte_per_pixel,
		pfn_draw_func func,
		struct ls_bo *bo);

void ls_bo_free(struct device *dev, struct ls_bo *bo);

void ls_bo_clear(struct ls_bo *bo, unsigned int w, unsigned int h,
		 const unsigned int *color, unsigned int id);
void ls_bo_draw_h(struct ls_bo *bo, unsigned int width, unsigned int height,
		  const unsigned int *color, unsigned int num);
void ls_bo_draw_v(struct ls_bo *bo, unsigned int width, unsigned int height,
		  const unsigned int *color, unsigned int num);
void ls_bo_draw_s(struct ls_bo *bo, unsigned int w, unsigned int h,
		  const unsigned int *color, unsigned int num);

void ls_bo_draw_random(struct ls_bo *bo);

void linkedsemi_debug_draw_square(
	unsigned int *base,
	unsigned int w,
	unsigned int h);

void ls_bo_dump(struct ls_bo *bo, unsigned int from, unsigned int size);

#endif

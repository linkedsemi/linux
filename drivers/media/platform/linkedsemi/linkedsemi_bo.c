#include "linkedsemi_bo.h"

#define  LS_MEMSET32_BUG_IMPL              1

/* aarrggbb */
static const unsigned int color_table[] = {
	0xFFFFFFFF, 0xFF0000FF, 0xFF00FF00, 0xFFFF0000,
	0xFF000000, 0xFFFFFF00, 0xFFFF00FF, 0xFF00FFFF,
};

#if LS_MEMSET32_BUG_IMPL
static void *
setmem32(uint32_t *s, uint32_t v, size_t count)
{
	uint32_t *xs = s;
	unsigned int j = 0;

	while (count--) {
		*xs++ = v;
		++j;
		if (j == 8) {
			wmb();
			j = 0;
		}
	}

	wmb();

	return s;
}
#else
static void *
setmem32(uint32_t *s, uint32_t v, size_t count)
{
	return memset32(s, v, count);
}
#endif

int ls_bo_alloc(struct device *dev,
		unsigned int w,
		unsigned int h,
		unsigned int byte_per_pixel,
		pfn_draw_func func,
		struct ls_bo *bo)
{
	unsigned int size = w * h * byte_per_pixel;
	size_t aligned_size = PAGE_ALIGN(size);
	void *vaddr;

	if (!size)
		return -EINVAL;

	vaddr = dma_alloc_coherent(dev, aligned_size, &bo->daddr, GFP_KERNEL);
	if (!vaddr)
		return -ENOMEM;

	bo->vaddr = vaddr;
	bo->width = w;
	bo->height = h;
	bo->bpp = byte_per_pixel;
	bo->size = aligned_size;
	bo->offset = 0;

	if (func)
		func(bo, w, h, color_table, ARRAY_SIZE(color_table));

	return 0;
}

void ls_bo_free(struct device *dev, struct ls_bo *bo)
{
	dma_free_coherent(dev, bo->size, bo->vaddr, bo->daddr);
	bo->size = 0;
	bo->offset = 0;
	bo->daddr = 0ULL;
	bo->vaddr = NULL;
}

static void fill_one_tile(uint32_t *base,
			  unsigned int tile_w,
			  unsigned int tile_h,
			  unsigned int stride,
			  unsigned int color)
{
	unsigned int i;

	for (i = 0; i < tile_h; ++i) {
		setmem32(base, color, tile_w);
		base += stride;
	}
}

static unsigned int calculate_tile_square_width(struct ls_bo *bo)
{
	const unsigned int nc = ARRAY_SIZE(color_table);
	unsigned int tile_w = bo->width / nc;
	unsigned int tile_h = bo->height / nc;
	unsigned int i;

	if (bo->height % tile_w == 0)
		return tile_w;

	if (bo->width % tile_h == 0)
		return tile_h;

	for (i = 100; i > 7; --i) {
		if ((bo->width % i == 0) && (bo->height % i == 0))
			return i;
	}

	return 8;
}

void ls_bo_draw_random(struct ls_bo *bo)
{
	unsigned int square = calculate_tile_square_width(bo);
	unsigned int *base = bo->vaddr;
	const unsigned int nc = ARRAY_SIZE(color_table);
	unsigned int id = get_random_u32() % nc;
	unsigned int x = (get_random_u32() % bo->width) / square;
	unsigned int y = (get_random_u32() % bo->height) / square;

	base += y * bo->width * square + x * square;
	fill_one_tile(base, square, square, bo->width, color_table[id]);
}


void ls_bo_clear(struct ls_bo *bo, unsigned int w, unsigned int h,
		 const unsigned int *color, unsigned int id)
{
	if (color)
		setmem32(bo->vaddr, color[4], w * h);
	else
		setmem32(bo->vaddr, 0, w * h);
}


void ls_bo_draw_v(struct ls_bo *bo, unsigned int w, unsigned int h,
		  const unsigned int *color, unsigned int num)
{
	/* assume rgba8888 */
	unsigned int seg = w / num;
	unsigned int j, n;

	for (n = 0; n < num; ++n) {
		unsigned int *p = (unsigned int *)bo->vaddr + seg * n;
		for (j = 0; j < h; ++j) {
			setmem32(p, color[n], seg);
			p += w;
		}
	}
}

void ls_bo_draw_h(struct ls_bo *bo, unsigned int width, unsigned int height,
		  const unsigned int *color, unsigned int num)
{
	/* assume rgba8888 */
	unsigned int *addr = bo->vaddr;
	unsigned int vstep = height / num;
	unsigned int rect = width * vstep;
	unsigned int i;

	for (i = 0; i < num; ++i) {
		setmem32(addr, color[i], rect);
		addr += rect;
	}
}

void ls_bo_draw_s(struct ls_bo *bo, unsigned int w, unsigned int h,
		  const unsigned int *color, unsigned int num)
{
	unsigned int square = calculate_tile_square_width(bo);
	unsigned int *base = bo->vaddr;
	unsigned int nw = w / square;
	unsigned int nh = h / square;
	unsigned int j, i;

	for (j = 0; j < nh; ++j) {
		for (i = 0; i < nw; ++i) {
			unsigned int id = (i + j) % num;
			fill_one_tile(base + i * square, square, square, bo->width, color_table[id]);
		}
		base += w * square;
	}
}

static void fill_one_tile_io(uint32_t *base,
			     unsigned int tile_w,
			     unsigned int tile_h,
			     unsigned int stride,
			     unsigned int color)
{
	unsigned int i;
	unsigned int j;

	for (i = 0; i < tile_h; ++i) {
		for (j = 0; j < tile_w; j++)
			writel(color, base + j);
		base += stride;
	}
}

void linkedsemi_debug_draw_square(
	unsigned int *base,
	unsigned int w,
	unsigned int h)
{
	const unsigned int nc = ARRAY_SIZE(color_table);
	unsigned int stride = w;
	unsigned int tile_w = w / nc;
	unsigned int tile_h = h / nc;
	unsigned int nw = w / tile_w;
	unsigned int nh = h / tile_h;
	unsigned int j, i;

	for (j = 0; j < nh; ++j) {
		for (i = 0; i < nw; ++i) {
			unsigned int id = (i + j) % nc;
			fill_one_tile_io(base + i * tile_w,
					 tile_w, tile_h,
					 stride, color_table[id]);
		}
		base += w * tile_h;
	}
}


void ls_bo_dump(struct ls_bo *bo, unsigned int start, unsigned int num)
{
	unsigned char *vaddr = bo->vaddr;
	unsigned int i;

	for (i = start; i < num; ++i) {
		if (i % 16 == 0)
			pr_cont("\n");

		pr_cont("0x%02X, ", vaddr[i]);
	}

	pr_info("\n");
}

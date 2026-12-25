/*
 *  The picture - see dxf.h. The drawing is gone through twice: once to know how
 *  large it is, once to paint it.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dxf.h"

#define MARGIN 24.0
#define LEAST_SIDE 200
/* entities, and pixels, that a picture may take: beyond, the rest is left out
 * rather than the page kept waiting */
#define MOST_STEPS 6e6
#define MOST_WORK 1.2e9

/* what is under the drawing: the screen of a model, the paper of a sheet */
static const unsigned char dark[4] = {33, 40, 48, 255}, white[4] = {255, 255, 255, 255};

struct DxfCanvas
{
	int w, h;
	unsigned char *rgb;
	const unsigned char *back;
	float *a;                         /* (w + 2) x h: a coverage, or what it is the sum of */
	int *lo, *hi;                     /* the part of each row in use, lo > hi if none */
	int top, bottom;
	double work;
	double x0, y1, k;                 /* of the plane, at the top left; pixels per unit */
	float *mask;                      /* w x h: what a clip leaves, or NULL */
	int lwdisplay;
};

#ifdef DXF_TRACE
#include <stdio.h>
FILE *dxf_trace;
#endif

static double clamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

/* ------------------------------------------------------------------------- */
/* The path                                                                  */
/* ------------------------------------------------------------------------- */

void dxf_begin(DxfWalk *w, int closed)
{
	if (w->ns && w->starts[w->ns - 1] == w->np)
		w->ns--;
	if (!dxf_grow((void **)&w->starts, &w->cs, w->ns, 1, sizeof(size_t)) || !dxf_grow((void **)&w->closed, &w->cc, w->ns, 1, 1))
	{
		w->failed = 1;
		return;
	}
	w->starts[w->ns] = w->np;
	w->closed[w->ns++] = (unsigned char)closed;
}

void dxf_add(DxfWalk *w, const DxfMat *m, double x, double y, double z)
{
	DxfPt p;
	p.x = m->m[0][0] * x + m->m[0][1] * y + m->m[0][2] * z + m->m[0][3];
	p.y = m->m[1][0] * x + m->m[1][1] * y + m->m[1][2] * z + m->m[1][3];
	if (!(fabs(p.x) < 1e16 && fabs(p.y) < 1e16) || !w->ns)
		return;
	if (!dxf_grow((void **)&w->p, &w->cp, w->np, 1, sizeof(DxfPt)))
	{
		w->failed = 1;
		return;
	}
	w->steps -= 0.02;
	w->p[w->np++] = p;
}

static size_t part_end(const DxfWalk *w, size_t i) { return i + 1 < w->ns ? w->starts[i + 1] : w->np; }

static void widen(DxfBox *b, double x0, double y0, double x1, double y1)
{
	if (x0 < b->x0) b->x0 = x0;
	if (y0 < b->y0) b->y0 = y0;
	if (x1 > b->x1) b->x1 = x1;
	if (y1 > b->y1) b->y1 = y1;
}

static const DxfBox nothing = {1e300, 1e300, -1e300, -1e300};

static DxfBox path_box(const DxfWalk *w)
{
	DxfBox b = nothing;
	size_t i;
	for (i = 0; i < w->np; i++)
		widen(&b, w->p[i].x, w->p[i].y, w->p[i].x, w->p[i].y);
	return b;
}

static void cut(DxfBox *b, const DxfBox *by)
{
	b->x0 = dxf_max(b->x0, by->x0);
	b->y0 = dxf_max(b->y0, by->y0);
	b->x1 = dxf_min(b->x1, by->x1);
	b->y1 = dxf_min(b->y1, by->y1);
}

/* While measuring, all that a path does. */
static void measure(DxfWalk *w)
{
	DxfBox b = path_box(w);
	if (w->clip)
		cut(&b, w->clip);
	if (w->np && b.x0 <= b.x1 && b.y0 <= b.y1)
		widen(&w->box, b.x0, b.y0, b.x1, b.y1);
	w->np = w->ns = 0;
}

static void to_pixels(DxfWalk *w)
{
	const DxfCanvas *c = w->canvas;
	size_t i;
	for (i = 0; i < w->np; i++)
	{
		w->p[i].x = (w->p[i].x - c->x0) * c->k;
		w->p[i].y = (c->y1 - w->p[i].y) * c->k;
	}
}

void dxf_view(const DxfWalk *w, DxfBox *box)
{
	const DxfCanvas *c = w->canvas;
	box->x0 = c->x0;
	box->y1 = c->y1;
	box->x1 = c->x0 + c->w / c->k;
	box->y0 = c->y1 - c->h / c->k;
}

#ifdef DXF_TRACE
static void trace(const DxfWalk *w, char kind, const DxfColor *color)
{
	size_t i, k;
	if (!dxf_trace)
		return;
	for (i = 0; i < w->ns; i++)
	{
		fprintf(dxf_trace, "%c %d %02x%02x%02x %d", kind, w->closed[i], color->rgb[0], color->rgb[1], color->rgb[2], color->fore);
		for (k = w->starts[i]; k < part_end(w, i); k++)
			fprintf(dxf_trace, " %.9g %.9g", w->p[k].x, w->p[k].y);
		fprintf(dxf_trace, "\n");
	}
}
#else
#define trace(w, kind, color) ((void)0)
#endif

/* ------------------------------------------------------------------------- */
/* Pixels                                                                    */
/* ------------------------------------------------------------------------- */

static void touch(DxfCanvas *c, int y, int x0, int x1)
{
	if (x0 < c->lo[y])
		c->lo[y] = x0;
	if (x1 > c->hi[y])
		c->hi[y] = x1;
	if (y < c->top)
		c->top = y;
	if (y > c->bottom)
		c->bottom = y;
}

typedef enum { LINES, EVEN_ODD, UNION } Rule;

/* The coverage of a pixel, from what is in the canvas; s is the sum so far. */
static float cover(float v, float *s, Rule rule)
{
	if (rule == LINES)
		return v;
	*s += v;
	v = fabsf(*s);
	if (rule == UNION)
		return v > 1 ? 1 : v;
	v = fmodf(v, 2);
	return v > 1 ? 2 - v : v;
}

static void clear_row(DxfCanvas *c, int y)
{
	c->lo[y] = c->w + 2;
	c->hi[y] = -1;
}

/* Paints the coverage and clears it. */
static void paint(DxfCanvas *c, const unsigned char *color, Rule rule)
{
	const float alpha = color[3] / 255.0f;
	int x, y, k;
	for (y = c->top; y <= c->bottom; y++)
	{
		float *a = c->a + (size_t)y * (size_t)(c->w + 2), s = 0;
		unsigned char *p = c->rgb + (size_t)y * (size_t)c->w * 3;
		const float *mask = c->mask ? c->mask + (size_t)y * (size_t)c->w : NULL;
		for (x = c->lo[y]; x <= c->hi[y]; x++)
		{
			float v = cover(a[x], &s, rule);
			a[x] = 0;
			if (v <= 0.002f || x >= c->w)
				continue;
			v *= alpha;
			if (mask)
				v *= mask[x];
			for (k = 0; k < 3; k++)
				p[x * 3 + k] = (unsigned char)(p[x * 3 + k] + (color[k] - p[x * 3 + k]) * v + 0.5f);
		}
		if (c->lo[y] <= c->hi[y])
			c->work += c->hi[y] - c->lo[y] + 1;
		clear_row(c, y);
	}
	c->top = c->h;
	c->bottom = -1;
}

/* The signed area at the right of an edge that is within the picture, pixel by
 * pixel. */
static void inner_edge(DxfCanvas *c, DxfPt p, DxfPt q)
{
	double dir = 1, slope, x;
	int y, last;
	if (p.y == q.y)
		return;
	if (p.y > q.y)
	{
		const DxfPt t = p;
		p = q;
		q = t;
		dir = -1;
	}
	slope = (q.x - p.x) / (q.y - p.y);
	x = p.x;
	last = (int)ceil(q.y);
	c->work += fabs(q.x - p.x) + (q.y - p.y);
	for (y = (int)p.y; y < last && y < c->h; y++)
	{
		float *a = c->a + (size_t)y * (size_t)(c->w + 2);
		const double y0 = p.y > y ? p.y : y, y1 = q.y < y + 1 ? q.y : y + 1;
		const double dy = y1 - y0, d = dy * dir;
		const double next = clamp(p.x + (y1 - p.y) * slope, p.x < q.x ? p.x : q.x, p.x < q.x ? q.x : p.x);
		const double l = x < next ? x : next, r = x < next ? next : x;
		const int i0 = (int)l, i1 = (int)ceil(r);
		if (i1 <= i0 + 1)
		{
			const double m = (l + r) * 0.5 - i0;
			a[i0] += (float)(d - d * m);
			a[i0 + 1] += (float)(d * m);
			touch(c, y, i0, i0 + 1);
		}
		else
		{
			const double s = 1 / (r - l), f0 = l - i0, a0 = 0.5 * s * (1 - f0) * (1 - f0);
			const double f1 = r - i1 + 1, am = 0.5 * s * f1 * f1;
			int i;
			a[i0] += (float)(d * a0);
			if (i1 == i0 + 2)
				a[i0 + 1] += (float)(d * (1 - a0 - am));
			else
			{
				const double a1 = s * (1.5 - f0), a2 = a1 + (i1 - i0 - 3) * s;
				a[i0 + 1] += (float)(d * (a1 - a0));
				for (i = i0 + 2; i < i1 - 1; i++)
					a[i] += (float)(d * s);
				a[i1 - 1] += (float)(d * (1 - a2 - am));
			}
			a[i1] += (float)(d * am);
			touch(c, y, i0, i1);
		}
		x = next;
	}
}

/* Any edge: what is above or below the picture does not count, what is at its
 * sides goes along them. */
static void edge(DxfCanvas *c, DxfPt p, DxfPt q)
{
	const double w = c->w, h = c->h;
	double t[4];
	int n = 0, i;
	DxfPt from;
	if ((p.y <= 0 && q.y <= 0) || (p.y >= h && q.y >= h) || p.y == q.y)
		return;
	if (p.x >= 0 && p.x <= w && q.x >= 0 && q.x <= w && p.y >= 0 && p.y <= h && q.y >= 0 && q.y <= h)
	{
		inner_edge(c, p, q);
		return;
	}
	{
		const double t0 = clamp((0 - p.y) / (q.y - p.y), 0, 1), t1 = clamp((h - p.y) / (q.y - p.y), 0, 1);
		const double lo = t0 < t1 ? t0 : t1, hi = t0 < t1 ? t1 : t0, dx = q.x - p.x;
		t[n++] = lo;
		if (dx != 0)
		{
			double a = (0 - p.x) / dx, b = (w - p.x) / dx;
			if (a > b)
			{
				const double s = a;
				a = b;
				b = s;
			}
			if (a > lo && a < hi)
				t[n++] = a;
			if (b > lo && b < hi)
				t[n++] = b;
		}
		t[n++] = hi;
	}
	for (i = 0; i < n; i++)
	{
		DxfPt to;
		to.x = clamp(p.x + (q.x - p.x) * t[i], 0, w);
		to.y = clamp(p.y + (q.y - p.y) * t[i], 0, h);
		if (i)
			inner_edge(c, from, to);
		from = to;
	}
}

/* A segment with round ends: the largest coverage is kept, so that the segments
 * of a line join without showing. */
static void segment(DxfCanvas *c, DxfPt p, DxfPt q, double width)
{
	const double r = width / 2, reach = r + 1;
	const double most = width < 1 ? width : 1;
	double dx = q.x - p.x, dy = q.y - p.y, l2, a = 0, b = 1;
	int x, y, y0, y1, k;
	/* first cut to the surroundings of the picture */
	for (k = 0; k < 2; k++)
	{
		const double from = k ? p.y : p.x, d = k ? dy : dx, end = (k ? c->h : c->w) + reach + 2, start = -reach - 2;
		if (d == 0)
		{
			if (from < start || from > end)
				return;
			continue;
		}
		a = dxf_max(a, dxf_min((start - from) / d, (end - from) / d));
		b = dxf_min(b, dxf_max((start - from) / d, (end - from) / d));
	}
	if (a > b)
		return;
	if (a > 0 || b < 1)
	{
		const DxfPt o = p;
		p.x = o.x + dx * a;
		p.y = o.y + dy * a;
		q.x = o.x + dx * b;
		q.y = o.y + dy * b;
		dx = q.x - p.x;
		dy = q.y - p.y;
	}
	l2 = dx * dx + dy * dy;
	y0 = (int)floor((p.y < q.y ? p.y : q.y) - reach);
	y1 = (int)ceil((p.y < q.y ? q.y : p.y) + reach);
	if (y0 < 0)
		y0 = 0;
	if (y1 >= c->h)
		y1 = c->h - 1;
	for (y = y0; y <= y1; y++)
	{
		const double cy = y + 0.5;
		double t0 = 0, t1 = 1, xa, xb;
		float *row = c->a + (size_t)y * (size_t)(c->w + 2);
		int x0, x1;
		if (fabs(dy) > 1e-9)
		{
			t0 = clamp((cy - reach - p.y) / dy, 0, 1);
			t1 = clamp((cy + reach - p.y) / dy, 0, 1);
		}
		xa = p.x + dx * t0;
		xb = p.x + dx * t1;
		x0 = (int)floor((xa < xb ? xa : xb) - reach);
		x1 = (int)ceil((xa < xb ? xb : xa) + reach);
		if (x0 < 0)
			x0 = 0;
		if (x1 >= c->w)
			x1 = c->w - 1;
		if (x0 > x1)
			continue;
		c->work += x1 - x0 + 1;
		for (x = x0; x <= x1; x++)
		{
			const double ex = x + 0.5 - p.x, ey = cy - p.y, t = l2 > 0 ? clamp((ex * dx + ey * dy) / l2, 0, 1) : 0;
			const double ux = ex - t * dx, uy = ey - t * dy, d2 = ux * ux + uy * uy;
			float v;
			if (d2 >= (r + 0.5) * (r + 0.5))
				continue;
			v = (float)clamp(r + 0.5 - sqrt(d2), 0, most);
			if (v > row[x])
				row[x] = v;
		}
		touch(c, y, x0, x1);
	}
}

/* White or black, whichever shows; and no line in the colour of the back. */
static void ink(const DxfCanvas *c, const DxfColor *color, int line, unsigned char out[4])
{
	const int is_dark = c->back == dark;
	int k;
	double light;
	memcpy(out, color->rgb, 3);
	out[3] = color->alpha;
	if (color->fore)
		out[0] = out[1] = out[2] = is_dark ? 255 : 0;
	light = 0.3 * out[0] + 0.59 * out[1] + 0.11 * out[2];
	if (line && is_dark && light < 75)
		for (k = 0; k < 3; k++)
			out[k] = (unsigned char)(out[k] + (255 - out[k]) * (75 - light) / (255 - light));
}

/* ------------------------------------------------------------------------- */
/* What a path becomes                                                       */
/* ------------------------------------------------------------------------- */

/* A line of dashes: lengths in pixels, negative for the gaps, 0 for a dot. */
static void dashed(DxfCanvas *c, const DxfPt *p, size_t n, int closed, const double *dash, int count, double width)
{
	double left = fabs(dash[0]);
	int at = 0;
	size_t i;
	for (i = 0; i + (closed ? 0 : 1) < n && c->work < MOST_WORK; i++)
	{
		const DxfPt a = p[i], b = p[i + 1 < n ? i + 1 : 0];
		const double l = dxf_hypot(b.x - a.x, b.y - a.y);
		double s = 0;
		if (!(l > 0))
			continue;
		while (s < l)
		{
			const double e = dxf_min(s + left, l);
			if (dash[at] >= 0)
			{
				const DxfPt u = {a.x + (b.x - a.x) * s / l, a.y + (b.y - a.y) * s / l}, v = {a.x + (b.x - a.x) * e / l, a.y + (b.y - a.y) * e / l};
				segment(c, u, v, width);
			}
			c->work += 4;
			if (s + left > l)
			{
				left -= l - s;
				break;
			}
			s = e;
			at = (at + 1) % count;
			left = fabs(dash[at]);
		}
	}
}

void dxf_stroke(DxfWalk *w, const DxfPen *pen)
{
	DxfCanvas *c = w->canvas;
	unsigned char color[4];
	double dash[24], total = 0, width = 1.15;
	int count = 0;
	size_t i, k;
	if (!c)
	{
		measure(w);
		return;
	}
	trace(w, 'L', &pen->color);
	to_pixels(w);
	if (c->lwdisplay && pen->weight > 25)
		/* as on a sheet of 420 mm */
		width = dxf_max(width, pen->weight / 100.0 * DXF_WIDTH / 420);
	if (pen->ltype >= 0)
	{
		const DxfLtype *l = &w->d->ltypes[pen->ltype];
		const double scale = fabs(w->d->ltscale * pen->ltscale) * c->k;
		for (count = 0; count < l->n; count++)
		{
			dash[count] = l->dash[count] * scale;
			total += fabs(dash[count]);
		}
		if (!(total > 4))
			count = 0;                /* closer than can be seen */
	}
	for (i = 0; i < w->ns && c->work < MOST_WORK; i++)
	{
		const DxfPt *p = w->p + w->starts[i];
		const size_t n = part_end(w, i) - w->starts[i];
		if (n == 1)
			segment(c, p[0], p[0], dxf_max(width, 2));
		else if (count)
			dashed(c, p, n, w->closed[i], dash, count, width);
		else
		{
			for (k = 1; k < n && c->work < MOST_WORK; k++)
				segment(c, p[k - 1], p[k], width);
			if (w->closed[i] && n > 2)
				segment(c, p[n - 1], p[0], width);
		}
	}
	ink(c, &pen->color, 1, color);
	paint(c, color, LINES);
	w->np = w->ns = 0;
}

static void edges(DxfWalk *w)
{
	size_t i, k;
	for (i = 0; i < w->ns && w->canvas->work < MOST_WORK; i++)
	{
		const size_t a = w->starts[i], b = part_end(w, i);
		for (k = a; k < b; k++)
			edge(w->canvas, w->p[k], w->p[k + 1 < b ? k + 1 : a]);
	}
}

void dxf_fill(DxfWalk *w, const DxfColor *color, DxfRule rule)
{
	unsigned char c[4];
	if (!w->canvas)
	{
		measure(w);
		return;
	}
	trace(w, rule == DXF_UNION ? 'U' : 'F', color);
	to_pixels(w);
	edges(w);
	ink(w->canvas, color, rule == DXF_UNION, c);
	paint(w->canvas, c, rule == DXF_UNION ? UNION : EVEN_ODD);
	w->np = w->ns = 0;
}

void dxf_erase(DxfWalk *w)
{
	if (!w->canvas)
	{
		measure(w);
		return;
	}
	to_pixels(w);
	edges(w);
	paint(w->canvas, w->canvas->back, EVEN_ODD);
	w->np = w->ns = 0;
}

/* The clip there was is given back, to be restored. While measuring, a clip is
 * a box; NULL for none is told by the address of this. */
static float none;

void *dxf_clip(DxfWalk *w)
{
	DxfCanvas *c = w->canvas;
	float *mask;
	int x, y;
	if (!c)
	{
		DxfBox *b = malloc(sizeof(*b)), *old = w->clip;
		if (!b)
		{
			w->failed = 1;
			w->np = w->ns = 0;
			return NULL;
		}
		*b = path_box(w);
		if (old)
			cut(b, old);
		w->clip = b;
		w->np = w->ns = 0;
		return old ? (void *)old : (void *)&none;
	}
	if (!(mask = calloc((size_t)c->w * (size_t)c->h, sizeof(float))))
	{
		w->failed = 1;
		w->np = w->ns = 0;
		return NULL;
	}
	c->work += c->w * (double)c->h / 4;
	to_pixels(w);
	edges(w);
	for (y = c->top; y <= c->bottom; y++)
	{
		float *a = c->a + (size_t)y * (size_t)(c->w + 2), s = 0;
		const size_t row = (size_t)y * (size_t)c->w;
		for (x = c->lo[y]; x <= c->hi[y]; x++)
		{
			const float v = cover(a[x], &s, EVEN_ODD);
			a[x] = 0;
			if (x < c->w)
				mask[row + (size_t)x] = c->mask ? v * c->mask[row + (size_t)x] : v;
		}
		clear_row(c, y);
	}
	c->top = c->h;
	c->bottom = -1;
	w->np = w->ns = 0;
	{
		float *old = c->mask;
		c->mask = mask;
		return old ? (void *)old : (void *)&none;
	}
}

void dxf_unclip(DxfWalk *w, void *clip)
{
	if (!w->canvas)
	{
		free(w->clip);
		w->clip = clip == &none ? NULL : clip;
	}
	else
	{
		free(w->canvas->mask);
		w->canvas->mask = clip == &none ? NULL : clip;
	}
}

/* ------------------------------------------------------------------------- */

static int is_empty(const DxfBox *b) { return !(b->x0 <= b->x1 && b->y0 <= b->y1); }

static int measured(DxfWalk *w, const DxfBlock *b)
{
	w->steps = MOST_STEPS;
	w->skipped = 0;
	w->box = w->far_box = nothing;
	if (!b)
		return 0;
	dxf_walk(w, b);
	if (is_empty(&w->box) && !is_empty(&w->far_box))
	{
		/* only lines without end */
		const double r = dxf_max(dxf_max(w->far_box.x1 - w->far_box.x0, w->far_box.y1 - w->far_box.y0) / 2, 1);
		w->box = w->far_box;
		w->box.x0 -= r;
		w->box.y0 -= r;
		w->box.x1 += r;
		w->box.y1 += r;
	}
	return !is_empty(&w->box);
}

static const DxfBlock *named(const Dxf *d, const char *name)
{
	const DxfStr s = {name, (unsigned int)strlen(name)};
	const long i = dxf_find(d->blocks, d->nblocks, sizeof(DxfBlock), s);
	return i < 0 ? NULL : &d->blocks[i];
}

/* The model, or if there is nothing in it the first sheet that has something. */
static const DxfBlock *look(DxfWalk *w, const unsigned char **back)
{
	const Dxf *d = w->d;
	const DxfBlock *b;
	char name[16] = "*Paper_Space";
	int i;
	*back = dark;
	if (measured(w, &d->model))
		return &d->model;
	if (!w->failed && (b = named(d, "*Model_Space")) && measured(w, b))
		return b;
	*back = white;
	if (!w->failed && measured(w, &d->paper))
		return &d->paper;
	for (i = -1; i < 10 && !w->failed; i++)
	{
		name[12] = (char)(i < 0 ? 0 : '0' + i);
		if ((b = named(d, name)) && measured(w, b))
			return b;
	}
	return NULL;
}

static const DxfBlock *choose(DxfWalk *w, const unsigned char **back)
{
	const DxfBlock *b = look(w, back);
	if (b || w->failed)
		return b;
	w->defpoints = 1;
	return look(w, back);
}

int dxf_draw(const unsigned char *data, size_t size, DxfPicture *out)
{
	Dxf d;
	DxfWalk w;
	DxfCanvas c;
	const DxfBlock *what = NULL;
	double bw, bh, side;
	int res, i;
	memset(out, 0, sizeof(*out));
	memset(&w, 0, sizeof(w));
	memset(&c, 0, sizeof(c));
	res = dxf_load(&d, data, size);
	if (res != DXF_OK)
		goto end;
	w.d = &d;
	what = choose(&w, &c.back);
	if (w.failed || !what)
	{
		res = w.failed ? DXF_ERR_MEMORY : DXF_ERR_EMPTY;
		goto end;
	}
	bw = w.box.x1 - w.box.x0;
	bh = w.box.y1 - w.box.y0;
	side = dxf_max(bw, bh);
	/* a point, or the numbers are too large for what is between them */
	if (!(side > dxf_max(dxf_max(fabs(w.box.x0), fabs(w.box.x1)), dxf_max(fabs(w.box.y0), fabs(w.box.y1))) * 1e-12) || !(side > 1e-12))
		side = 1;
	c.k = (DXF_WIDTH - 2 * MARGIN) / side;
	c.w = (int)clamp(ceil(bw * c.k + 2 * MARGIN - 1e-6), LEAST_SIDE, DXF_WIDTH);
	c.h = (int)clamp(ceil(bh * c.k + 2 * MARGIN - 1e-6), LEAST_SIDE, DXF_WIDTH);
	c.x0 = (w.box.x0 + w.box.x1) / 2 - c.w / 2.0 / c.k;
	c.y1 = (w.box.y0 + w.box.y1) / 2 + c.h / 2.0 / c.k;
	c.lwdisplay = d.lwdisplay;
	c.top = c.h;
	c.bottom = -1;
	c.rgb = malloc((size_t)c.w * (size_t)c.h * 3);
	c.a = calloc((size_t)(c.w + 2) * (size_t)c.h, sizeof(float));
	c.lo = malloc((size_t)c.h * sizeof(int));
	c.hi = malloc((size_t)c.h * sizeof(int));
	if (!c.rgb || !c.a || !c.lo || !c.hi)
	{
		res = DXF_ERR_MEMORY;
		goto end;
	}
	for (i = 0; i < c.w * c.h; i++)
		memcpy(c.rgb + (size_t)i * 3, c.back, 3);
	for (i = 0; i < c.h; i++)
		clear_row(&c, i);
	w.canvas = &c;
	w.scale = c.k;
	w.steps = MOST_STEPS;
	w.skipped = 0;
	dxf_walk(&w, what);
	if (w.failed)
	{
		res = DXF_ERR_MEMORY;
		goto end;
	}
	out->rgb = c.rgb;
	c.rgb = NULL;
	out->width = c.w;
	out->height = c.h;
	out->skipped = w.skipped;
	out->partial = w.steps < 0 || c.work >= MOST_WORK;
end:
	free(c.rgb);
	free(c.a);
	free(c.lo);
	free(c.hi);
	free(w.p);
	free(w.starts);
	free(w.closed);
	dxf_free(&d);
	return res;
}

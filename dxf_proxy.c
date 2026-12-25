/*
 *  The entities of other programs (the walls and doors of AutoCAD Architecture,
 *  the symbols of AutoCAD Mechanical...). The file has, for those who do not know
 *  them, a list of what to draw: pieces of binary data, each with its size and
 *  its kind - see dxf.h.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dxf.h"

#define PI 3.14159265358979323846

typedef struct { const unsigned char *s; size_t i, n; int bad; } Bytes;

static uint32_t u32(Bytes *b)
{
	uint32_t v;
	if (b->n - b->i < 4)
	{
		b->bad = 1;
		b->i = b->n;
		return 0;
	}
	v = (uint32_t)b->s[b->i] | (uint32_t)b->s[b->i + 1] << 8 | (uint32_t)b->s[b->i + 2] << 16 | (uint32_t)b->s[b->i + 3] << 24;
	b->i += 4;
	return v;
}

static double as_double(const unsigned char *s)
{
	uint64_t u = 0;
	double v;
	int k;
	for (k = 7; k >= 0; k--)
		u = u << 8 | s[k];
	memcpy(&v, &u, 8);
	return isfinite(v) && fabs(v) < 1e15 ? v : 0;
}

static double f64(Bytes *b)
{
	if (b->n - b->i < 8)
	{
		b->bad = 1;
		b->i = b->n;
		return 0;
	}
	b->i += 8;
	return as_double(b->s + b->i - 8);
}

static void vec(Bytes *b, double v[3])
{
	v[0] = f64(b);
	v[1] = f64(b);
	v[2] = f64(b);
}

/* ------------------------------------------------------------------------- */
/* Polylines are packed bit by bit, as in a DWG file                         */
/* ------------------------------------------------------------------------- */

typedef struct { const unsigned char *s; size_t i, n; int bad; } Bits;

static unsigned int bits(Bits *b, int n)
{
	unsigned int v = 0;
	if (b->n - b->i < (size_t)n)
	{
		b->bad = 1;
		b->i = b->n;
		return 0;
	}
	for (; n > 0; n--, b->i++)
		v = v << 1 | (b->s[b->i >> 3] >> (7 - (b->i & 7)) & 1u);
	return v;
}

static void raw(Bits *b, unsigned char *out, int n)
{
	int k;
	for (k = 0; k < n; k++)
		out[k] = (unsigned char)bits(b, 8);
}

static long whole(Bits *b, int is_short)
{
	unsigned char s[4] = {0, 0, 0, 0};
	switch (bits(b, 2))
	{
	case 0:
		raw(b, s, is_short ? 2 : 4);
		return (long)(int32_t)((uint32_t)s[0] | (uint32_t)s[1] << 8 | (uint32_t)s[2] << 16 | (uint32_t)s[3] << 24);
	case 1: return (long)bits(b, 8);
	case 2: return 0;
	default: return is_short ? 256 : 0;
	}
}

static double real(Bits *b)
{
	unsigned char s[8];
	switch (bits(b, 2))
	{
	case 0:
		raw(b, s, 8);
		return as_double(s);
	case 1: return 1;
	default: return 0;
	}
}

/* A number as the last one, but for some of its bytes. */
static double real_after(Bits *b, unsigned char last[8])
{
	switch (bits(b, 2))
	{
	case 0: break;
	case 1: raw(b, last, 4); break;
	case 2:
		raw(b, last + 4, 2);
		raw(b, last, 4);
		break;
	default: raw(b, last, 8);
	}
	return as_double(last);
}

static void packed_line(DxfWalk *w, const DxfMat *m, const unsigned char *s, size_t n, const DxfPen *pen)
{
	Bits b = {s, 32, n * 8, 0};
	DxfVertex *v;
	double width = 0, z = 0, normal[3] = {0, 0, 1};
	unsigned char lx[8], ly[8];
	long points, bulges = 0, ids = 0, widths = 0, i;
	const long flags = whole(&b, 1);
	DxfMat at;
	if (flags & 4)
		width = real(&b);
	if (flags & 8)
		z = real(&b);
	if (flags & 2)
		real(&b);
	if (flags & 1)
		for (i = 0; i < 3; i++)
			normal[i] = real(&b);
	points = whole(&b, 0);
	if (flags & 16)
		bulges = whole(&b, 0);
	if (flags & 1024)
		ids = whole(&b, 0);
	if (flags & 32)
		widths = whole(&b, 0);
	/* (each takes two bits at least) */
	if (b.bad || points < 1 || bulges < 0 || ids < 0 || widths < 0 || (size_t)points > n * 4 || (size_t)bulges > n * 4 || (size_t)ids > n * 4 || (size_t)widths > n * 4)
		return;
	if (!(v = calloc((size_t)points, sizeof(*v))))
	{
		w->failed = 1;
		return;
	}
	raw(&b, lx, 8);
	raw(&b, ly, 8);
	for (i = 0; i < points; i++)
	{
		v[i].x = i ? real_after(&b, lx) : as_double(lx);
		v[i].y = i ? real_after(&b, ly) : as_double(ly);
		v[i].w0 = v[i].w1 = width;
	}
	for (i = 0; i < bulges; i++)
	{
		const double t = real(&b);
		if (i < points)
			v[i].bulge = t;
	}
	for (i = 0; i < ids; i++)
		whole(&b, 0);
	for (i = 0; i < widths; i++)
	{
		const double w0 = real(&b), w1 = real(&b);
		if (i < points)
		{
			v[i].w0 = w0;
			v[i].w1 = w1;
		}
	}
	at = dxf_plane(normal);
	at = dxf_mul(m, &at);
	if (!b.bad)
		dxf_polyline(w, &at, v, (size_t)points, flags & 512 ? 1 : 0, z, pen);
	free(v);
}

/* ------------------------------------------------------------------------- */

typedef struct
{
	DxfWalk *w;
	const DxfPen *base;               /* of the entity */
	DxfPen pen;
	long layer;
	int hidden, fill;
} State;

static void set_color(State *s, int number, long rgb)
{
	const unsigned char alpha = s->base->color.alpha;
	const Dxf *d = s->w->d;
	if (rgb >= 0)
	{
		s->pen.color.rgb[0] = (unsigned char)(rgb >> 16);
		s->pen.color.rgb[1] = (unsigned char)(rgb >> 8);
		s->pen.color.rgb[2] = (unsigned char)rgb;
		s->pen.color.fore = 0;
	}
	else if (number == 0 || (number >= 256 && s->layer < 0) || number < 0)
		s->pen.color = s->base->color;
	else if (number >= 256)
	{
		const DxfLayer *l = &d->layers[s->layer];
		if (l->rgb >= 0)
			set_color(s, 0, l->rgb);
		else
			dxf_aci(l->color, &s->pen.color);
	}
	else
		dxf_aci(number, &s->pen.color);
	s->pen.color.alpha = alpha;
}

static void set_layer(State *s, uint32_t number)
{
	const Dxf *d = s->w->d;
	size_t i;
	s->w->steps -= 0.001 * (double)d->nlayers;
	for (i = 0; i < d->nlayers; i++)
		if (d->layers[i].number == number)
		{
			/* the layer 0 is that of the entity */
			s->layer = dxf_is(d->layers[i].name, "0") ? s->base->layer : (long)i;
			s->hidden = s->layer >= 0 && (d->layers[s->layer].off || d->layers[s->layer].frozen);
			return;
		}
}

static void points_of(State *s, const DxfMat *m, Bytes *b, uint32_t n, int closed)
{
	uint32_t i;
	double p[3];
	if (n > (b->n - b->i) / 24)
		return;
	dxf_begin(s->w, closed);
	for (i = 0; i < n; i++)
	{
		vec(b, p);
		dxf_add(s->w, m, p[0], p[1], p[2]);
	}
}

static void ring(State *s, const DxfMat *m, const double c[3], const double n[3], const double from[3], double r, double angle)
{
	double u[3], v[3], l = sqrt(from[0] * from[0] + from[1] * from[1] + from[2] * from[2]);
	int k;
	if (!(l > 0))
		return;
	for (k = 0; k < 3; k++)
		u[k] = from[k] / l * r;
	v[0] = n[1] * u[2] - n[2] * u[1];
	v[1] = n[2] * u[0] - n[0] * u[2];
	v[2] = n[0] * u[1] - n[1] * u[0];
	dxf_begin(s->w, 0);
	dxf_arc(s->w, m, c, u, v, 0, angle);
	dxf_stroke(s->w, &s->pen);
}

/* The circle through three points, or the arc from the first to the last. */
static void by_three(State *s, const DxfMat *m, Bytes *b, int whole_one)
{
	double p[3][3], ax, ay, bx, by, d, cx, cy, r, a0, a1, a2;
	double c[3], u[3] = {0, 0, 0}, v[3] = {0, 0, 0};
	int k;
	for (k = 0; k < 3; k++)
		vec(b, p[k]);
	ax = p[1][0] - p[0][0];
	ay = p[1][1] - p[0][1];
	bx = p[2][0] - p[0][0];
	by = p[2][1] - p[0][1];
	d = 2 * (ax * by - ay * bx);
	if (!(fabs(d) > 1e-300))
		return;
	cx = (by * (ax * ax + ay * ay) - ay * (bx * bx + by * by)) / d;
	cy = (ax * (bx * bx + by * by) - bx * (ax * ax + ay * ay)) / d;
	r = dxf_hypot(cx, cy);
	c[0] = p[0][0] + cx;
	c[1] = p[0][1] + cy;
	c[2] = p[0][2];
	u[0] = v[1] = r;
	a0 = atan2(-cy, -cx);
	a1 = atan2(ay - cy, ax - cx) - a0;
	a2 = atan2(by - cy, bx - cx) - a0;
	a1 += a1 < 0 ? 2 * PI : 0;
	a2 += a2 < 0 ? 2 * PI : 0;
	if (a1 > a2)
		a2 -= 2 * PI;
	dxf_begin(s->w, 0);
	dxf_arc(s->w, m, c, u, v, a0, whole_one ? a0 + 2 * PI : a0 + a2);
	dxf_stroke(s->w, &s->pen);
}

static void shell(State *s, const DxfMat *m, Bytes *b)
{
	const uint32_t n = u32(b);
	const size_t from = b->i;
	int64_t left;
	uint32_t k;
	if (n > (b->n - b->i) / 24)
		return;
	b->i += (size_t)n * 24;
	for (left = u32(b); left > 0 && !b->bad && s->w->steps >= 0;)
	{
		const int32_t c = (int32_t)u32(b);
		const uint32_t count = c < 0 ? 0u - (uint32_t)c : (uint32_t)c;
		left -= (int64_t)count + 1;
		if (count > (b->n - b->i) / 4)
			break;
		dxf_begin(s->w, 1);
		for (k = 0; k < count; k++)
		{
			const uint32_t at = u32(b);
			Bytes p = *b;
			double v[3];
			if (at >= n)
				continue;
			p.i = from + (size_t)at * 24;
			vec(&p, v);
			dxf_add(s->w, m, v[0], v[1], v[2]);
		}
	}
	dxf_stroke(s->w, &s->pen);
}

static void grid(State *s, const DxfMat *m, Bytes *b)
{
	const uint32_t rows = u32(b), cols = u32(b);
	const size_t from = b->i;
	uint32_t i, j;
	int k;
	if (!rows || !cols || rows > (b->n - b->i) / 24 || cols > (b->n - b->i) / 24 / rows)
		return;
	for (k = 0; k < 2; k++)
		for (i = 0; i < (k ? cols : rows); i++)
		{
			dxf_begin(s->w, 0);
			for (j = 0; j < (k ? rows : cols); j++)
			{
				Bytes p = *b;
				double v[3];
				p.i = from + ((size_t)(k ? j : i) * cols + (k ? i : j)) * 24;
				vec(&p, v);
				dxf_add(s->w, m, v[0], v[1], v[2]);
			}
		}
	dxf_stroke(s->w, &s->pen);
}

/* A text ends with a zero, and what follows is on a multiple of four bytes. */
static DxfStr string(Bytes *b, int wide)
{
	DxfStr v;
	const size_t from = b->i, step = wide ? 2 : 1;
	size_t i = from;
	while (i + step <= b->n && (b->s[i] || (wide && b->s[i + 1])))
		i += step;
	v.s = (const char *)b->s + from;
	v.len = (unsigned int)(i - from);
	i = (i + step + 3) & ~(size_t)3;
	if (i > b->n)
	{
		b->bad = 1;
		i = b->n;
	}
	b->i = i;
	return v;
}

static void label(State *s, const DxfMat *m, Bytes *b, int wide, int more)
{
	double at[3], n[3], x[3], h, width, oblique;
	DxfStr v;
	DxfMat a, o;
	int gen = 0, k;
	vec(b, at);
	vec(b, n);
	vec(b, x);
	if (more)
	{
		v = string(b, wide);
		u32(b);
		u32(b);
	}
	h = f64(b);
	width = f64(b);
	oblique = f64(b);
	if (more)
	{
		f64(b);
		gen = (u32(b) ? 2 : 0) | (u32(b) ? 4 : 0);
	}
	else
		v = string(b, wide);
	if (b->bad && !v.len)
		return;
	a = dxf_move(at[0], at[1], at[2]);
	a = dxf_mul(m, &a);
	o = dxf_plane(n);
	{
		/* its direction, in the world */
		const double u = x[0] * o.m[0][0] + x[1] * o.m[1][0] + x[2] * o.m[2][0], w = x[0] * o.m[0][1] + x[1] * o.m[1][1] + x[2] * o.m[2][1];
		const DxfMat turn = dxf_turn(atan2(w, u) * 180 / PI);
		a = dxf_mul(&a, &o);
		a = dxf_mul(&a, &turn);
	}
	for (k = 0; k < 2; k++)
		if (gen >> (k + 1) & 1)
		{
			const DxfMat mirror = {{{k ? 1 : -1, 0, 0, 0}, {0, k ? -1 : 1, 0, 0}, {0, 0, 1, 0}}};
			a = dxf_mul(&a, &mirror);
		}
	dxf_label(s->w, &a, &s->pen, v, wide, h, width, oblique * 180 / PI);
}

static int from_hex(char c) { return c >= '0' && c <= '9' ? c - '0' : (c | 32) >= 'a' && (c | 32) <= 'f' ? (c | 32) - 'a' + 10 : -1; }

/* The data that draws the entity: NULL if there is none. */
static unsigned char *graphics(const Dxf *d, const DxfEntity *e, size_t *size)
{
	size_t i = e->a, n = 0, want;
	unsigned char *out;
	while (i + 1 < e->b && !((d->t[i].code == 92 || d->t[i].code == 160) && d->t[i + 1].code == 310))
		i++;
	if (i + 1 >= e->b)
		return NULL;
	want = (size_t)dxf_min(dxf_max(dxf_num(d->t[i].v), 0), 1e9);
	{
		size_t k, room = 0;
		for (k = i + 1; k < e->b && d->t[k].code == 310; k++)
			room += d->t[k].v.len / 2;
		if (want > room)
			want = room;
	}
	if (want < 16 || !(out = malloc(want)))
		return NULL;
	for (i++; i < e->b && d->t[i].code == 310 && n < want; i++)
	{
		unsigned int k;
		for (k = 0; k + 1 < d->t[i].v.len && n < want; k += 2)
		{
			const int a = from_hex(d->t[i].v.s[k]), b = from_hex(d->t[i].v.s[k + 1]);
			if (a < 0 || b < 0)
				break;
			out[n++] = (unsigned char)(a << 4 | b);
		}
	}
	*size = n;
	return out;
}

int dxf_proxy(DxfWalk *w, const DxfMat *top, const DxfEntity *e, const DxfPen *pen)
{
	size_t size, i;
	unsigned char *data = graphics(w->d, e, &size);
	State s;
	DxfMat stack[16], m = *top;
	int depth = 0;
	if (!data)
		return 0;
	memset(&s, 0, sizeof(s));
	s.w = w;
	s.base = pen;
	s.pen = *pen;
	s.layer = pen->layer;
	for (i = 8; i + 8 <= size && w->steps >= 0 && !w->failed;)
	{
		Bytes b = {data, i, size, 0};
		const uint32_t len = u32(&b), kind = u32(&b);
		double p[3], n[3], v[3], r;
		int drawn = 1;
		if (len < 8 || len > size - i)
			break;
		b.n = i + len;
		i += len;
		w->steps -= 0.5;
		switch (kind)
		{
		case 14:
			set_color(&s, (int)dxf_min(u32(&b), 256), -1);
			continue;
		case 16:
			set_layer(&s, u32(&b));
			continue;
		case 20:
			s.fill = u32(&b) != 0;
			continue;
		case 22:
		{
			const uint32_t c = u32(&b);
			set_color(&s, c >> 24 == 0xC1 ? 0 : c >> 24 == 0xC3 ? (int)(c & 255) : 256, c >> 24 == 0xC2 ? (long)(c & 0xFFFFFF) : -1);
			continue;
		}
		case 18:
		{
			/* (the first two in the table, by layer and by block, do not count) */
			const uint32_t t = u32(&b);
			size_t k;
			s.pen.ltype = t == 32766 ? pen->ltype : -1;
			for (k = 0; k < w->d->nltypes && t < 32766; k++)
				if (w->d->ltypes[k].number == t + 2)
					s.pen.ltype = (long)k;
			continue;
		}
		case 24:
			s.pen.ltscale = f64(&b);
			continue;
		case 29:
		case 30:
			if (depth < 16)
			{
				DxfMat a;
				int k;
				for (k = 0; k < 12; k++)
					a.m[k / 4][k % 4] = f64(&b);
				stack[depth] = m;
				if (!b.bad)
					m = dxf_mul(top, &a);
			}
			depth++;
			continue;
		case 31:
			if (depth > 0 && --depth < 16)
				m = stack[depth];
			continue;
		}
		if (s.hidden)
			continue;
		switch (kind)
		{
		case 2:
			vec(&b, p);
			r = f64(&b);
			vec(&b, n);
			{
				const DxfMat o = dxf_plane(n);
				v[0] = o.m[0][0];
				v[1] = o.m[1][0];
				v[2] = o.m[2][0];
			}
			if (!b.bad)
				ring(&s, &m, p, n, v, r, 2 * PI);
			break;
		case 3:
			by_three(&s, &m, &b, 1);
			break;
		case 4:
			vec(&b, p);
			r = f64(&b);
			vec(&b, n);
			vec(&b, v);
			{
				const double angle = f64(&b);
				if (!b.bad && fabs(angle) < 100)
					ring(&s, &m, p, n, v, r, angle);
			}
			break;
		case 5:
			by_three(&s, &m, &b, 0);
			break;
		case 6:
		case 32:
			points_of(&s, &m, &b, u32(&b), 0);
			dxf_stroke(w, &s.pen);
			break;
		case 7:
			points_of(&s, &m, &b, u32(&b), 1);
			if (s.fill)
				dxf_fill(w, &s.pen.color, DXF_EVEN_ODD);
			else
				dxf_stroke(w, &s.pen);
			break;
		case 8:
			grid(&s, &m, &b);
			break;
		case 9:
			shell(&s, &m, &b);
			break;
		case 10:
		case 36:
			label(&s, &m, &b, kind == 36, 0);
			break;
		case 11:
		case 38:
			label(&s, &m, &b, kind == 38, 1);
			break;
		case 33:
			packed_line(w, &m, data + b.i, b.n - b.i, &s.pen);
			break;
		case 44:
		{
			double u[3], major, minor, a0, a1, turn;
			DxfMat o;
			int k;
			vec(&b, p);
			vec(&b, n);
			major = f64(&b);
			minor = f64(&b);
			a0 = f64(&b);
			a1 = f64(&b);
			turn = f64(&b);
			if (b.bad || fabs(a1 - a0) > 100)
				break;
			o = dxf_plane(n);
			for (k = 0; k < 3; k++)
			{
				u[k] = major * (o.m[k][0] * cos(turn) + o.m[k][1] * sin(turn));
				v[k] = minor * (o.m[k][1] * cos(turn) - o.m[k][0] * sin(turn));
			}
			dxf_begin(w, 0);
			dxf_arc(w, &m, p, u, v, a0, a1 > a0 ? a1 : a1 + 2 * PI);
			dxf_stroke(w, &s.pen);
			break;
		}
		default:
			drawn = 0;
		}
		if (drawn)
			s.fill = 0;
	}
	free(data);
	return 1;
}

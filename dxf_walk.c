/*
 *  The entities, turned into lines and surfaces seen from above - see dxf.h.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dxf.h"
#include "dxf_tables.h"

#define PI 3.14159265358979323846
#define RAD (PI / 180)
#define MOST_DEPTH 24

/* ------------------------------------------------------------------------- */
/* Places                                                                    */
/* ------------------------------------------------------------------------- */

DxfMat dxf_mul(const DxfMat *a, const DxfMat *b)
{
	DxfMat r;
	int i, j;
	for (i = 0; i < 3; i++)
		for (j = 0; j < 4; j++)
			r.m[i][j] = a->m[i][0] * b->m[0][j] + a->m[i][1] * b->m[1][j] + a->m[i][2] * b->m[2][j] + (j == 3 ? a->m[i][3] : 0);
	return r;
}

DxfMat dxf_move(double x, double y, double z)
{
	const DxfMat r = {{{1, 0, 0, x}, {0, 1, 0, y}, {0, 0, 1, z}}};
	return r;
}

DxfMat dxf_turn(double angle)
{
	const double c = cos(angle * RAD), s = sin(angle * RAD);
	const DxfMat r = {{{c, -s, 0, 0}, {s, c, 0, 0}, {0, 0, 1, 0}}};
	return r;
}

static DxfMat resize(double x, double y, double z)
{
	const DxfMat r = {{{x, 0, 0, 0}, {0, y, 0, 0}, {0, 0, z, 0}}};
	return r;
}

static int unit(double v[3])
{
	const double l = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
	if (!(l > 1e-12))
		return 0;
	v[0] /= l;
	v[1] /= l;
	v[2] /= l;
	return 1;
}

static void cross(const double a[3], const double b[3], double r[3])
{
	r[0] = a[1] * b[2] - a[2] * b[1];
	r[1] = a[2] * b[0] - a[0] * b[2];
	r[2] = a[0] * b[1] - a[1] * b[0];
}

/* The plane of an entity, from its normal: the arbitrary axis algorithm. */
DxfMat dxf_plane(double n[3])
{
	static const double y[3] = {0, 1, 0}, z[3] = {0, 0, 1};
	double ax[3], ay[3];
	DxfMat r = dxf_move(0, 0, 0);
	int i;
	if (!unit(n) || (n[0] == 0 && n[1] == 0 && n[2] > 0))
		return r;
	if (fabs(n[0]) < 1.0 / 64 && fabs(n[1]) < 1.0 / 64)
		cross(y, n, ax);
	else
		cross(z, n, ax);
	unit(ax);
	cross(n, ax, ay);
	unit(ay);
	for (i = 0; i < 3; i++)
	{
		r.m[i][0] = ax[i];
		r.m[i][1] = ay[i];
		r.m[i][2] = n[i];
	}
	return r;
}

DxfMat dxf_ocs(const Dxf *d, const DxfEntity *e)
{
	double n[3];
	if (!dxf_point(d, e, 210, n))
		return dxf_move(0, 0, 0);
	return dxf_plane(n);
}

/* How much larger it may make things. */
double dxf_scale_of(const DxfMat *m)
{
	double most = 0;
	int j;
	for (j = 0; j < 3; j++)
	{
		const double l = dxf_hypot(m->m[0][j], m->m[1][j]);
		if (l > most)
			most = l;
	}
	return most;
}

static int invert(const DxfMat *a, DxfMat *r)
{
	const double (*m)[4] = a->m;
	double c[3][3], det;
	int i, j;
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
		{
			const int i1 = (i + 1) % 3, i2 = (i + 2) % 3, j1 = (j + 1) % 3, j2 = (j + 2) % 3;
			c[j][i] = m[i1][j1] * m[i2][j2] - m[i1][j2] * m[i2][j1];
		}
	det = m[0][0] * c[0][0] + m[0][1] * c[1][0] + m[0][2] * c[2][0];
	if (!(fabs(det) > 1e-30))
		return 0;
	for (i = 0; i < 3; i++)
	{
		for (j = 0; j < 3; j++)
			r->m[i][j] = c[i][j] / det;
		r->m[i][3] = -(r->m[i][0] * m[0][3] + r->m[i][1] * m[1][3] + r->m[i][2] * m[2][3]);
	}
	return 1;
}

/* ------------------------------------------------------------------------- */
/* Curves                                                                    */
/* ------------------------------------------------------------------------- */

/* Pieces for an arc of this radius, so that they do not show. */
static int pieces(const DxfWalk *w, const DxfMat *m, double r, double angle)
{
	const double px = fabs(r) * dxf_scale_of(m) * w->scale;
	double step = 3 * RAD, n;
	if (w->scale > 0)
		step = px < 0.5 ? PI / 2 : 2 * acos(1 - dxf_min(0.08 / px, 0.3));
	n = ceil(fabs(angle) / dxf_max(step, 1e-3));
	return n < 2 ? 2 : n > 4000 ? 4000 : (int)n;
}

/* An ellipse of centre c and half axes u and v, from a0 to a1 (radians). */
static void arc(DxfWalk *w, const DxfMat *m, const double c[3], const double u[3], const double v[3], double a0, double a1, int first)
{
	const double r = dxf_max(sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]), sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));
	const int n = pieces(w, m, r, a1 - a0);
	int i;
	for (i = first; i <= n; i++)
	{
		const double a = i == n ? a1 : a0 + (a1 - a0) * i / n, x = cos(a), y = sin(a);
		dxf_add(w, m, c[0] + u[0] * x + v[0] * y, c[1] + u[1] * x + v[1] * y, c[2] + u[2] * x + v[2] * y);
	}
}

void dxf_arc(DxfWalk *w, const DxfMat *m, const double c[3], const double u[3], const double v[3], double a0, double a1)
{
	arc(w, m, c, u, v, a0, a1, 0);
}

static void circle(DxfWalk *w, const DxfMat *m, double x, double y, double z, double r, double a0, double a1, int first)
{
	const double c[3] = {x, y, z}, u[3] = {r, 0, 0}, v[3] = {0, r, 0};
	arc(w, m, c, u, v, a0, a1, first);
}

/* The arc of a bulge - the tangent of a quarter of its angle - after p. */
typedef struct { double cx, cy, r, a0, a1; } Bulge;

static int bulge_of(double x0, double y0, double x1, double y1, double b, Bulge *a)
{
	const double dx = x1 - x0, dy = y1 - y0, l = dxf_hypot(dx, dy);
	double t;
	if (fabs(b) < 1e-9 || !(l > 0) || fabs(b) > 1e6)
		return 0;
	t = (1 - b * b) / (4 * b);
	a->cx = (x0 + x1) / 2 - dy * t;
	a->cy = (y0 + y1) / 2 + dx * t;
	a->r = l * (1 + b * b) / (4 * fabs(b));
	a->a0 = atan2(y0 - a->cy, x0 - a->cx);
	a->a1 = a->a0 + 4 * atan(b);
	return 1;
}

static void bulged(DxfWalk *w, const DxfMat *m, double x0, double y0, double x1, double y1, double z, double b)
{
	Bulge a;
	if (bulge_of(x0, y0, x1, y1, b, &a))
	{
		const int n = pieces(w, m, a.r, a.a1 - a.a0);
		int i;
		for (i = 1; i < n; i++)
		{
			const double t = a.a0 + (a.a1 - a.a0) * i / n;
			dxf_add(w, m, a.cx + a.r * cos(t), a.cy + a.r * sin(t), z);
		}
	}
	dxf_add(w, m, x1, y1, z);
}

/* A spline: its points, weights and knots, each of 4 and 1 numbers. */
#define MOST_DEGREE 15

static void nurbs(DxfWalk *w, const DxfMat *m, const double *p, size_t n, const double *knots, int degree, int first)
{
	size_t s;
	int i, j, k;
	for (s = (size_t)degree; s < n; s++)
	{
		const double u0 = knots[s], u1 = knots[s + 1];
		double len = 0;
		int parts;
		if (!(u1 > u0) || w->steps < 0)
			continue;
		for (i = 1; i <= degree; i++)
		{
			const double *a = p + (s - (size_t)degree + (size_t)i) * 4, *b = a - 4;
			len += dxf_hypot(dxf_hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]);
		}
		len *= dxf_scale_of(m) * w->scale / degree;
		parts = w->scale > 0 ? (int)dxf_min(dxf_max(2.5 * sqrt(len), 3), 200) : 16;
		if (degree == 1)
			parts = 1;
		for (i = first; i <= parts; i++)
		{
			const double u = i == parts ? u1 : u0 + (u1 - u0) * i / parts;
			double q[MOST_DEGREE + 1][4];
			for (j = 0; j <= degree; j++)
			{
				const double *a = p + (s - (size_t)degree + (size_t)j) * 4;
				for (k = 0; k < 3; k++)
					q[j][k] = a[k] * a[3];
				q[j][3] = a[3];
			}
			for (k = 1; k <= degree; k++)
				for (j = degree; j >= k; j--)
				{
					const double lo = knots[s - (size_t)degree + (size_t)j], hi = knots[s + 1 + (size_t)j - (size_t)k];
					const double t = hi > lo ? (u - lo) / (hi - lo) : 0;
					int x;
					for (x = 0; x < 4; x++)
						q[j][x] = q[j - 1][x] * (1 - t) + q[j][x] * t;
				}
			if (fabs(q[degree][3]) > 1e-12)
				dxf_add(w, m, q[degree][0] / q[degree][3], q[degree][1] / q[degree][3], q[degree][2] / q[degree][3]);
		}
		first = 1;
	}
}

/* A curve through points, as smooth as a cubic spline with free ends (or these
 * directions at them). */
static void through(DxfWalk *w, const DxfMat *m, const double *p, size_t n, const double *t0, const double *t1, int first)
{
	double *h, *d, *c, *r;
	size_t i;
	int k;
	if (n < 2)
		return;
	if (!(h = malloc(n * 8 * sizeof(double))))
	{
		w->failed = 1;
		return;
	}
	d = h + n;                        /* the slopes, by 3 */
	c = d + 3 * n;
	r = c + n;
	for (i = 0; i + 1 < n; i++)
	{
		const double *a = p + i * 4, *b = a + 4;
		h[i] = sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) + (b[2] - a[2]) * (b[2] - a[2]));
		if (!(h[i] > 1e-12))
			h[i] = 1e-12;
	}
	for (k = 0; k < 3; k++)
	{
		/* the slopes solve a system of three diagonals */
		double diag = t0 ? 1 : 2, up = t0 ? 0 : 1, right = t0 ? t0[k] : 3 * (p[4 + k] - p[k]) / h[0];
		c[0] = up / diag;
		r[0] = right / diag;
		for (i = 1; i < n; i++)
		{
			double lo;
			if (i + 1 < n)
			{
				lo = h[i];
				diag = 2 * (h[i - 1] + h[i]);
				up = h[i - 1];
				right = 3 * (h[i] * (p[i * 4 + k] - p[i * 4 - 4 + k]) / h[i - 1] + h[i - 1] * (p[i * 4 + 4 + k] - p[i * 4 + k]) / h[i]);
			}
			else
			{
				lo = t1 ? 0 : 1;
				diag = t1 ? 1 : 2;
				up = 0;
				right = t1 ? t1[k] : 3 * (p[i * 4 + k] - p[i * 4 - 4 + k]) / h[i - 1];
			}
			diag -= lo * c[i - 1];
			c[i] = up / diag;
			r[i] = (right - lo * r[i - 1]) / diag;
		}
		for (i = n; i-- > 0;)
			d[i * 3 + k] = r[i] - (i + 1 < n ? c[i] * d[(i + 1) * 3 + k] : 0);
	}
	for (i = 0; i + 1 < n && w->steps >= 0; i++)
	{
		const double *a = p + i * 4, *b = a + 4;
		const int parts = w->scale > 0 ? (int)dxf_min(dxf_max(2.5 * sqrt(h[i] * dxf_scale_of(m) * w->scale), 3), 200) : 16;
		int j;
		for (j = first; j <= parts; j++)
		{
			const double t = (double)j / parts, t2 = t * t, t3 = t2 * t;
			double q[3];
			for (k = 0; k < 3; k++)
				q[k] = (2 * t3 - 3 * t2 + 1) * a[k] + (3 * t2 - 2 * t3) * b[k] + h[i] * ((t3 - 2 * t2 + t) * d[i * 3 + k] + (t3 - t2) * d[i * 3 + 3 + k]);
			dxf_add(w, m, q[0], q[1], q[2]);
		}
		first = 1;
	}
	free(h);
}

/* What a SPLINE and the edge of a HATCH have in common. */
typedef struct { double *p, *k; size_t np, nk, cp, ck; } Curve;

static int curve_point(DxfWalk *w, Curve *c, double x, double y, double z)
{
	if (!dxf_grow((void **)&c->p, &c->cp, c->np * 4, 4, sizeof(double)))
	{
		w->failed = 1;
		return 0;
	}
	c->p[c->np * 4] = x;
	c->p[c->np * 4 + 1] = y;
	c->p[c->np * 4 + 2] = z;
	c->p[c->np++ * 4 + 3] = 1;
	return 1;
}

static int curve_knot(DxfWalk *w, Curve *c, double u)
{
	if (!dxf_grow((void **)&c->k, &c->ck, c->nk, 1, sizeof(double)))
	{
		w->failed = 1;
		return 0;
	}
	c->k[c->nk++] = u;
	return 1;
}

static void curve_draw(DxfWalk *w, const DxfMat *m, Curve *c, int degree, int first)
{
	size_t i;
	if (c->np < 2)
		return;
	if (degree < 1)
		degree = 3;
	if (degree > MOST_DEGREE)
		degree = MOST_DEGREE;
	if ((size_t)degree >= c->np)
		degree = (int)c->np - 1;
	for (i = 1; i < c->nk && c->k[i] >= c->k[i - 1]; i++)
		;
	if (c->nk != c->np + (size_t)degree + 1 || i < c->nk)
	{
		c->nk = 0;
		for (i = 0; i < c->np + (size_t)degree + 1; i++)
			if (!curve_knot(w, c, i <= (size_t)degree ? 0 : i >= c->np ? (double)(c->np - (size_t)degree) : (double)(i - (size_t)degree)))
				return;
	}
	nurbs(w, m, c->p, c->np, c->k, degree, first);
}

/* ------------------------------------------------------------------------- */
/* Colours and layers                                                        */
/* ------------------------------------------------------------------------- */

static void from_rgb(long v, DxfColor *c)
{
	c->rgb[0] = (unsigned char)(v >> 16);
	c->rgb[1] = (unsigned char)(v >> 8);
	c->rgb[2] = (unsigned char)v;
	c->fore = 0;
}

void dxf_aci(int number, DxfColor *c)
{
	from_rgb((long)dxf_palette[number < 0 || number > 255 ? 7 : number], c);
	c->fore = number == 7 || number <= 0 || number > 255;
}

/* The colours in the data of a MULTILEADER. */
int dxf_raw_color(int raw, DxfColor *c)
{
	switch ((unsigned int)raw >> 24)
	{
	case 0xC2:
		from_rgb(raw & 0xFFFFFF, c);
		return 1;
	case 0xC3:
		dxf_aci(raw & 0xFF, c);
		return 1;
	default:
		return 0;
	}
}

static const DxfLayer *layer_of(const DxfWalk *w, long i) { return i < 0 ? NULL : &w->d->layers[i]; }

static long find_ltype(const Dxf *d, DxfStr name) { return dxf_find(d->ltypes, d->nltypes, sizeof(DxfLtype), name); }

/* How an entity is drawn; 0 if it is not. */
static int pen_of(const DxfWalk *w, const DxfFrame *f, const DxfEntity *e, DxfPen *pen, int insert)
{
	const Dxf *d = w->d;
	const DxfTag *t;
	const DxfStr name = dxf_gets(d, e, 8), ltype = dxf_gets(d, e, 6);
	const DxfLayer *l;
	const int color = dxf_geti(d, e, 62, 256);
	memset(pen, 0, sizeof(*pen));
	if (dxf_geti(d, e, 60, 0) & 1 || (!w->defpoints && dxf_is(name, "Defpoints")))
		return 0;
	/* what is on layer 0 in a block goes to the layer of its insertion */
	if (f->block && f->up && dxf_is(name, "0"))
		pen->layer = f->pen.layer;
	else
		pen->layer = dxf_find(d->layers, d->nlayers, sizeof(DxfLayer), name);
	l = layer_of(w, pen->layer);
	if (l && (l->frozen || (l->off && !insert)))
		return 0;
	if (f->hidden && f->pen.layer == pen->layer && !insert)
		return 0;

	pen->color.alpha = 255;
	if ((t = dxf_tag(d, e->a, e->b, 420)))
		from_rgb(dxf_int(t->v) & 0xFFFFFF, &pen->color);
	else if (color == 0)
		pen->color = f->pen.color;
	else if (color >= 256 || color < -255)
	{
		if (l && l->rgb >= 0)
			from_rgb(l->rgb, &pen->color);
		else
			dxf_aci(l ? l->color : 7, &pen->color);
	}
	else
		dxf_aci(abs(color), &pen->color);
	pen->color.alpha = 255;
	if ((t = dxf_tag(d, e->a, e->b, 440)))
	{
		const unsigned int v = (unsigned int)dxf_int(t->v);
		if (v >> 24 == 2)
			pen->color.alpha = (unsigned char)(v & 0xFF);
		else if (v >> 24 == 1)
			pen->color.alpha = f->pen.color.alpha;
	}

	if (!ltype.len || dxf_is(ltype, "BYLAYER"))
		pen->ltype = l ? find_ltype(d, l->ltype) : -1;
	else if (dxf_is(ltype, "BYBLOCK"))
		pen->ltype = f->pen.ltype;
	else
		pen->ltype = find_ltype(d, ltype);
	pen->ltscale = dxf_get(d, e, 48, 1);

	pen->weight = dxf_geti(d, e, 370, -1);
	if (pen->weight == -1)
		pen->weight = l ? l->weight : -3;
	else if (pen->weight == -2)
		pen->weight = f->pen.weight;
	if (pen->weight < 0)
		pen->weight = 25;
	return 1;
}

/* ------------------------------------------------------------------------- */
/* Lines                                                                     */
/* ------------------------------------------------------------------------- */

typedef DxfVertex Vertex;
typedef struct { Vertex *v; size_t n, cap; } Line;

static int line_add(DxfWalk *w, Line *l, Vertex v)
{
	if (!dxf_grow((void **)&l->v, &l->cap, l->n, 1, sizeof(Vertex)))
	{
		w->failed = 1;
		return 0;
	}
	l->v[l->n++] = v;
	return 1;
}

/* One with a width is a surface: a quadrilateral for each of its pieces, cut
 * where it meets the next one. */
static void wide_line(DxfWalk *w, const DxfMat *m, const Line *in, int closed, double z, const DxfPen *pen)
{
	Line l = {0};
	size_t i, n = in->n;
	for (i = 0; i + (closed ? 0 : 1) < n; i++)
	{
		const Vertex *a = &in->v[i], *b = &in->v[(i + 1) % n];
		Vertex v = *a;
		Bulge arc;
		if (bulge_of(a->x, a->y, b->x, b->y, a->bulge, &arc))
		{
			const int k = pieces(w, m, arc.r + dxf_max(a->w0, a->w1) / 2, arc.a1 - arc.a0);
			int j;
			for (j = 0; j < k; j++)
			{
				const double t = arc.a0 + (arc.a1 - arc.a0) * j / k;
				v.x = j ? arc.cx + arc.r * cos(t) : a->x;
				v.y = j ? arc.cy + arc.r * sin(t) : a->y;
				v.w0 = a->w0 + (a->w1 - a->w0) * j / k;
				v.w1 = a->w0 + (a->w1 - a->w0) * (j + 1) / k;
				if (!line_add(w, &l, v))
					goto end;
			}
		}
		else if ((a->x != b->x || a->y != b->y) && !line_add(w, &l, v))
			goto end;
	}
	if (!closed && n && !line_add(w, &l, in->v[n - 1]))
		goto end;
	n = l.n;
	for (i = 0; i + (closed ? 0 : 1) < n && n > 1; i++)
	{
		const Vertex *a = &l.v[i], *b = &l.v[(i + 1) % n];
		const Vertex *before = i ? a - 1 : closed ? &l.v[n - 1] : NULL, *after = i + 2 < n ? b + 1 : closed ? &l.v[(i + 2) % n] : NULL;
		const double len = dxf_hypot(b->x - a->x, b->y - a->y);
		double dx, dy, s[2] = {0, 0}, room[2] = {1e12, 1e12};
		int k;
		if (!(len > 0))
			continue;
		dx = (b->x - a->x) / len;
		dy = (b->y - a->y) / len;
		/* how far along the edge the cut moves, for a distance of 1 aside */
		for (k = 0; k < 2; k++)
		{
			const Vertex *p = k ? b : before, *q = k ? after : a;
			double ex, ey, el, c;
			if (!p || !q || !((el = dxf_hypot(q->x - p->x, q->y - p->y)) > 0))
				continue;
			ex = (q->x - p->x) / el;
			ey = (q->y - p->y) / el;
			c = dx * ex + dy * ey;
			if (c > -0.8)
				s[k] = (dy * ex - dx * ey) / (1 + c);
			/* (not further than the edge is long, but along an arc) */
			if (c < 0.9)
				room[k] = len / (fabs(k ? a->w1 : a->w0) + 1e-12);
		}
		dxf_begin(w, 1);
		{
			const double h0 = a->w0 / 2, h1 = a->w1 / 2;
			const double m0 = dxf_max(dxf_min(s[0], room[0]), -room[0]), m1 = dxf_max(dxf_min(s[1], room[1]), -room[1]);
			dxf_add(w, m, a->x - dy * h0 + dx * m0 * h0, a->y + dx * h0 + dy * m0 * h0, z);
			dxf_add(w, m, b->x - dy * h1 + dx * m1 * h1, b->y + dx * h1 + dy * m1 * h1, z);
			dxf_add(w, m, b->x + dy * h1 - dx * m1 * h1, b->y - dx * h1 - dy * m1 * h1, z);
			dxf_add(w, m, a->x + dy * h0 - dx * m0 * h0, a->y - dx * h0 - dy * m0 * h0, z);
		}
	}
	dxf_fill(w, &pen->color, DXF_UNION);
end:
	free(l.v);
}

static void flat_line(DxfWalk *w, const DxfMat *m, const Line *l, int closed, double z, const DxfPen *pen)
{
	double most = 0;
	size_t i;
	for (i = 0; i < l->n; i++)
		most = dxf_max(most, dxf_max(fabs(l->v[i].w0), fabs(l->v[i].w1)));
	if (most > 0)
		wide_line(w, m, l, closed, z, pen);
	/* thinner than a line, a surface would vanish */
	if (most > 0 && (w->scale <= 0 || most * dxf_scale_of(m) * w->scale > 1))
		return;
	dxf_begin(w, closed);
	for (i = 0; i < l->n; i++)
		if (!i)
			dxf_add(w, m, l->v[0].x, l->v[0].y, z);
		else
			bulged(w, m, l->v[i - 1].x, l->v[i - 1].y, l->v[i].x, l->v[i].y, z, l->v[i - 1].bulge);
	if (closed && l->n > 1)
		bulged(w, m, l->v[l->n - 1].x, l->v[l->n - 1].y, l->v[0].x, l->v[0].y, z, l->v[l->n - 1].bulge);
	dxf_stroke(w, pen);
}

void dxf_polyline(DxfWalk *w, const DxfMat *m, const DxfVertex *v, size_t n, int closed, double z, const DxfPen *pen)
{
	const Line l = {(Vertex *)v, n, n};
	flat_line(w, m, &l, closed, z, pen);
}

static void lwpolyline(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const double width = dxf_get(d, e, 43, 0), z = dxf_get(d, e, 38, 0);
	const DxfMat o = dxf_ocs(d, e), at = dxf_mul(m, &o);
	Line l = {0};
	size_t i;
	for (i = e->a; i < e->b; i++)
	{
		const double v = dxf_num(d->t[i].v);
		if (d->t[i].code == 10)
		{
			const Vertex p = {v, 0, width, width, 0};
			if (!line_add(w, &l, p))
				break;
		}
		if (!l.n)
			continue;
		switch (d->t[i].code)
		{
		case 20: l.v[l.n - 1].y = v; break;
		case 40: l.v[l.n - 1].w0 = v; break;
		case 41: l.v[l.n - 1].w1 = v; break;
		case 42: l.v[l.n - 1].bulge = v; break;
		}
	}
	flat_line(w, &at, &l, dxf_geti(d, e, 70, 0) & 1, z, pen);
	free(l.v);
}

/* The tags of the parts that follow an entity. */
static int next_part(const Dxf *d, const DxfEntity *e, DxfEntity *part, const char *type)
{
	size_t i = part->c ? part->c : e->c;
	while (i < e->end)
	{
		size_t k;
		part->a = i;
		for (i++; i < e->end && d->t[i].code; i++)
			;
		part->c = part->end = i;
		for (k = part->a + 1; k < part->c && d->t[k].code < 1000; k++)
			;
		part->b = k;
		if (dxf_is(d->t[part->a].v, type))
			return 1;
	}
	return 0;
}

static void polyline(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const int flags = dxf_geti(d, e, 70, 0);
	DxfEntity v = {0};
	if (flags & (8 | 16 | 64))
	{
		double *p = NULL;
		size_t n = 0, cap = 0, i, j;
		if (flags & 64)
		{
			/* faces, by the numbers of their corners; those of an edge that does
			 * not show are negative */
			while (next_part(d, e, &v, "VERTEX"))
			{
				const int f = dxf_geti(d, &v, 70, 0);
				int c[4], k;
				if (f & 64)
				{
					if (!dxf_grow((void **)&p, &cap, n * 3, 3, sizeof(double)))
					{
						w->failed = 1;
						break;
					}
					dxf_point(d, &v, 10, p + 3 * n++);
					continue;
				}
				for (k = 0; k < 4; k++)
					c[k] = dxf_geti(d, &v, 71 + k, 0);
				for (k = 0; k < 4 && c[k]; k++)
				{
					const int to = k < 3 && c[k + 1] ? c[k + 1] : c[0];
					const size_t a = (size_t)llabs((long long)c[k]) - 1, b = (size_t)llabs((long long)to) - 1;
					if (c[k] < 0 || a >= n || b >= n)
						continue;
					dxf_begin(w, 0);
					dxf_add(w, m, p[a * 3], p[a * 3 + 1], p[a * 3 + 2]);
					dxf_add(w, m, p[b * 3], p[b * 3 + 1], p[b * 3 + 2]);
				}
			}
		}
		else
		{
			const int smooth = dxf_geti(d, e, 75, 0) || flags & 4;
			while (next_part(d, e, &v, "VERTEX"))
			{
				/* (the frame of a smoothed line is there with it) */
				if (smooth && dxf_geti(d, &v, 70, 0) & 16)
					continue;
				if (!dxf_grow((void **)&p, &cap, n * 3, 3, sizeof(double)))
				{
					w->failed = 1;
					break;
				}
				dxf_point(d, &v, 10, p + 3 * n++);
			}
			if (flags & 16)
			{
				const int s = smooth && dxf_geti(d, e, 73, 0) > 0;
				const size_t rows = (size_t)dxf_geti(d, e, s ? 73 : 71, 0), cols = (size_t)dxf_geti(d, e, s ? 74 : 72, 0);
				if (rows && cols && rows <= n && cols <= n / rows)
				{
					for (i = 0; i < rows; i++)
					{
						dxf_begin(w, flags >> 5 & 1);
						for (j = 0; j < cols; j++)
							dxf_add(w, m, p[(i * cols + j) * 3], p[(i * cols + j) * 3 + 1], p[(i * cols + j) * 3 + 2]);
					}
					for (j = 0; j < cols; j++)
					{
						dxf_begin(w, flags & 1);
						for (i = 0; i < rows; i++)
							dxf_add(w, m, p[(i * cols + j) * 3], p[(i * cols + j) * 3 + 1], p[(i * cols + j) * 3 + 2]);
					}
				}
			}
			else
			{
				dxf_begin(w, flags & 1);
				for (i = 0; i < n; i++)
					dxf_add(w, m, p[i * 3], p[i * 3 + 1], p[i * 3 + 2]);
			}
		}
		dxf_stroke(w, pen);
		free(p);
	}
	else
	{
		const DxfMat o = dxf_ocs(d, e), at = dxf_mul(m, &o);
		const double w0 = dxf_get(d, e, 40, 0), w1 = dxf_get(d, e, 41, 0);
		double z[3];
		Line l = {0};
		dxf_point(d, e, 10, z);
		while (next_part(d, e, &v, "VERTEX"))
		{
			double p[3];
			Vertex q;
			if (dxf_geti(d, &v, 70, 0) & 16)
				continue;
			dxf_point(d, &v, 10, p);
			q.x = p[0];
			q.y = p[1];
			q.w0 = dxf_get(d, &v, 40, w0);
			q.w1 = dxf_get(d, &v, 41, w1);
			q.bulge = dxf_get(d, &v, 42, 0);
			if (!line_add(w, &l, q))
				break;
		}
		flat_line(w, &at, &l, flags & 1, z[2], pen);
		free(l.v);
	}
}

static void spline(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	Curve c = {0}, fit = {0};
	size_t i, weights = 0;
	double t0[3], t1[3];
	const int has0 = dxf_point(d, e, 12, t0) && unit(t0), has1 = dxf_point(d, e, 13, t1) && unit(t1);
	for (i = e->a; i < e->b; i++)
	{
		const DxfTag *t = &d->t[i];
		const double y = i + 1 < e->b && t[1].code == t->code + 10 ? dxf_num(t[1].v) : 0;
		const double z = i + 2 < e->b && t[2].code == t->code + 20 ? dxf_num(t[2].v) : 0;
		if (t->code == 10)
			curve_point(w, &c, dxf_num(t->v), y, z);
		else if (t->code == 11)
			curve_point(w, &fit, dxf_num(t->v), y, z);
		else if (t->code == 40)
			curve_knot(w, &c, dxf_num(t->v));
	}
	for (i = e->a; i < e->b; i++)
		if (d->t[i].code == 41 && weights < c.np)
			c.p[weights++ * 4 + 3] = dxf_num(d->t[i].v);
	dxf_begin(w, 0);
	if (c.np >= 2)
		curve_draw(w, m, &c, dxf_geti(d, e, 71, 3), 0);
	else
		through(w, m, fit.p, fit.np, has0 ? t0 : NULL, has1 ? t1 : NULL, 0);
	dxf_stroke(w, pen);
	free(c.p);
	free(c.k);
	free(fit.p);
}

static void ellipse(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	double c[3], u[3], n[3], v[3], a0 = dxf_get(d, e, 41, 0), a1 = dxf_get(d, e, 42, 2 * PI);
	const double ratio = dxf_get(d, e, 40, 1);
	int k;
	dxf_point(d, e, 10, c);
	dxf_point(d, e, 11, u);
	if (!dxf_point(d, e, 210, n) || !unit(n))
	{
		n[0] = n[1] = 0;
		n[2] = 1;
	}
	cross(n, u, v);
	for (k = 0; k < 3; k++)
		v[k] *= ratio;
	a1 -= a0;
	a1 = dxf_mod(a1, 2 * PI);
	if (a1 <= 1e-9)
		a1 += 2 * PI;
	dxf_begin(w, 0);
	arc(w, m, c, u, v, a0, a0 + a1, 0);
	dxf_stroke(w, pen);
}

static void round_one(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen, int whole)
{
	const Dxf *d = w->d;
	const DxfMat o = dxf_ocs(d, e), at = dxf_mul(m, &o);
	double c[3], a0 = 0, a1 = 360;
	dxf_point(d, e, 10, c);
	if (!whole)
	{
		a0 = dxf_get(d, e, 50, 0);
		a1 = dxf_mod(dxf_get(d, e, 51, 360) - a0, 360);
		if (a1 <= 1e-9)
			a1 += 360;
	}
	dxf_begin(w, 0);
	circle(w, &at, c[0], c[1], c[2], dxf_get(d, e, 40, 0), a0 * RAD, (a0 + a1) * RAD, 0);
	dxf_stroke(w, pen);
}

/* Four corners; those of a SOLID go left to right, twice. */
static void corners(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen, int solid)
{
	static const int order[2][4] = {{10, 11, 12, 13}, {10, 11, 13, 12}};
	const Dxf *d = w->d;
	const DxfMat o = dxf_ocs(d, e), at = solid ? dxf_mul(m, &o) : *m;
	double p[4][3];
	const int four = dxf_point(d, e, 13, p[3]), hidden = solid ? 0 : dxf_geti(d, e, 70, 0);
	int k, n = 4;
	for (k = 0; k < 4; k++)
		if (k < 3 || four)
			dxf_point(d, e, order[solid][k], p[k]);
	if (!four)
	{
		n = 3;
		if (solid)
			dxf_point(d, e, 12, p[2]);
	}
	if (solid)
	{
		dxf_begin(w, 1);
		for (k = 0; k < n; k++)
			dxf_add(w, &at, p[k][0], p[k][1], p[k][2]);
		dxf_fill(w, &pen->color, DXF_EVEN_ODD);
		return;
	}
	for (k = 0; k < n; k++)
	{
		const double *a = p[k], *b = p[(k + 1) % n];
		if (hidden >> k & 1 || (a[0] == b[0] && a[1] == b[1] && a[2] == b[2]))
			continue;
		dxf_begin(w, 0);
		dxf_add(w, &at, a[0], a[1], a[2]);
		dxf_add(w, &at, b[0], b[1], b[2]);
	}
	dxf_stroke(w, pen);
}

static void point(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const int mode = d->pdmode & 7;
	DxfMat at;
	double p[3], r;
	dxf_point(d, e, 10, p);
	at = dxf_move(p[0], p[1], p[2]);
	at = dxf_mul(m, &at);
	/* a size of 0 or less is a part of the height of the screen */
	if (w->scale > 0)
	{
		DxfBox v;
		dxf_view(w, &v);
		r = (d->pdsize > 0 ? d->pdsize : (v.y1 - v.y0) * (d->pdsize < 0 ? dxf_min(-d->pdsize, 100) / 100 : 0.05)) / 2;
	}
	else
		r = d->pdsize > 0 ? d->pdsize / 2 : 0;
	if (mode == 0)
	{
		dxf_begin(w, 0);
		dxf_add(w, &at, 0, 0, 0);
		dxf_stroke(w, pen);
	}
	else if (mode == 2 || mode == 3)
	{
		const double x = mode == 2 ? 2 * r : r, y = mode == 2 ? 0 : r;
		dxf_begin(w, 0);
		dxf_add(w, &at, -x, -y, 0);
		dxf_add(w, &at, x, y, 0);
		dxf_begin(w, 0);
		dxf_add(w, &at, -y, x, 0);
		dxf_add(w, &at, y, -x, 0);
	}
	else if (mode == 4)
	{
		dxf_begin(w, 0);
		dxf_add(w, &at, 0, 0, 0);
		dxf_add(w, &at, 0, r, 0);
	}
	if (d->pdmode & 32)
	{
		dxf_begin(w, 0);
		circle(w, &at, 0, 0, 0, r, 0, 2 * PI, 0);
	}
	if (d->pdmode & 64)
	{
		dxf_begin(w, 1);
		dxf_add(w, &at, -r, -r, 0);
		dxf_add(w, &at, r, -r, 0);
		dxf_add(w, &at, r, r, 0);
		dxf_add(w, &at, -r, r, 0);
	}
	dxf_stroke(w, pen);
}

/* The part in the picture of a line without end. */
static void endless(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen, int both)
{
	double p[3], v[3], a[2], b[2], t0, t1, l;
	DxfBox box;
	int k;
	dxf_point(w->d, e, 10, p);
	dxf_point(w->d, e, 11, v);
	for (k = 0; k < 2; k++)
	{
		a[k] = m->m[k][0] * p[0] + m->m[k][1] * p[1] + m->m[k][2] * p[2] + m->m[k][3];
		b[k] = m->m[k][0] * v[0] + m->m[k][1] * v[1] + m->m[k][2] * v[2];
	}
	if (w->scale <= 0)
	{
		if (a[0] < w->far_box.x0) w->far_box.x0 = a[0];
		if (a[0] > w->far_box.x1) w->far_box.x1 = a[0];
		if (a[1] < w->far_box.y0) w->far_box.y0 = a[1];
		if (a[1] > w->far_box.y1) w->far_box.y1 = a[1];
		return;
	}
	if (!((l = dxf_hypot(b[0], b[1])) > 1e-12))
		return;
	dxf_view(w, &box);
	t1 = dxf_hypot(box.x1 - box.x0, box.y1 - box.y0) + dxf_hypot(a[0] - box.x0, a[1] - box.y0);
	t0 = both ? -t1 : 0;
	for (k = 0; k < 2; k++)
	{
		const double u = b[k] / l, lo = (k ? box.y0 : box.x0) - a[k], hi = (k ? box.y1 : box.x1) - a[k];
		if (fabs(u) < 1e-12)
		{
			if (lo > 0 || hi < 0)
				return;
			continue;
		}
		t0 = dxf_max(t0, dxf_min(lo / u, hi / u));
		t1 = dxf_min(t1, dxf_max(lo / u, hi / u));
	}
	if (t0 >= t1)
		return;
	{
		const DxfMat same = dxf_move(0, 0, 0);
		dxf_begin(w, 0);
		dxf_add(w, &same, a[0] + b[0] / l * t0, a[1] + b[1] / l * t0, 0);
		dxf_add(w, &same, a[0] + b[0] / l * t1, a[1] + b[1] / l * t1, 0);
		dxf_stroke(w, pen);
	}
}

/* ------------------------------------------------------------------------- */
/* Hatches                                                                   */
/* ------------------------------------------------------------------------- */

typedef struct { const Dxf *d; size_t i, end; } Reader;

/* The value of the next tag, if it has this code. */
static double next_num(Reader *r, int code, double other)
{
	return r->i < r->end && r->d->t[r->i].code == code ? dxf_num(r->d->t[r->i++].v) : other;
}
static int next_int(Reader *r, int code, int other)
{
	return r->i < r->end && r->d->t[r->i].code == code ? dxf_int(r->d->t[r->i++].v) : other;
}
static int peek(const Reader *r) { return r->i < r->end ? r->d->t[r->i].code : -1; }

/* Moves to the next tag with this code, unless one of the stop codes is met. */
static int seek(Reader *r, int code)
{
	while (r->i < r->end && r->d->t[r->i].code != code)
		r->i++;
	return r->i < r->end;
}

/* Turns the last part of the path round if its end, not its start, goes on from
 * where the one before it ended, and joins them. Returns 0 if neither does. */
static void join(DxfWalk *w, size_t start)
{
	const size_t s = w->starts[w->ns - 1];
	DxfPt from, a, b;
	double near, tol;
	size_t i, j;
	if (w->failed || w->ns < 2 || w->starts[w->ns - 2] < start || s == w->np || w->starts[w->ns - 2] == s)
		return;
	from = w->p[s - 1];
	a = w->p[s];
	b = w->p[w->np - 1];
	if (dxf_hypot(b.x - from.x, b.y - from.y) < dxf_hypot(a.x - from.x, a.y - from.y))
	{
		for (i = s, j = w->np - 1; i < j; i++, j--)
		{
			const DxfPt t = w->p[i];
			w->p[i] = w->p[j];
			w->p[j] = t;
		}
		a = b;
	}
	near = dxf_hypot(a.x - from.x, a.y - from.y);
	/* the first part may be the one that is the wrong way round */
	if (near > 0)
	{
		const size_t f = w->starts[w->ns - 2];
		const DxfPt first = w->p[f], e = w->p[w->np - 1];
		const double other = dxf_min(dxf_hypot(a.x - first.x, a.y - first.y), dxf_hypot(e.x - first.x, e.y - first.y));
		if (w->ns >= 2 && other < near && !w->closed[w->ns - 2])
		{
			for (i = f, j = s - 1; i < j; i++, j--)
			{
				const DxfPt t = w->p[i];
				w->p[i] = w->p[j];
				w->p[j] = t;
			}
			if (dxf_hypot(e.x - first.x, e.y - first.y) < dxf_hypot(a.x - first.x, a.y - first.y))
				for (i = s, j = w->np - 1; i < j; i++, j--)
				{
					const DxfPt t = w->p[i];
					w->p[i] = w->p[j];
					w->p[j] = t;
				}
			near = other;
		}
	}
	tol = 1e-6 * (1 + fabs(from.x) + fabs(from.y)) + 0.05 * dxf_hypot(b.x - w->p[s].x, b.y - w->p[s].y);
	if (near <= tol)
	{
		w->ns--;
		/* (more than one edge in it: it is not turned round again) */
		w->closed[w->ns - 1] = 1;
	}
}

/* The outlines, as parts of the path; flags has one for each. */
static void hatch_paths(DxfWalk *w, const DxfMat *m, Reader *r, double z, int style)
{
	int n = next_int(r, 91, 0);
	for (; n > 0 && seek(r, 92) && w->steps >= 0 && !w->failed; n--)
	{
		const int flags = next_int(r, 92, 0);
		const size_t np = w->np, ns = w->ns;
		if (flags & 2)
		{
			double x0 = 0, y0 = 0, x1 = 0, y1 = 0, b = 0, b0 = 0;
			int k, count;
			/* (an MPOLYGON has these two the other way round) */
			for (k = 0; k < 2 && (peek(r) == 72 || peek(r) == 73); k++)
				next_num(r, peek(r), 0);
			count = next_int(r, 93, 0);
			dxf_begin(w, 1);
			for (k = 0; k < count && peek(r) == 10; k++)
			{
				const double x = next_num(r, 10, 0), y = next_num(r, 20, 0), turn = next_num(r, 42, 0);
				if (!k)
				{
					dxf_add(w, m, x, y, z);
					x0 = x;
					y0 = y;
					b0 = turn;
				}
				else
					bulged(w, m, x1, y1, x, y, z, b);
				x1 = x;
				y1 = y;
				b = turn;
			}
			(void)b0;
			if (k > 1 && (x1 != x0 || y1 != y0))
				bulged(w, m, x1, y1, x0, y0, z, b);
		}
		else
		{
			int k, count = next_int(r, 93, 0);
			for (k = 0; k < count && peek(r) == 72; k++)
			{
				const int type = next_int(r, 72, 0);
				dxf_begin(w, 0);
				if (type == 1)
				{
					double x = next_num(r, 10, 0), y = next_num(r, 20, 0);
					dxf_add(w, m, x, y, z);
					x = next_num(r, 11, 0);
					y = next_num(r, 21, 0);
					dxf_add(w, m, x, y, z);
				}
				else if (type == 2 || type == 3)
				{
					double c[3] = {0, 0, z}, u[3] = {0, 0, 0}, v[3] = {0, 0, 0}, a0, a1, s;
					double ratio;
					c[0] = next_num(r, 10, 0);
					c[1] = next_num(r, 20, 0);
					if (type == 3)
					{
						u[0] = next_num(r, 11, 0);
						u[1] = next_num(r, 21, 0);
						ratio = next_num(r, 40, 1);
					}
					else
					{
						u[0] = next_num(r, 40, 0);
						ratio = 1;
					}
					v[0] = -u[1] * ratio;
					v[1] = u[0] * ratio;
					a0 = next_num(r, 50, 0);
					a1 = next_num(r, 51, 360);
					s = next_num(r, 73, 1) != 0 ? RAD : -RAD;
					a1 = a1 - a0 > 0 ? dxf_min(a1 - a0, 360) : dxf_mod(a1 - a0, 360) + 360;
					a0 *= s;
					a1 = a0 + a1 * s;
					if (type == 3 && ratio != 0)
					{
						/* angles, not the parameters of the ellipse */
						const double t0 = floor(a0 / (2 * PI) + 0.5) * 2 * PI, t1 = floor(a1 / (2 * PI) + 0.5) * 2 * PI;
						a0 = t0 + atan2(sin(a0 - t0) / ratio, cos(a0 - t0));
						a1 = t1 + atan2(sin(a1 - t1) / ratio, cos(a1 - t1));
					}
					arc(w, m, c, u, v, a0, a1, 0);
				}
				else if (type == 4)
				{
					Curve c = {0}, fit = {0};
					const int degree = next_int(r, 94, 3);
					int j, nk, nc;
					double t0[3] = {0, 0, 0}, t1[3] = {0, 0, 0};
					next_num(r, 73, 0);
					next_num(r, 74, 0);
					nk = next_int(r, 95, 0);
					nc = next_int(r, 96, 0);
					for (j = 0; j < nk && peek(r) == 40; j++)
						curve_knot(w, &c, next_num(r, 40, 0));
					for (j = 0; j < nc && peek(r) == 10; j++)
					{
						const double x = next_num(r, 10, 0), y = next_num(r, 20, 0);
						if (curve_point(w, &c, x, y, z))
							c.p[c.np * 4 - 1] = next_num(r, 42, 1);
					}
					/* (97 is also the number of the sources, after the last edge) */
					if (peek(r) == 97 && r->i + 1 < r->end && r->d->t[r->i + 1].code == 11)
					{
						for (nc = next_int(r, 97, 0), j = 0; j < nc && peek(r) == 11; j++)
						{
							const double x = next_num(r, 11, 0), y = next_num(r, 21, 0);
							curve_point(w, &fit, x, y, z);
						}
						t0[0] = next_num(r, 12, 0);
						t0[1] = next_num(r, 22, 0);
						t1[0] = next_num(r, 13, 0);
						t1[1] = next_num(r, 23, 0);
					}
					else if (peek(r) == 97 && dxf_int(r->d->t[r->i].v) == 0 && r->i + 1 < r->end && r->d->t[r->i + 1].code != 330 && k + 1 < count)
						r->i++;
					if (c.np >= 2)
						curve_draw(w, m, &c, degree, 0);
					else
						through(w, m, fit.p, fit.np, unit(t0) ? t0 : NULL, unit(t1) ? t1 : NULL, 0);
					free(c.p);
					free(c.k);
					free(fit.p);
				}
				if (w->ns && w->starts[w->ns - 1] == w->np)
					w->ns--;
				else
					join(w, np);
			}
		}
		/* only the outside, or no hole at all */
		if (((style == 2 && !(flags & 1)) || (style == 1 && !(flags & (1 | 16)))) && flags && np)
		{
			w->np = np;
			w->ns = ns;
		}
	}
}

typedef struct { double line, at; } Hit;

static int by_hit(const void *a, const void *b)
{
	const Hit *x = a, *y = b;
	return x->line < y->line ? -1 : x->line > y->line ? 1 : x->at < y->at ? -1 : x->at > y->at;
}

/* One family of parallel lines, cut to the outlines (points of the plane). */
static void hatch_lines(DxfWalk *w, const DxfPt *p, const size_t *starts, size_t ns, size_t np, const DxfPen *pen,
                        double angle, double bx, double by, double ox, double oy, const double *dash, int ndash)
{
	const double c = cos(angle), s = sin(angle), step = oy * c - ox * s, shift = ox * c + oy * s;
	const double u0 = bx * c + by * s, v0 = by * c - bx * s;
	const DxfMat same = dxf_move(0, 0, 0);
	double total = 0;
	Hit *h = NULL;
	size_t n = 0, cap = 0, i, k;
	DxfPen thin = *pen;
	int j;
	thin.ltype = -1;
	for (j = 0; j < ndash; j++)
		total += fabs(dash[j]);
	/* closer than the pixels: a tint */
	if (!(fabs(step) * w->scale > 1.6) || total * w->scale < 2)
	{
		if (fabs(step) * w->scale > 1.6)
			total = 0;
		else
		{
			const size_t keep = w->np;
			for (k = 0; k < ns; k++)
			{
				const size_t end = k + 1 < ns ? starts[k + 1] : np;
				dxf_begin(w, 1);
				for (i = starts[k]; i < end; i++)
					dxf_add(w, &same, p[i].x, p[i].y, 0);
			}
			thin.color.alpha = (unsigned char)(thin.color.alpha * 0.45);
			if (w->np > keep)
				dxf_fill(w, &thin.color, DXF_EVEN_ODD);
			return;
		}
	}
	for (k = 0; k < ns; k++)
	{
		const size_t end = k + 1 < ns ? starts[k + 1] : np;
		for (i = starts[k]; i < end; i++)
		{
			const DxfPt a = p[i], b = p[i + 1 < end ? i + 1 : starts[k]];
			const double ua = a.x * c + a.y * s, va = (a.y * c - a.x * s - v0) / step, ub = b.x * c + b.y * s, vb = (b.y * c - b.x * s - v0) / step;
			const double lo = dxf_min(va, vb), hi = dxf_max(va, vb);
			double y;
			/* (a corner belongs to one of its two edges) */
			for (y = floor(lo) + 1; y <= hi && w->steps >= 0; y++)
			{
				if (!dxf_grow((void **)&h, &cap, n, 1, sizeof(*h)))
				{
					w->failed = 1;
					goto end;
				}
				h[n].line = y;
				h[n++].at = ua + (ub - ua) * (y - va) / (vb - va);
				w->steps -= 0.05;
			}
		}
	}
	if (n)
		qsort(h, n, sizeof(*h), by_hit);
	for (i = 0; i + 1 < n && w->steps >= 0; i++)
	{
		const double y = h[i].line, v = v0 + y * step, from = h[i].at, to = h[i + 1].at;
		if (h[i + 1].line != y)
			continue;
		i++;
		if (!(total > 0))
		{
			dxf_begin(w, 0);
			dxf_add(w, &same, from * c - v * s, from * s + v * c, 0);
			dxf_add(w, &same, to * c - v * s, to * s + v * c, 0);
			continue;
		}
		{
			const double origin = u0 + y * shift;
			double at = origin + floor((from - origin) / total) * total;
			for (j = 0; at < to; j = (j + 1) % ndash)
			{
				const double l = fabs(dash[j]), a = dxf_max(at, from), b = dxf_min(at + l, to);
				if (dash[j] >= 0 && b >= a)
				{
					dxf_begin(w, 0);
					dxf_add(w, &same, a * c - v * s, a * s + v * c, 0);
					dxf_add(w, &same, b * c - v * s, b * s + v * c, 0);
				}
				at += l;
				w->steps -= 0.05;
				if (w->steps < 0)
					break;
			}
		}
	}
	dxf_stroke(w, &thin);
end:
	free(h);
}

static void hatch(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const DxfMat o = dxf_ocs(d, e), at = dxf_mul(m, &o);
	Reader r = {d, e->a, e->b};
	double z[3];
	DxfPen p = *pen;
	/* (a surface that has an outline, and a colour of its own inside) */
	const int polygon = dxf_is(d->t[e->a].v, "MPOLYGON");
	int solid = dxf_geti(d, e, polygon ? 71 : 70, 0) & 1, n;
	DxfPt *path;
	size_t *starts, np, ns;
	dxf_point(d, e, 10, z);
	if (!seek(&r, 91))
		return;
	if (polygon)
	{
		Reader again = r;
		const DxfTag *t = dxf_tag(d, e->a, e->b, 63);
		if (solid && t && dxf_int(t->v) > 0 && dxf_int(t->v) < 256)
		{
			dxf_aci(dxf_int(t->v), &p.color);
			p.color.alpha = pen->color.alpha;
		}
		hatch_paths(w, &at, &again, z[2], 0);
		if (solid)
		{
			dxf_fill(w, &p.color, DXF_EVEN_ODD);
			hatch_paths(w, &at, &r, z[2], 0);
			dxf_stroke(w, pen);
			return;
		}
		dxf_stroke(w, pen);
	}
	hatch_paths(w, &at, &r, z[2], dxf_geti(d, e, 75, 0));
	if (dxf_geti(d, e, 450, 0) == 1)
	{
		/* a gradient: the middle of its colours */
		int c[3] = {0, 0, 0}, k = 0;
		size_t i;
		for (i = e->a; i < e->b; i++)
			if (d->t[i].code == 421)
			{
				const int v = dxf_int(d->t[i].v);
				c[0] += v >> 16 & 255;
				c[1] += v >> 8 & 255;
				c[2] += v & 255;
				k++;
			}
		if (k)
		{
			p.color.rgb[0] = (unsigned char)(c[0] / k);
			p.color.rgb[1] = (unsigned char)(c[1] / k);
			p.color.rgb[2] = (unsigned char)(c[2] / k);
			p.color.fore = 0;
		}
		solid = 1;
	}
	if (solid || w->scale <= 0)
	{
		dxf_fill(w, &p.color, DXF_EVEN_ODD);
		return;
	}
	np = w->np;
	ns = w->ns;
	if (!np || w->failed)
		return;
	path = malloc(np * sizeof(*path));
	starts = malloc(ns * sizeof(*starts));
	if (path && starts)
	{
		/* the lines are drawn in the plane of the picture */
		const double *mx = at.m[0], *my = at.m[1];
		memcpy(path, w->p, np * sizeof(*path));
		memcpy(starts, w->starts, ns * sizeof(*starts));
		w->np = w->ns = 0;
		if (seek(&r, 78))
			for (n = next_int(&r, 78, 0); n > 0 && peek(&r) == 53 && w->steps >= 0; n--)
			{
				const double a = next_num(&r, 53, 0) * RAD, bx = next_num(&r, 43, 0), by = next_num(&r, 44, 0);
				const double ox = next_num(&r, 45, 0), oy = next_num(&r, 46, 0);
				double dash[32], ux, uy, l;
				int k, nd = next_int(&r, 79, 0), kept = 0;
				/* what the block it is in does to a direction */
				ux = mx[0] * cos(a) + mx[1] * sin(a);
				uy = my[0] * cos(a) + my[1] * sin(a);
				l = dxf_hypot(ux, uy);
				for (k = 0; k < nd && peek(&r) == 49; k++)
				{
					const double v = next_num(&r, 49, 0) * l;
					if (kept < 32)
						dash[kept++] = v;
				}
				if (l > 0)
					hatch_lines(w, path, starts, ns, np, &p, atan2(uy, ux), mx[0] * bx + mx[1] * by + mx[2] * z[2] + mx[3],
					            my[0] * bx + my[1] * by + my[2] * z[2] + my[3], mx[0] * ox + mx[1] * oy, my[0] * ox + my[1] * oy, dash, kept);
			}
	}
	else
		w->failed = 1;
	w->np = w->ns = 0;
	free(path);
	free(starts);
}

/* ------------------------------------------------------------------------- */
/* Pictures and leaders                                                      */
/* ------------------------------------------------------------------------- */

/* A WIPEOUT hides what is under it; an IMAGE is in a file of its own, and only
 * its frame is drawn. */
static void image(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen, int wipe)
{
	const Dxf *d = w->d;
	double at[3], u[3], v[3], size[3], x0 = 0, y0 = 0;
	size_t i;
	int n = 0, rect = dxf_geti(d, e, 71, 1) == 1;
	dxf_point(d, e, 10, at);
	dxf_point(d, e, 11, u);
	dxf_point(d, e, 12, v);
	dxf_point(d, e, 13, size);
	dxf_begin(w, 1);
	for (i = e->a; i < e->b; i++)
	{
		double x, y;
		if (d->t[i].code != 14)
			continue;
		x = dxf_num(d->t[i].v) + 0.5;
		y = size[1] - (i + 1 < e->b && d->t[i + 1].code == 24 ? dxf_num(d->t[i + 1].v) : 0) - 0.5;
		if (rect && n == 1)
		{
			dxf_add(w, m, at[0] + u[0] * x + v[0] * y0, at[1] + u[1] * x + v[1] * y0, at[2] + u[2] * x + v[2] * y0);
			dxf_add(w, m, at[0] + u[0] * x + v[0] * y, at[1] + u[1] * x + v[1] * y, at[2] + u[2] * x + v[2] * y);
			dxf_add(w, m, at[0] + u[0] * x0 + v[0] * y, at[1] + u[1] * x0 + v[1] * y, at[2] + u[2] * x0 + v[2] * y);
			n = 4;
			break;
		}
		dxf_add(w, m, at[0] + u[0] * x + v[0] * y, at[1] + u[1] * x + v[1] * y, at[2] + u[2] * x + v[2] * y);
		x0 = x;
		y0 = y;
		n++;
	}
	if (wipe)
		dxf_erase(w);
	else
		dxf_stroke(w, pen);
}

/* A filled arrow at p, coming from q. */
static void arrow(DxfWalk *w, const DxfMat *m, const double p[3], const double q[3], double size, const DxfPen *pen)
{
	const double l = dxf_hypot(q[0] - p[0], q[1] - p[1]), x = (q[0] - p[0]) / l * size, y = (q[1] - p[1]) / l * size;
	if (!(l > size * 1.5) || !(size > 0))
		return;
	dxf_begin(w, 1);
	dxf_add(w, m, p[0], p[1], p[2]);
	dxf_add(w, m, p[0] + x - y / 6, p[1] + y + x / 6, p[2]);
	dxf_add(w, m, p[0] + x + y / 6, p[1] + y - x / 6, p[2]);
	dxf_fill(w, &pen->color, DXF_EVEN_ODD);
}

static void leader(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const long s = dxf_find(d->dimstyles, d->ndimstyles, sizeof(DxfDimStyle), dxf_gets(d, e, 3));
	double size = s < 0 ? 0.18 : d->dimstyles[s].arrow, scale = s < 0 ? 1 : d->dimstyles[s].scale;
	Curve c = {0};
	size_t i;
	for (i = e->a; i < e->b; i++)
		if (d->t[i].code == 10)
			curve_point(w, &c, dxf_num(d->t[i].v), i + 1 < e->b && d->t[i + 1].code == 20 ? dxf_num(d->t[i + 1].v) : 0,
			            i + 2 < e->b && d->t[i + 2].code == 30 ? dxf_num(d->t[i + 2].v) : 0);
	/* what this one changes in its style */
	for (i = e->b; i + 1 < e->c; i++)
		if (d->t[i].code == 1070 && d->t[i + 1].code == 1040)
		{
			if (dxf_int(d->t[i].v) == 41)
				size = dxf_num(d->t[i + 1].v);
			else if (dxf_int(d->t[i].v) == 40)
				scale = dxf_num(d->t[i + 1].v);
		}
	dxf_begin(w, 0);
	if (dxf_geti(d, e, 72, 0) == 1 && c.np > 2)
		through(w, m, c.p, c.np, NULL, NULL, 0);
	else
		for (i = 0; i < c.np; i++)
			dxf_add(w, m, c.p[i * 4], c.p[i * 4 + 1], c.p[i * 4 + 2]);
	dxf_stroke(w, pen);
	if (dxf_geti(d, e, 71, 1) && c.np > 1)
		arrow(w, m, c.p, c.p + 4, size * (scale > 0 ? scale : 1), pen);
	free(c.p);
}

static void mline(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const int closed = dxf_geti(d, e, 71, 0) >> 1 & 1, count = dxf_geti(d, e, 73, 0);
	int k;
	for (k = 0; k < count && k < 64; k++)
	{
		Reader r = {d, e->a, e->b};
		dxf_begin(w, closed);
		while (seek(&r, 11))
		{
			const double x = next_num(&r, 11, 0), y = next_num(&r, 21, 0), z = next_num(&r, 31, 0);
			double mx, my, mz, off = 0;
			int j, i, n;
			if (!seek(&r, 13))
				break;
			mx = next_num(&r, 13, 0);
			my = next_num(&r, 23, 0);
			mz = next_num(&r, 33, 0);
			/* for each line: how many numbers, the first being its distance */
			for (j = 0; j <= k && peek(&r) == 74; j++)
			{
				n = next_int(&r, 74, 0);
				for (i = 0; i < n && peek(&r) == 41; i++)
				{
					const double v = next_num(&r, 41, 0);
					if (!i && j == k)
						off = v;
				}
				if (peek(&r) == 75)
					for (n = next_int(&r, 75, 0), i = 0; i < n && peek(&r) == 42; i++)
						r.i++;
			}
			dxf_add(w, m, x + mx * off, y + my * off, z + mz * off);
		}
	}
	dxf_stroke(w, pen);
}

static void mesh(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	Reader r = {d, e->a, e->b};
	size_t n, i, first;
	long total;
	/* (a 92 before its own data gives the size of its picture for others) */
	while (seek(&r, 100) && !dxf_is(d->t[r.i].v, "AcDbSubDMesh"))
		r.i++;
	if (!seek(&r, 92))
		return;
	n = (size_t)dxf_max(next_int(&r, 92, 0), 0);
	first = r.i;
	if (!n || n > (r.end - r.i) / 3 || d->t[first].code != 10)
		return;
	r.i += n * 3;
	if (!seek(&r, 93))
		return;
	for (total = next_int(&r, 93, 0); total > 0 && peek(&r) == 90 && w->steps >= 0;)
	{
		const int k = next_int(&r, 90, 0);
		int j;
		total -= (long)k + 1;
		if (k < 1)
			break;
		dxf_begin(w, 1);
		for (j = 0; j < k && peek(&r) == 90; j++)
		{
			i = (size_t)dxf_max(next_int(&r, 90, 0), 0);
			if (i < n)
				dxf_add(w, m, dxf_num(d->t[first + i * 3].v), dxf_num(d->t[first + i * 3 + 1].v), dxf_num(d->t[first + i * 3 + 2].v));
		}
	}
	dxf_stroke(w, pen);
}

static void insert(DxfWalk *w, const DxfFrame *f, const DxfMat *m, const DxfBlock *b, const DxfPen *pen, int hidden);

/* A MULTILEADER holds all that it draws: lines, then a text or a block. */
static void multileader(DxfWalk *w, const DxfFrame *f, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const DxfMat *m = &f->m;
	const DxfTag *t;
	DxfPen line = *pen, words = *pen;
	DxfParagraphs text;
	double base[3] = {0, 0, 0}, at[3] = {0, 0, 0}, dir[3] = {1, 0, 0}, n[3] = {0, 0, 1};
	double block_at[3] = {0, 0, 0}, block_n[3] = {0, 0, 1}, block_scale[3] = {1, 1, 1}, block_turn = 0;
	double size = 0, last[3] = {0, 0, 0}, dog[3] = {0, 0, 0}, dog_len = 0, scale = 1;
	uint64_t block = 0;
	int has_text = 0, has_block = 0, has_last = 0, type, dogleg;
	size_t i, out;
	Curve c = {0};
	/* 1: the context, 2: a leader, 3: one of its lines */
	int depth = 0;
	memset(&text, 0, sizeof(text));
	text.style = -1;
	text.spacing = 1;
	text.attach = 1;
	text.back_scale = 1.5;
	/* what comes after the context */
	for (i = e->a, out = e->b; i < e->b; i++)
		if (d->t[i].code == 301 && d->t[i].v.len && d->t[i].v.s[0] == '}')
			out = i;
	type = (t = dxf_tag(d, out, e->b, 170)) ? dxf_int(t->v) : 1;
	dogleg = (t = dxf_tag(d, out, e->b, 291)) ? dxf_int(t->v) : 1;
	if ((t = dxf_tag(d, out, e->b, 91)))
		dxf_raw_color(dxf_int(t->v), &line.color);
	for (i = e->a; i < out && !w->failed; i++)
	{
		const DxfStr v = d->t[i].v;
		const int code = d->t[i].code;
		double p[3];
		if (code >= 10 && code < 20)
		{
			p[0] = dxf_num(v);
			p[1] = i + 1 < out && d->t[i + 1].code == code + 10 ? dxf_num(d->t[i + 1].v) : 0;
			p[2] = i + 2 < out && d->t[i + 2].code == code + 20 ? dxf_num(d->t[i + 2].v) : 0;
		}
		else
			p[0] = p[1] = p[2] = 0;
		if (code == 300 && depth == 0)
			depth = 1;
		else if (code == 302 && depth == 1)
		{
			depth = 2;
			has_last = 0;
			dog_len = 0;
			memset(dog, 0, sizeof(dog));
		}
		else if (code == 304 && depth == 2)
		{
			depth = 3;
			c.np = 0;
		}
		else if (code == 305 && depth == 3)
		{
			depth = 2;
			if (has_last)
				curve_point(w, &c, last[0], last[1], last[2]);
			if (type && c.np > 1 && !w->failed)
			{
				size_t k;
				dxf_begin(w, 0);
				if (type == 2 && c.np > 2)
					through(w, m, c.p, c.np, NULL, NULL, 0);
				else
					for (k = 0; k < c.np; k++)
						dxf_add(w, m, c.p[k * 4], c.p[k * 4 + 1], c.p[k * 4 + 2]);
				dxf_stroke(w, &line);
				arrow(w, m, c.p, c.p + 4, size, &line);
			}
		}
		else if (code == 303 && depth == 2)
		{
			depth = 1;
			if (type && dogleg && has_last && dog_len > 0)
			{
				dxf_begin(w, 0);
				dxf_add(w, m, last[0], last[1], last[2]);
				dxf_add(w, m, last[0] + dog[0] * dog_len, last[1] + dog[1] * dog_len, last[2] + dog[2] * dog_len);
				dxf_stroke(w, &line);
			}
		}
		else if (depth == 3 && code == 10)
			curve_point(w, &c, p[0], p[1], p[2]);
		else if (depth == 2)
			switch (code)
			{
			case 10: memcpy(last, p, sizeof(p)); has_last = 1; break;
			case 11: memcpy(dog, p, sizeof(p)); break;
			case 40: dog_len = dxf_num(v); break;
			}
		else if (depth == 1)
			switch (code)
			{
			case 40: scale = dxf_num(v); break;
			case 10: memcpy(base, p, sizeof(p)); break;
			case 41: text.height = dxf_num(v); break;
			case 140: size = dxf_num(v); break;
			case 290: has_text = dxf_int(v); break;
			case 304: text.s = v.s; text.len = v.len; break;
			case 11: memcpy(n, p, sizeof(p)); break;
			case 12: memcpy(at, p, sizeof(p)); break;
			case 13: memcpy(dir, p, sizeof(p)); break;
			case 43: text.width = dxf_num(v); break;
			case 45: text.spacing = dxf_num(v); break;
			case 90: dxf_raw_color(dxf_int(v), &words.color); break;
			case 171: text.attach = dxf_int(v); break;
			case 296: has_block = dxf_int(v); break;
			case 341: block = dxf_hex(v); break;
			case 14: memcpy(block_n, p, sizeof(p)); break;
			case 15: memcpy(block_at, p, sizeof(p)); break;
			case 16: memcpy(block_scale, p, sizeof(p)); break;
			case 46: block_turn = dxf_num(v); break;
			case 93: break;
			}
	}
	free(c.p);
	(void)base;
	(void)scale;
	if (has_text && text.s && text.height > 0)
	{
		DxfMat a, o = dxf_plane(n);
		double x[3], y[3];
		int k;
		if (text.attach < 1 || text.attach > 3)
			text.attach = 1;
		memcpy(x, dir, sizeof(x));
		if (unit(x))
		{
			cross(n, x, y);
			for (k = 0; k < 3; k++)
			{
				o.m[k][0] = x[k];
				o.m[k][1] = y[k];
			}
		}
		a = dxf_move(at[0], at[1], at[2]);
		a = dxf_mul(m, &a);
		a = dxf_mul(&a, &o);
		dxf_paragraphs(w, &a, &words, &text);
	}
	else if (has_block)
	{
		const DxfBlock *b = dxf_block_of(d, block);
		DxfMat a, o = dxf_plane(block_n);
		if (!b)
			return;
		a = dxf_move(block_at[0], block_at[1], block_at[2]);
		a = dxf_mul(m, &a);
		a = dxf_mul(&a, &o);
		o = dxf_turn(block_turn / RAD);
		a = dxf_mul(&a, &o);
		o = resize(block_scale[0], block_scale[1], block_scale[2]);
		a = dxf_mul(&a, &o);
		o = dxf_move(-b->base[0], -b->base[1], -b->base[2]);
		a = dxf_mul(&a, &o);
		insert(w, f, &a, b, pen, 0);
	}
}

/* ------------------------------------------------------------------------- */
/* Blocks                                                                    */
/* ------------------------------------------------------------------------- */

static void entities(DxfWalk *w, const DxfFrame *f);

static void insert(DxfWalk *w, const DxfFrame *f, const DxfMat *m, const DxfBlock *b, const DxfPen *pen, int hidden)
{
	DxfFrame in;
	const DxfFrame *up;
	for (up = f; up; up = up->up)
		if (up->block == b)
			return;
	if (f->depth >= MOST_DEPTH)
		return;
	in.up = f;
	in.block = b;
	in.m = *m;
	in.pen = *pen;
	in.hidden = hidden;
	in.depth = f->depth + 1;
	entities(w, &in);
}

/* The handle under this name in a dictionary, or the one an entity owns. */
static uint64_t entry(const Dxf *d, uint64_t dictionary, const char *name)
{
	const DxfObject *o = dxf_object(d, dictionary);
	size_t i;
	if (o)
		for (i = o->a; i + 1 < o->b; i++)
			if (d->t[i].code == 3 && dxf_is(d->t[i].v, name))
				return dxf_hex(d->t[i + 1].v);
	return 0;
}

static uint64_t dictionary_of(const Dxf *d, const DxfEntity *e)
{
	size_t i;
	for (i = e->a; i + 1 < e->b; i++)
		if (d->t[i].code == 102 && dxf_is(d->t[i].v, "{ACAD_XDICTIONARY"))
			return dxf_hex(d->t[i + 1].v);
	return 0;
}

static DxfMat matrix_at(const Dxf *d, const size_t *at)
{
	DxfMat m;
	int i;
	for (i = 0; i < 12; i++)
		m.m[i / 4][i % 4] = dxf_num(d->t[at[i]].v);
	return m;
}

/* The outline an insertion is cut to: a path, or nothing. */
static int clip_path(DxfWalk *w, const DxfMat *block, const DxfEntity *e)
{
	const Dxf *d = w->d;
	const DxfObject *o = dxf_object(d, entry(d, entry(d, dictionary_of(d, e), "ACAD_FILTER"), "SPATIAL"));
	DxfEntity f;
	DxfMat back, clip, inverse;
	size_t at[25], i, n = 0;
	double p[2][2] = {{0, 0}, {0, 0}};
	int points = 0;
	if (!o)
		return 0;
	memset(&f, 0, sizeof(f));
	f.a = o->a;
	f.b = o->b;
	if (!dxf_geti(d, &f, 71, 1))
		return 0;
	/* the distances of the planes in front and behind come before the matrices */
	for (i = o->b; i-- > o->a && n < 24;)
		if (d->t[i].code == 40)
			at[23 - n++] = i;
	if (n < 24)
		return 0;
	back = matrix_at(d, at);
	clip = matrix_at(d, at + 12);
	if (!invert(&clip, &inverse))
		return 0;
	back = dxf_mul(&back, &inverse);
	back = dxf_mul(block, &back);
	for (i = o->a; i < o->b; i++)
		points += d->t[i].code == 10;
	if (points < 2)
		return 0;
	dxf_begin(w, 1);
	for (n = 0, i = o->a; i < o->b; i++)
	{
		double x, y;
		if (d->t[i].code != 10)
			continue;
		x = dxf_num(d->t[i].v);
		y = i + 1 < o->b && d->t[i + 1].code == 20 ? dxf_num(d->t[i + 1].v) : 0;
		if (points > 2)
			dxf_add(w, &back, x, y, 0);
		else
		{
			p[n][0] = x;
			p[n++][1] = y;
		}
	}
	if (points == 2)
	{
		dxf_add(w, &back, p[0][0], p[0][1], 0);
		dxf_add(w, &back, p[1][0], p[0][1], 0);
		dxf_add(w, &back, p[1][0], p[1][1], 0);
		dxf_add(w, &back, p[0][0], p[1][1], 0);
	}
	return 1;
}

static void insertion(DxfWalk *w, const DxfFrame *f, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	const long i = dxf_find(d->blocks, d->nblocks, sizeof(DxfBlock), dxf_gets(d, e, 2));
	const DxfLayer *l = layer_of(w, pen->layer);
	const int off = l && l->off;
	DxfEntity part = {0};
	if (i >= 0)
	{
		const DxfBlock *b = &d->blocks[i];
		const DxfMat o = dxf_ocs(d, e);
		int cols = dxf_geti(d, e, 70, 1), rows = dxf_geti(d, e, 71, 1), x, y;
		const double dx = dxf_get(d, e, 44, 0), dy = dxf_get(d, e, 45, 0);
		const DxfMat size = resize(dxf_get(d, e, 41, 1), dxf_get(d, e, 42, 1), dxf_get(d, e, 43, 1));
		const DxfMat base = dxf_move(-b->base[0], -b->base[1], -b->base[2]);
		const DxfMat inner = dxf_mul(&size, &base);
		DxfMat at, turn = dxf_turn(dxf_get(d, e, 50, 0));
		double p[3];
		if (cols < 1 || !dx)
			cols = 1;
		if (rows < 1 || !dy)
			rows = 1;
		dxf_point(d, e, 10, p);
		at = dxf_move(p[0], p[1], p[2]);
		at = dxf_mul(&o, &at);
		at = dxf_mul(&f->m, &at);
		at = dxf_mul(&at, &turn);
		for (y = 0; y < rows && w->steps >= 0; y++)
			for (x = 0; x < cols && w->steps >= 0; x++)
			{
				const DxfMat cell = dxf_move(x * dx, y * dy, 0);
				DxfMat m = dxf_mul(&at, &cell);
				void *clip = NULL;
				m = dxf_mul(&m, &inner);
				w->steps--;
				if (clip_path(w, &m, e))
					clip = dxf_clip(w);
				insert(w, f, &m, b, pen, off);
				if (clip)
					dxf_unclip(w, clip);
			}
	}
	while (next_part(d, e, &part, "ATTRIB"))
	{
		DxfPen own;
		DxfFrame in = *f;
		if (dxf_geti(d, &part, 70, 0) & 1)
			continue;
		/* it is part of the insertion, but placed beside it */
		in.up = f;
		in.block = i >= 0 ? &d->blocks[i] : NULL;
		in.pen = *pen;
		in.hidden = off;
		if (pen_of(w, &in, &part, &own, 0))
			dxf_text(w, &f->m, &part, &own, 1);
	}
}

/* A DIMENSION and an ACAD_TABLE come with the block that draws them. */
static void drawn_block(DxfWalk *w, const DxfFrame *f, const DxfEntity *e, const DxfPen *pen, int table)
{
	const Dxf *d = w->d;
	const long i = dxf_find(d->blocks, d->nblocks, sizeof(DxfBlock), dxf_gets(d, e, 2));
	DxfMat m = f->m;
	if (i < 0)
	{
		w->skipped++;
		return;
	}
	if (table)
	{
		double p[3], v[3];
		DxfMat a;
		dxf_point(d, e, 10, p);
		a = dxf_move(p[0], p[1], p[2]);
		m = dxf_mul(&m, &a);
		if (dxf_point(d, e, 11, v) && (v[0] != 0 || v[1] != 0))
		{
			a = dxf_turn(atan2(v[1], v[0]) / RAD);
			m = dxf_mul(&m, &a);
		}
	}
	insert(w, f, &m, &d->blocks[i], pen, 0);
}

static void entity(DxfWalk *w, const DxfFrame *f, const DxfEntity *e)
{
	const Dxf *d = w->d;
	const DxfStr type = d->t[e->a].v;
	const int is_insert = dxf_is(type, "INSERT");
	DxfPen pen;
	double p[3];
	if (!pen_of(w, f, e, &pen, is_insert))
		return;
	if (dxf_is(type, "LINE"))
	{
		dxf_begin(w, 0);
		dxf_point(d, e, 10, p);
		dxf_add(w, &f->m, p[0], p[1], p[2]);
		dxf_point(d, e, 11, p);
		dxf_add(w, &f->m, p[0], p[1], p[2]);
		dxf_stroke(w, &pen);
	}
	else if (is_insert)
		insertion(w, f, e, &pen);
	else if (dxf_is(type, "LWPOLYLINE"))
		lwpolyline(w, &f->m, e, &pen);
	else if (dxf_is(type, "POLYLINE"))
		polyline(w, &f->m, e, &pen);
	else if (dxf_is(type, "CIRCLE") || dxf_is(type, "ARC"))
		round_one(w, &f->m, e, &pen, dxf_is(type, "CIRCLE"));
	else if (dxf_is(type, "ELLIPSE"))
		ellipse(w, &f->m, e, &pen);
	else if (dxf_is(type, "SPLINE") || dxf_is(type, "HELIX"))
		spline(w, &f->m, e, &pen);
	else if (dxf_is(type, "TEXT"))
		dxf_text(w, &f->m, e, &pen, 1);
	else if (dxf_is(type, "MTEXT"))
		dxf_mtext(w, &f->m, e, &pen);
	else if (dxf_is(type, "ATTDEF"))
	{
		/* in a block, only a constant one is drawn: the others are models for the
		 * attributes of its insertions */
		if (!f->up)
			dxf_text(w, &f->m, e, &pen, 2);
		else if ((dxf_geti(d, e, 70, 0) & 3) == 2)
			dxf_text(w, &f->m, e, &pen, 1);
	}
	else if (dxf_is(type, "HATCH") || dxf_is(type, "MPOLYGON"))
		hatch(w, &f->m, e, &pen);
	else if (dxf_is(type, "SOLID") || dxf_is(type, "TRACE"))
		corners(w, &f->m, e, &pen, 1);
	else if (dxf_is(type, "3DFACE"))
		corners(w, &f->m, e, &pen, 0);
	else if (dxf_is(type, "POINT"))
		point(w, &f->m, e, &pen);
	else if (dxf_is(type, "DIMENSION") || dxf_is(type, "ARC_DIMENSION") || dxf_is(type, "LARGE_RADIAL_DIMENSION"))
		drawn_block(w, f, e, &pen, 0);
	else if (dxf_is(type, "ACAD_TABLE"))
		drawn_block(w, f, e, &pen, 1);
	else if (dxf_is(type, "LEADER"))
		leader(w, &f->m, e, &pen);
	else if (dxf_is(type, "MULTILEADER") || dxf_is(type, "MLEADER"))
		multileader(w, f, e, &pen);
	else if (dxf_is(type, "MLINE"))
		mline(w, &f->m, e, &pen);
	else if (dxf_is(type, "MESH"))
		mesh(w, &f->m, e, &pen);
	else if (dxf_is(type, "RAY") || dxf_is(type, "XLINE"))
		endless(w, &f->m, e, &pen, dxf_is(type, "XLINE"));
	else if (dxf_is(type, "WIPEOUT") || dxf_is(type, "IMAGE"))
		image(w, &f->m, e, &pen, dxf_is(type, "WIPEOUT"));
	else if (!dxf_is(type, "VIEWPORT") && !dxf_is(type, "SEQEND") && !dxf_is(type, "ATTRIB") && !dxf_is(type, "VERTEX") && !dxf_proxy(w, &f->m, e, &pen))
		w->skipped++;
	w->np = w->ns = 0;
}

static void entities(DxfWalk *w, const DxfFrame *f)
{
	size_t i;
	for (i = 0; i < f->block->count && !w->failed; i++)
	{
		if ((w->steps -= 1) < 0)
			return;
		entity(w, f, &w->d->e[f->block->first + i]);
	}
}

void dxf_walk(DxfWalk *w, const DxfBlock *block)
{
	DxfFrame f;
	memset(&f, 0, sizeof(f));
	f.block = block;
	f.m = dxf_move(0, 0, 0);
	f.pen.layer = f.pen.ltype = -1;
	f.pen.weight = 25;
	dxf_aci(7, &f.pen.color);
	f.pen.color.alpha = 255;
	entities(w, &f);
}

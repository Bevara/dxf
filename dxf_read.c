/*
 *  The file: a list of tags, each a number that says what the value is - see
 *  dxf.h. The values stay in the text of the file.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dxf.h"

#define BINARY "AutoCAD Binary DXF\r\n\x1a"

int dxf_grow(void **array, size_t *cap, size_t n, size_t more, size_t item)
{
	void *p;
	size_t c = *cap ? *cap : 64;
	if (more > (size_t)-1 / 2 / item - n)
		return 0;
	if (n + more <= *cap)
		return 1;
	while (c < n + more)
		c += c / 2;
	if (!(p = realloc(*array, c * item)))
		return 0;
	*array = p;
	*cap = c;
	return 1;
}
#define GROW(a, cap, n, more) dxf_grow((void **)&(a), &(cap), n, more, sizeof(*(a)))

/* ------------------------------------------------------------------------- */
/* Values                                                                    */
/* ------------------------------------------------------------------------- */

static int digit(char c) { return c >= '0' && c <= '9'; }
static char low(char c) { return c >= 'A' && c <= 'Z' ? (char)(c + 32) : c; }

/* What is not a number, or is out of any drawing, is 0. */
double dxf_num(DxfStr v)
{
	const char *p = v.s, *end = v.s + v.len;
	double n = 0, sign = 1;
	int e = 0, x = 0, xs = 1, some = 0;
	if (p < end && (*p == '-' || *p == '+'))
		sign = *p++ == '-' ? -1 : 1;
	for (; p < end && digit(*p); p++, some = 1)
	{
		if (n < 1e17)
			n = n * 10 + (*p - '0');
		else
			e++;
	}
	if (p < end && (*p == '.' || *p == ','))
		for (p++; p < end && digit(*p); p++, some = 1)
			if (n < 1e17)
			{
				n = n * 10 + (*p - '0');
				e--;
			}
	if (!some)
		return 0;
	if (p < end && (*p == 'e' || *p == 'E' || *p == 'd' || *p == 'D'))
	{
		p++;
		if (p < end && (*p == '-' || *p == '+'))
			xs = *p++ == '-' ? -1 : 1;
		for (; p < end && digit(*p) && x < 1000; p++)
			x = x * 10 + (*p - '0');
	}
	e += xs * x;
	if (e < -300)
		return 0;
	/* (dividing by a power of ten that is exact rounds once) */
	n = e < 0 ? (e < -22 ? n * pow(10, e) : n / pow(10, -e)) : n * pow(10, e > 300 ? 300 : e);
	return n < 1e15 ? sign * n : 0;
}

int dxf_int(DxfStr v)
{
	const double n = dxf_num(v);
	return n > 2147483647.0 ? (n < 4294967296.0 ? (int)(uint32_t)n : 0) : n < -2147483648.0 ? 0 : (int)n;
}

uint64_t dxf_hex(DxfStr v)
{
	uint64_t n = 0;
	unsigned int i;
	for (i = 0; i < v.len && i < 16; i++)
	{
		const char c = low(v.s[i]);
		if (digit(c))
			n = n << 4 | (uint64_t)(c - '0');
		else if (c >= 'a' && c <= 'f')
			n = n << 4 | (uint64_t)(c - 'a' + 10);
		else
			break;
	}
	return n;
}

int dxf_is(DxfStr v, const char *name)
{
	unsigned int i;
	for (i = 0; i < v.len && name[i]; i++)
		if (low(v.s[i]) != low(name[i]))
			return 0;
	return i == v.len && !name[i];
}

/* For names, the accented capitals too: in ISO-8859-1, and in UTF-8 where the
 * same distance separates the last byte of both. */
static unsigned char fold(char c)
{
	const unsigned char u = (unsigned char)low(c);
	return (u >= 0xC0 && u <= 0xDE) || (u >= 0x80 && u <= 0x9E) ? (unsigned char)(u + 0x20) : u;
}

static int compare(DxfStr a, DxfStr b)
{
	unsigned int i;
	for (i = 0; i < a.len && i < b.len; i++)
	{
		const unsigned char x = fold(a.s[i]), y = fold(b.s[i]);
		if (x != y)
			return x < y ? -1 : 1;
	}
	return a.len < b.len ? -1 : a.len > b.len;
}

/* Of two records of one name, the first in the file. */
static int by_name(const void *a, const void *b)
{
	const DxfStr *x = a, *y = b;
	const int c = compare(*x, *y);
	return c ? c : x->s < y->s ? -1 : x->s > y->s;
}

long dxf_find(const void *table, size_t n, size_t item, DxfStr name)
{
	size_t lo = 0, hi = n;
	while (lo < hi)
	{
		const size_t mid = (lo + hi) / 2;
		if (compare(*(const DxfStr *)((const char *)table + mid * item), name) < 0)
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo < n && !compare(*(const DxfStr *)((const char *)table + lo * item), name) ? (long)lo : -1;
}

static int by_object(const void *a, const void *b)
{
	const DxfObject *x = a, *y = b;
	return x->handle < y->handle ? -1 : x->handle > y->handle ? 1 : x->a < y->a ? -1 : x->a > y->a;
}

static int by_record(const void *a, const void *b)
{
	const DxfRecord *x = a, *y = b;
	return x->handle < y->handle ? -1 : x->handle > y->handle ? 1 : x->name.s < y->name.s ? -1 : x->name.s > y->name.s;
}

const DxfObject *dxf_object(const Dxf *d, uint64_t handle)
{
	size_t lo = 0, hi = d->nobjects;
	while (lo < hi)
	{
		const size_t mid = (lo + hi) / 2;
		if (d->objects[mid].handle < handle)
			lo = mid + 1;
		else
			hi = mid;
	}
	return handle && lo < d->nobjects && d->objects[lo].handle == handle ? &d->objects[lo] : NULL;
}

const DxfBlock *dxf_block_of(const Dxf *d, uint64_t record)
{
	size_t lo = 0, hi = d->nrecords;
	long i;
	while (lo < hi)
	{
		const size_t mid = (lo + hi) / 2;
		if (d->records[mid].handle < record)
			lo = mid + 1;
		else
			hi = mid;
	}
	if (!record || lo >= d->nrecords || d->records[lo].handle != record)
		return NULL;
	i = dxf_find(d->blocks, d->nblocks, sizeof(DxfBlock), d->records[lo].name);
	return i < 0 ? NULL : &d->blocks[i];
}

/* The groups between "102 {" and "102 }" belong to applications. */
const DxfTag *dxf_tag(const Dxf *d, size_t a, size_t b, int code)
{
	for (; a < b; a++)
	{
		const DxfTag *t = &d->t[a];
		if (t->code == 102 && t->v.len && t->v.s[0] == '{')
		{
			while (a + 1 < b && !(d->t[a + 1].code == 102))
				a++;
			a++;
			continue;
		}
		if (t->code == code)
			return t;
	}
	return NULL;
}

double dxf_get(const Dxf *d, const DxfEntity *e, int code, double other)
{
	const DxfTag *t = dxf_tag(d, e->a, e->b, code);
	return t ? dxf_num(t->v) : other;
}

int dxf_geti(const Dxf *d, const DxfEntity *e, int code, int other)
{
	const DxfTag *t = dxf_tag(d, e->a, e->b, code);
	return t ? dxf_int(t->v) : other;
}

DxfStr dxf_gets(const Dxf *d, const DxfEntity *e, int code)
{
	static const DxfStr none = {"", 0};
	const DxfTag *t = dxf_tag(d, e->a, e->b, code);
	return t ? t->v : none;
}

int dxf_point(const Dxf *d, const DxfEntity *e, int code, double p[3])
{
	const DxfTag *t = dxf_tag(d, e->a, e->b, code), *end = d->t + e->b;
	p[0] = p[1] = p[2] = 0;
	if (!t)
		return 0;
	p[0] = dxf_num(t->v);
	if (t + 1 < end && t[1].code == code + 10)
	{
		p[1] = dxf_num(t[1].v);
		if (t + 2 < end && t[2].code == code + 20)
			p[2] = dxf_num(t[2].v);
	}
	else
	{
		/* (the first versions give the x of all the points, then their y) */
		p[1] = dxf_get(d, e, code + 10, 0);
		p[2] = dxf_get(d, e, code + 20, 0);
	}
	return 1;
}

/* ------------------------------------------------------------------------- */
/* Tags                                                                      */
/* ------------------------------------------------------------------------- */

static int add_tag(Dxf *d, int code, const char *s, size_t len)
{
	if (!GROW(d->t, d->ct, d->nt, 1))
		return 0;
	d->t[d->nt].code = code;
	d->t[d->nt].v.s = s;
	d->t[d->nt].v.len = (unsigned int)len;
	d->nt++;
	return 1;
}

static size_t line(const char *s, size_t i, size_t size, DxfStr *out)
{
	const char *nl = memchr(s + i, '\n', size - i);
	size_t end = nl ? (size_t)(nl - s) : size;
	out->s = s + i;
	out->len = (unsigned int)(end - i);
	while (out->len && out->s[out->len - 1] == '\r')
		out->len--;
	return end + 1;
}

static DxfStr trim(DxfStr v)
{
	while (v.len && (*v.s == ' ' || *v.s == '\t'))
	{
		v.s++;
		v.len--;
	}
	while (v.len && (v.s[v.len - 1] == ' ' || v.s[v.len - 1] == '\t'))
		v.len--;
	return v;
}

/* A text of its own: spaces count. */
static int is_text(int code) { return (code >= 1 && code <= 4) || code == 304 || code == 1000; }

static int read_text(Dxf *d, const char *s, size_t size)
{
	size_t i = size >= 3 && !memcmp(s, "\xEF\xBB\xBF", 3) ? 3 : 0;
	while (i < size)
	{
		DxfStr c, v;
		unsigned int k = 0;
		int code;
		i = line(s, i, size, &c);
		c = trim(c);
		if (c.len && (*c.s == '-' || *c.s == '+'))
			k = 1;
		if (c.len == k || c.len > 6)
			continue;                 /* not a code: one line out of step */
		while (k < c.len && digit(c.s[k]))
			k++;
		if (k < c.len || i >= size)
			continue;
		code = dxf_int(c);
		i = line(s, i, size, &v);
		if (code == 999)
			continue;
		if (!is_text(code))
			v = trim(v);
		if (!add_tag(d, code, v.s, v.len))
			return DXF_ERR_MEMORY;
		if (code == 0 && dxf_is(v, "EOF"))
			break;
	}
	return DXF_OK;
}

/* How the value of a code is written in a binary file. */
static int kind_of(int c)
{
	if ((c >= 10 && c < 60) || (c >= 110 && c < 150) || (c >= 210 && c < 240) || (c >= 460 && c < 470) || (c >= 1010 && c < 1060))
		return 'd';
	if ((c >= 60 && c < 80) || (c >= 170 && c < 180) || (c >= 270 && c < 290) || (c >= 370 && c < 390) || (c >= 400 && c < 410) || (c >= 1060 && c < 1071))
		return 's';
	if ((c >= 90 && c < 100) || (c >= 420 && c < 430) || (c >= 440 && c < 460) || c == 1071)
		return 'i';
	if (c >= 160 && c < 170)
		return 'l';
	if (c >= 290 && c < 300)
		return 'b';
	if ((c >= 310 && c < 320) || c == 1004)
		return 'x';
	return 't';
}

static int put(Dxf *d, size_t *n, size_t *cap, const char *s, size_t len)
{
	if (!GROW(d->extra, *cap, *n, len + 1))
		return 0;
	memcpy(d->extra + *n, s, len);
	*n += len;
	d->extra[(*n)++] = '\n';
	return 1;
}

/* A binary file is written as text, then read as one. */
static int read_binary(Dxf *d, const unsigned char *s, size_t size)
{
	size_t i = 22, n = 0, cap = 0;
	/* before release 13, a code is one byte, or 255 and two more */
	const int old = size > 24 && s[23] != 0;
	while (i + 2 <= size)
	{
		char b[40];
		int code, len = 0;
		if (old)
		{
			code = s[i++];
			if (code == 255)
			{
				if (i + 2 > size)
					break;
				code = s[i] | s[i + 1] << 8;
				i += 2;
			}
		}
		else
		{
			code = s[i] | s[i + 1] << 8;
			i += 2;
		}
		if (!put(d, &n, &cap, b, (size_t)snprintf(b, sizeof(b), "%d", code)))
			return DXF_ERR_MEMORY;
		switch (kind_of(code))
		{
		case 'd':
		{
			double v;
			if (i + 8 > size)
				goto end;
			memcpy(&v, s + i, 8);
			i += 8;
			len = isfinite(v) ? snprintf(b, sizeof(b), "%.17g", v) : 0;
			break;
		}
		case 's':
			if (i + 2 > size)
				goto end;
			len = snprintf(b, sizeof(b), "%d", (int16_t)(s[i] | s[i + 1] << 8));
			i += 2;
			break;
		case 'i':
		{
			int32_t v;
			if (i + 4 > size)
				goto end;
			memcpy(&v, s + i, 4);
			i += 4;
			len = snprintf(b, sizeof(b), "%d", (int)v);
			break;
		}
		case 'l':
			if (i + 8 > size)
				goto end;
			i += 8;
			break;
		case 'b':
			if (i + 1 > size)
				goto end;
			len = snprintf(b, sizeof(b), "%d", s[i++]);
			break;
		case 'x':
			if (i + 1 > size)
				goto end;
			i += 1 + (size_t)s[i];
			break;
		default:
		{
			const unsigned char *z = memchr(s + i, 0, size - i);
			size_t k, from = n;
			if (!z)
				goto end;
			if (!put(d, &n, &cap, (const char *)s + i, (size_t)(z - (s + i))))
				return DXF_ERR_MEMORY;
			for (k = from; k + 1 < n; k++)
				if (d->extra[k] == '\n' || d->extra[k] == '\r')
					d->extra[k] = ' ';
			i = (size_t)(z - s) + 1;
			continue;
		}
		}
		if (!put(d, &n, &cap, b, (size_t)len))
			return DXF_ERR_MEMORY;
	}
end:
	return n ? read_text(d, d->extra, n) : DXF_ERR_BITSTREAM;
}

/* ------------------------------------------------------------------------- */
/* What is in it                                                             */
/* ------------------------------------------------------------------------- */

static int is_part(DxfStr v) { return dxf_is(v, "VERTEX") || dxf_is(v, "SEQEND") || dxf_is(v, "ATTRIB"); }

static size_t next_zero(const Dxf *d, size_t i)
{
	for (i++; i < d->nt && d->t[i].code; i++)
		;
	return i;
}

/* The entities from the tag i to an ENDBLK or an ENDSEC, whose place it gives. */
static int read_entities(Dxf *d, size_t i, size_t *stop)
{
	while (i < d->nt && !dxf_is(d->t[i].v, "ENDBLK") && !dxf_is(d->t[i].v, "ENDSEC") && !dxf_is(d->t[i].v, "EOF"))
	{
		const DxfStr type = d->t[i].v;
		DxfEntity e;
		const DxfTag *h;
		size_t k;
		if (!type.len)
		{
			i = next_zero(d, i);
			continue;
		}
		memset(&e, 0, sizeof(e));
		e.a = i;
		e.c = e.end = i = next_zero(d, i);
		for (k = e.a + 1; k < e.c && d->t[k].code < 1000; k++)
			;
		e.b = k;
		if ((h = dxf_tag(d, e.a, e.b, 5)))
			e.handle = dxf_hex(h->v);
		e.order = e.handle;
		if (dxf_is(type, "POLYLINE") || dxf_is(type, "INSERT"))
		{
			while (i < d->nt && is_part(d->t[i].v))
			{
				const int last = dxf_is(d->t[i].v, "SEQEND");
				i = next_zero(d, i);
				if (last)
					break;
			}
			e.end = i;
		}
		if (!GROW(d->e, d->ce, d->ne, 1))
			return DXF_ERR_MEMORY;
		d->e[d->ne++] = e;
	}
	*stop = i;
	return DXF_OK;
}

static int read_blocks(Dxf *d, size_t i, size_t end)
{
	while (i < end)
	{
		DxfBlock b;
		DxfEntity head;
		int res;
		if (!dxf_is(d->t[i].v, "BLOCK"))
		{
			i = next_zero(d, i);
			continue;
		}
		memset(&b, 0, sizeof(b));
		memset(&head, 0, sizeof(head));
		head.a = i;
		head.b = i = next_zero(d, i);
		b.name = dxf_gets(d, &head, 2);
		dxf_point(d, &head, 10, b.base);
		b.first = d->ne;
		if ((res = read_entities(d, i, &i)) != DXF_OK)
			return res;
		b.count = d->ne - b.first;
		if (!GROW(d->blocks, d->cblocks, d->nblocks, 1))
			return DXF_ERR_MEMORY;
		d->blocks[d->nblocks++] = b;
	}
	return DXF_OK;
}

static int has(DxfStr v, const char *word)
{
	const size_t n = strlen(word);
	size_t i, k;
	for (i = 0; i + n <= v.len; i++)
	{
		for (k = 0; k < n && low(v.s[i + k]) == word[k]; k++)
			;
		if (k == n)
			return 1;
	}
	return 0;
}

/* The one of our fonts that comes nearest: 0 sans, 1 bold, 2 serif, 3 mono. */
static int font_of(DxfStr name)
{
	if (has(name, "mono") || has(name, "cour") || has(name, "consol"))
		return 3;
	if (has(name, ".shx") || !has(name, "."))
	{
		if (has(name, "romanc") || has(name, "romant") || has(name, "complex") || has(name, "times"))
			return 2;
	}
	else if (has(name, "times") || has(name, "roman") || has(name, "serif") || has(name, "garamond") || has(name, "georgia") || has(name, "cambria"))
		return 2;
	return has(name, "bold") || has(name, "bd.") || has(name, "black") ? 1 : 0;
}

static int read_tables(Dxf *d, size_t i, size_t end)
{
	for (; i < end; i = next_zero(d, i))
	{
		const DxfStr type = d->t[i].v;
		DxfEntity e;
		size_t k;
		memset(&e, 0, sizeof(e));
		e.a = i;
		e.c = next_zero(d, i);
		for (k = i + 1; k < e.c && d->t[k].code < 1000; k++)
			;
		e.b = k;
		if (dxf_is(type, "LAYER"))
		{
			DxfLayer l;
			const int color = dxf_geti(d, &e, 62, 7), flags = dxf_geti(d, &e, 70, 0);
			memset(&l, 0, sizeof(l));
			l.number = d->nlayers;
			l.name = dxf_gets(d, &e, 2);
			l.ltype = dxf_gets(d, &e, 6);
			l.color = color < 0 ? -(color < -256 ? -256 : color) : color;
			l.off = color < 0;
			l.frozen = flags & 1;
			l.weight = dxf_geti(d, &e, 370, -3);
			l.rgb = dxf_tag(d, e.a, e.b, 420) ? dxf_geti(d, &e, 420, 0) & 0xFFFFFF : -1;
			if (!GROW(d->layers, d->clayers, d->nlayers, 1))
				return DXF_ERR_MEMORY;
			d->layers[d->nlayers++] = l;
		}
		else if (dxf_is(type, "LTYPE"))
		{
			DxfLtype l;
			memset(&l, 0, sizeof(l));
			l.number = d->nltypes;
			l.name = dxf_gets(d, &e, 2);
			for (k = e.a; k < e.b; k++)
				if (d->t[k].code == 49 && l.n < 24)
				{
					l.dash[l.n] = dxf_num(d->t[k].v);
					l.total += fabs(l.dash[l.n++]);
				}
			if (!GROW(d->ltypes, d->cltypes, d->nltypes, 1))
				return DXF_ERR_MEMORY;
			d->ltypes[d->nltypes++] = l;
		}
		else if (dxf_is(type, "STYLE"))
		{
			DxfStyle s;
			memset(&s, 0, sizeof(s));
			s.name = dxf_gets(d, &e, 2);
			s.font = font_of(dxf_gets(d, &e, 3));
			s.width = dxf_get(d, &e, 41, 1);
			s.oblique = dxf_get(d, &e, 50, 0);
			s.gen = dxf_geti(d, &e, 71, 0);
			/* a TrueType font is named, with its style, in the data of ACAD */
			for (k = e.b; k < e.c; k++)
				if (d->t[k].code == 1000)
					s.font = font_of(d->t[k].v);
				else if (d->t[k].code == 1071)
				{
					const int f = dxf_int(d->t[k].v);
					s.italic = f >> 24 & 1;
					if (f >> 25 & 1 && !s.font)
						s.font = 1;
				}
			if (!GROW(d->styles, d->cstyles, d->nstyles, 1))
				return DXF_ERR_MEMORY;
			d->styles[d->nstyles++] = s;
		}
		else if (dxf_is(type, "DIMSTYLE"))
		{
			DxfDimStyle s;
			memset(&s, 0, sizeof(s));
			s.name = dxf_gets(d, &e, 2);
			s.arrow = dxf_get(d, &e, 41, 0.18);
			s.scale = dxf_get(d, &e, 40, 1);
			if (!GROW(d->dimstyles, d->cdimstyles, d->ndimstyles, 1))
				return DXF_ERR_MEMORY;
			d->dimstyles[d->ndimstyles++] = s;
		}
		else if (dxf_is(type, "BLOCK_RECORD"))
		{
			DxfRecord r;
			memset(&r, 0, sizeof(r));
			r.name = dxf_gets(d, &e, 2);
			r.handle = dxf_hex(dxf_gets(d, &e, 5));
			if (!GROW(d->records, d->crecords, d->nrecords, 1))
				return DXF_ERR_MEMORY;
			d->records[d->nrecords++] = r;
		}
	}
	return DXF_OK;
}

static int read_objects(Dxf *d, size_t i, size_t end)
{
	while (i < end)
	{
		DxfObject o;
		const DxfTag *h;
		o.a = i;
		o.b = i = next_zero(d, i);
		h = dxf_tag(d, o.a, o.b, 5);
		o.handle = h ? dxf_hex(h->v) : 0;
		if (!GROW(d->objects, d->cobjects, d->nobjects, 1))
			return DXF_ERR_MEMORY;
		d->objects[d->nobjects++] = o;
	}
	return DXF_OK;
}

static void read_header(Dxf *d, size_t i, size_t end)
{
	for (; i + 1 < end; i++)
	{
		const DxfStr name = d->t[i].v, v = d->t[i + 1].v;
		if (d->t[i].code != 9)
			continue;
		if (dxf_is(name, "$ACADVER"))
			d->utf8 = v.len == 6 && memcmp(v.s, "AC1021", 6) >= 0;
		else if (dxf_is(name, "$DWGCODEPAGE"))
		{
			unsigned int k = v.len;
			int n;
			while (k && digit(v.s[k - 1]))
				k--;
			n = dxf_int((DxfStr){v.s + k, v.len - k});
			d->page = n >= 1250 && n <= 1257 ? n - 1250 : 2;
		}
		else if (dxf_is(name, "$LTSCALE"))
			d->ltscale = dxf_num(v);
		else if (dxf_is(name, "$PDMODE"))
			d->pdmode = dxf_int(v);
		else if (dxf_is(name, "$PDSIZE"))
			d->pdsize = dxf_num(v);
		else if (dxf_is(name, "$LWDISPLAY"))
			d->lwdisplay = dxf_int(v);
	}
}

/* ------------------------------------------------------------------------- */

static int by_order(const void *a, const void *b)
{
	const DxfEntity *x = a, *y = b;
	return x->order < y->order ? -1 : x->order > y->order ? 1 : x->a < y->a ? -1 : x->a > y->a;
}

typedef struct { uint64_t entity, order; } Order;

static int by_entity(const void *a, const void *b)
{
	const Order *x = a, *y = b;
	return x->entity < y->entity ? -1 : x->entity > y->entity;
}

/* The order in which the entities of a block are drawn, where it was changed. */
static int reorder(Dxf *d)
{
	size_t i, k;
	for (i = 0; i < d->nobjects; i++)
	{
		const DxfObject *o = &d->objects[i];
		Order *order;
		size_t n = 0;
		uint64_t record = 0;
		const DxfRecord *r = NULL;
		DxfBlock *b = NULL;
		if (!dxf_is(d->t[o->a].v, "SORTENTSTABLE"))
			continue;
		if (!(order = malloc((o->b - o->a) * sizeof(*order))))
			return DXF_ERR_MEMORY;
		for (k = o->a; k < o->b; k++)
			if (d->t[k].code == 330)
				record = dxf_hex(d->t[k].v);
			else if (d->t[k].code == 331 && k + 1 < o->b && d->t[k + 1].code == 5)
			{
				order[n].entity = dxf_hex(d->t[k].v);
				order[n++].order = dxf_hex(d->t[k + 1].v);
			}
		for (k = 0; k < d->nrecords && !r; k++)
			if (d->records[k].handle == record)
				r = &d->records[k];
		if (r && dxf_is(r->name, "*Model_Space"))
			b = &d->model;
		else if (r && dxf_is(r->name, "*Paper_Space"))
			b = &d->paper;
		else if (r)
		{
			const long at = dxf_find(d->blocks, d->nblocks, sizeof(DxfBlock), r->name);
			b = at < 0 ? NULL : &d->blocks[at];
		}
		if (n && b)
		{
			qsort(order, n, sizeof(*order), by_entity);
			for (k = 0; k < b->count; k++)
			{
				DxfEntity *e = &d->e[b->first + k];
				const Order want = {e->handle, 0}, *got = bsearch(&want, order, n, sizeof(*order), by_entity);
				if (got)
					e->order = got->order;
			}
			qsort(d->e + b->first, b->count, sizeof(DxfEntity), by_order);
		}
		free(order);
	}
	return DXF_OK;
}

static int in_paper(const Dxf *d, const DxfEntity *e)
{
	const DxfTag *t = dxf_tag(d, e->a, e->b, 67);
	return t && dxf_int(t->v) == 1;
}

/* Those of the sheet of paper after those of the model. */
static int split(Dxf *d, size_t first)
{
	size_t n = d->ne - first, i, k = first;
	DxfEntity *copy;
	d->model.first = first;
	if (!n)
		return DXF_OK;
	if (!(copy = malloc(n * sizeof(*copy))))
		return DXF_ERR_MEMORY;
	memcpy(copy, d->e + first, n * sizeof(*copy));
	for (i = 0; i < n; i++)
		if (!in_paper(d, &copy[i]))
			d->e[k++] = copy[i];
	d->model.count = k - first;
	d->paper.first = k;
	d->paper.count = n - d->model.count;
	for (i = 0; i < n; i++)
		if (in_paper(d, &copy[i]))
			d->e[k++] = copy[i];
	free(copy);
	return DXF_OK;
}

int dxf_probe(const unsigned char *data, size_t size)
{
	const char *s = (const char *)data;
	size_t i = 0;
	int n;
	if (size >= 22 && !memcmp(data, BINARY, 21))
		return 1;
	if (size >= 3 && !memcmp(data, "\xEF\xBB\xBF", 3))
		i = 3;
	/* comments, then "0", "SECTION" */
	for (n = 0; n < 64 && i < size; n++)
	{
		DxfStr c, v;
		i = line(s, i, size, &c);
		if (i >= size)
			return 0;
		i = line(s, i, size, &v);
		c = trim(c);
		if (dxf_is(c, "999"))
			continue;
		return dxf_is(c, "0") && dxf_is(trim(v), "SECTION");
	}
	return 0;
}

int dxf_load(Dxf *d, const unsigned char *data, size_t size)
{
	size_t i, from = 0;
	int res, some = 0;
	memset(d, 0, sizeof(*d));
	d->ltscale = 1;
	d->page = 2;
	if (size >= 0xFFFFFFFFu)
		return DXF_ERR_MEMORY;
	if (size >= 22 && !memcmp(data, BINARY, 21))
		res = read_binary(d, data, size);
	else
		res = read_text(d, (const char *)data, size);
	if (res != DXF_OK)
		return res;
	for (i = 0; i < d->nt && d->t[i].code; i++)
		;
	while (i < d->nt)
	{
		size_t k, end;
		if (!dxf_is(d->t[i].v, "SECTION") || i + 1 >= d->nt || d->t[i + 1].code != 2)
		{
			i = next_zero(d, i);
			continue;
		}
		k = next_zero(d, i);
		for (end = k; end < d->nt && !dxf_is(d->t[end].v, "ENDSEC"); end = next_zero(d, end))
			;
		some = 1;
		if (dxf_is(d->t[i + 1].v, "HEADER"))
			read_header(d, i, k);
		else if (dxf_is(d->t[i + 1].v, "TABLES"))
			res = read_tables(d, k, end);
		else if (dxf_is(d->t[i + 1].v, "BLOCKS"))
			res = read_blocks(d, k, end);
		else if (dxf_is(d->t[i + 1].v, "OBJECTS"))
			res = read_objects(d, k, end);
		if (res != DXF_OK)
			return res;
		i = end;
	}
	if (!some)
		return DXF_ERR_BITSTREAM;
	/* the entities last, all together: some programs cut them in many sections */
	from = d->ne;
	for (i = 0; i < d->nt; i = next_zero(d, i))
		if (d->t[i].code == 0 && dxf_is(d->t[i].v, "SECTION") && i + 1 < d->nt && d->t[i + 1].code == 2 && dxf_is(d->t[i + 1].v, "ENTITIES"))
		{
			size_t stop;
			if ((res = read_entities(d, next_zero(d, i), &stop)) != DXF_OK)
				return res;
			i = stop > i ? stop - 1 : i;
		}
	if ((res = split(d, from)) != DXF_OK)
		return res;
	if (d->nblocks)
		qsort(d->blocks, d->nblocks, sizeof(DxfBlock), by_name);
	if (d->nlayers)
		qsort(d->layers, d->nlayers, sizeof(DxfLayer), by_name);
	if (d->nltypes)
		qsort(d->ltypes, d->nltypes, sizeof(DxfLtype), by_name);
	if (d->nstyles)
		qsort(d->styles, d->nstyles, sizeof(DxfStyle), by_name);
	if (d->ndimstyles)
		qsort(d->dimstyles, d->ndimstyles, sizeof(DxfDimStyle), by_name);
	if (d->nrecords)
		qsort(d->records, d->nrecords, sizeof(DxfRecord), by_record);
	if (d->nobjects)
		qsort(d->objects, d->nobjects, sizeof(DxfObject), by_object);
	return reorder(d);
}

void dxf_free(Dxf *d)
{
	free(d->extra);
	free(d->t);
	free(d->e);
	free(d->blocks);
	free(d->layers);
	free(d->ltypes);
	free(d->styles);
	free(d->dimstyles);
	free(d->records);
	free(d->objects);
	memset(d, 0, sizeof(*d));
}

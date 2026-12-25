/*
 *  The texts - see dxf.h. A drawing names its fonts, and most are those of
 *  AutoCAD, made of single strokes: ours take their place, at the same height.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dxf.h"
#include "dxf_tables.h"

#define STB_TRUETYPE_IMPLEMENTATION
#define STBTT_STATIC
#define STBTT_assert(x) ((void)0)
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "stb/stb_truetype.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#define FONTS 4
#define TINY 1.8                      /* pixels: a text that small is a grey line */

/* ------------------------------------------------------------------------- */
/* Glyphs                                                                    */
/* ------------------------------------------------------------------------- */

static stbtt_fontinfo fonts[FONTS];
static double unit[FONTS];            /* of the font, for capitals 1 high */

static int open_fonts(void)
{
	static const unsigned char *const data[FONTS] = {dxf_font_sans, dxf_font_bold, dxf_font_serif, dxf_font_mono};
	/* The capitals of Arial and Times New Roman, whose widths these fonts have:
	 * their own are lower, and with them the lines would be too long. */
	static const int capitals[FONTS] = {1466, 1466, 1356, 0};
	int i, x0, y0, x1, y1;
	for (i = 0; i < FONTS && !unit[i]; i++)
	{
		if (!stbtt_InitFont(&fonts[i], data[i], 0) || !stbtt_GetCodepointBox(&fonts[i], 'H', &x0, &y0, &x1, &y1) || y1 <= 0)
			return 0;
		unit[i] = 1.0 / (capitals[i] ? capitals[i] : y1);
	}
	return 1;
}

static int glyph_of(int font, unsigned int c)
{
	/* the sign for a diameter */
	if (c == 0x2300)
		c = 0xD8;
	return stbtt_FindGlyphIndex(&fonts[font], (int)c);
}

static double advance(int font, unsigned int c)
{
	int adv, lsb;
	if (c >= 0x300 && c < 0x370)
		return 0;
	stbtt_GetGlyphHMetrics(&fonts[font], glyph_of(font, c), &adv, &lsb);
	return adv * unit[font];
}

static int is_tiny(const DxfWalk *w, const DxfMat *m, double h)
{
	return w->scale > 0 && fabs(h) * dxf_scale_of(m) * w->scale < TINY;
}

static void box(DxfWalk *w, const DxfMat *m, double x0, double y0, double x1, double y1)
{
	dxf_begin(w, 1);
	dxf_add(w, m, x0, y0, 0);
	dxf_add(w, m, x0, y1, 0);
	dxf_add(w, m, x1, y1, 0);
	dxf_add(w, m, x1, y0, 0);
}

/* Adds a character to the path, its capitals h high, from x, y on the base line. */
static void glyph(DxfWalk *w, const DxfMat *m, int font, unsigned int c, double x, double y, double h, double width, double slant)
{
	const double k = unit[font] * h, px = fabs(h) * dxf_scale_of(m) * w->scale;
	const int parts = px < 14 ? 2 : px < 60 ? 4 : px < 300 ? 8 : 16;
	stbtt_vertex *v;
	double lx = 0, ly = 0;
	int n, i, j;
	w->steps -= 0.2;
	if (is_tiny(w, m, h))
	{
		if (c != ' ')
			box(w, m, x, y + h * 0.1, x + advance(font, c) * h * width, y + h * 0.7);
		return;
	}
	n = stbtt_GetGlyphShape(&fonts[font], glyph_of(font, c), &v);
#define ADD(px, py) dxf_add(w, m, x + ((px) * width + (py) * slant) * k, y + (py) * k, 0)
	for (i = 0; i < n; i++)
	{
		if (v[i].type == STBTT_vmove)
		{
			dxf_begin(w, 1);
			ADD(v[i].x, v[i].y);
		}
		else if (v[i].type == STBTT_vcurve)
			for (j = 1; j <= parts; j++)
			{
				const double t = (double)j / parts, a = (1 - t) * (1 - t), b = 2 * t * (1 - t), d = t * t;
				ADD(a * lx + b * v[i].cx + d * v[i].x, a * ly + b * v[i].cy + d * v[i].y);
			}
		else
			ADD(v[i].x, v[i].y);
		lx = v[i].x;
		ly = v[i].y;
	}
#undef ADD
	stbtt_FreeShape(&fonts[font], v);
}

static void paint(DxfWalk *w, const DxfMat *m, double h, const DxfColor *color)
{
	DxfColor c = *color;
	if (is_tiny(w, m, h))
		c.alpha = (unsigned char)(c.alpha * 0.4);
	dxf_fill(w, &c, DXF_UNION);
}

/* ------------------------------------------------------------------------- */
/* Characters                                                                */
/* ------------------------------------------------------------------------- */

static int hex4(const char *s, unsigned int *v)
{
	int i;
	*v = 0;
	for (i = 0; i < 4; i++)
	{
		const char c = s[i];
		if (c >= '0' && c <= '9')
			*v = *v << 4 | (unsigned int)(c - '0');
		else if ((c | 32) >= 'a' && (c | 32) <= 'f')
			*v = *v << 4 | (unsigned int)((c | 32) - 'a' + 10);
		else
			return 0;
	}
	return 1;
}

/* The length of a character in UTF-8, 0 if it is not one. */
static size_t utf8(const unsigned char *s, size_t len, unsigned int *c)
{
	const size_t n = s[0] < 0x80 ? 1 : s[0] >= 0xC2 && s[0] < 0xE0 ? 2 : s[0] >= 0xE0 && s[0] < 0xF0 ? 3 : s[0] >= 0xF0 && s[0] < 0xF5 ? 4 : 0;
	size_t i;
	if (!n || n > len)
		return 0;
	*c = n == 1 ? s[0] : s[0] & (0x7Fu >> n);
	for (i = 1; i < n; i++)
	{
		if ((s[i] & 0xC0) != 0x80)
			return 0;
		*c = *c << 6 | (s[i] & 0x3F);
	}
	return n;
}

/* The characters of a value: as many as its bytes at most. */
static unsigned int *decode(const Dxf *d, const char *s, size_t len, size_t *count)
{
	const unsigned char *p = (const unsigned char *)s;
	unsigned int *out = malloc((len + 1) * sizeof(*out)), c;
	int is_utf8 = d->utf8, wide = 0;
	size_t i, n = 0, k;
	if (!out)
		return NULL;
	if (!is_utf8)
	{
		/* many programs write UTF-8 whatever the version says */
		for (i = 0; i < len && (k = utf8(p + i, len - i, &c)); i += k)
			wide += k > 1;
		is_utf8 = i >= len && wide;
	}
	for (i = 0; i < len; i += k)
	{
		k = 1;
		if (p[i] == '\\' && i + 6 < len && p[i + 2] == '+' && (p[i + 1] | 32) == 'u' && hex4(s + i + 3, &c))
			k = 7;
		else if (p[i] == '\\' && i + 7 < len && p[i + 2] == '+' && (p[i + 1] | 32) == 'm' && hex4(s + i + 4, &c))
		{
			c = 0xFFFD;               /* in an Asian page: none of our fonts has it */
			k = 8;
		}
		else if (p[i] < 0x80)
			c = p[i];
		else if (is_utf8)
		{
			if (!(k = utf8(p + i, len - i, &c)))
			{
				c = 0xFFFD;
				k = 1;
			}
		}
		else
			c = dxf_pages[d->page][p[i] - 0x80];
		if (c >= 0xD800 && c < 0xE000)
			c = 0xFFFD;
		out[n++] = c;
		/* (an escaped backslash does not start a code) */
		if (c == '\\' && i + 1 < len && p[i + 1] == '\\')
		{
			out[n++] = '\\';
			k = 2;
		}
	}
	*count = n;
	return out;
}

/* What follows %% : 1 a character, 2 a switch, whose letter is given. */
static size_t percent(const unsigned int *s, size_t i, size_t n, unsigned int *c, int *what)
{
	unsigned int k;
	if (i + 2 >= n || s[i] != '%' || s[i + 1] != '%')
		return 0;
	k = s[i + 2] < 128 ? s[i + 2] | 32 : 0;
	*what = 1;
	if (k == 'c')
		*c = 0xD8;
	else if (k == 'd')
		*c = 0xB0;
	else if (k == 'p')
		*c = 0xB1;
	else if (s[i + 2] == '%')
		*c = '%';
	else if (k == 'u' || k == 'o' || k == 'k')
	{
		*c = k;
		*what = 2;
	}
	else if (i + 4 < n && s[i + 2] - '0' < 10u && s[i + 3] - '0' < 10u && s[i + 4] - '0' < 10u)
	{
		*c = (s[i + 2] - '0') * 100 + (s[i + 3] - '0') * 10 + s[i + 4] - '0';
		if (*c < 32)
			*c = ' ';
		return 5;
	}
	else
		return 0;
	return 3;
}

static const DxfStyle *style_of(const Dxf *d, long i)
{
	static const DxfStyle standard = {{"", 0}, 0, 0, 0, 1, 0};
	return i < 0 || (size_t)i >= d->nstyles ? &standard : &d->styles[i];
}

static double slant_of(double oblique, int italic)
{
	if (oblique > 180)
		oblique -= 360;
	oblique = oblique < -80 ? -80 : oblique > 80 ? 80 : oblique;
	return tan((oblique + (italic ? 12 : 0)) * 3.14159265358979323846 / 180);
}

/* ------------------------------------------------------------------------- */
/* TEXT, ATTRIB, ATTDEF                                                      */
/* ------------------------------------------------------------------------- */

void dxf_text(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen, int code)
{
	const Dxf *d = w->d;
	const DxfStyle *style = style_of(d, dxf_find(d->styles, d->nstyles, sizeof(DxfStyle), dxf_gets(d, e, 7)));
	const DxfStr v = dxf_gets(d, e, code);
	const DxfTag *t;
	const DxfMat o = dxf_ocs(d, e);
	double h = dxf_get(d, e, 40, 0), width = dxf_get(d, e, 41, style->width), a[3], b[3], total = 0, x = 0, y = 0, slant;
	const int gen = dxf_geti(d, e, 71, 0) | style->gen, across = dxf_geti(d, e, 72, 0);
	const int up = dxf_geti(d, e, dxf_is(d->t[e->a].v, "TEXT") ? 73 : 74, 0), second = dxf_point(d, e, 11, b);
	unsigned int *s, c;
	unsigned char *line;
	size_t n, i, k;
	DxfMat at, r;
	int what, on = 0;
	double turn = dxf_get(d, e, 50, 0);
	if (!open_fonts() || !v.len || !(h > 0))
		return;
	if (!(width > 0) || width > 1000)
		width = 1;
	/* the oblique angle that is not given is that of the style */
	t = dxf_tag(d, e->a, e->b, 51);
	slant = slant_of(t ? dxf_num(t->v) : style->oblique, style->italic);
	if (!(s = decode(d, v.s, v.len, &n)))
	{
		w->failed = 1;
		return;
	}
	if (!(line = calloc(n + 1, 1)))
	{
		free(s);
		w->failed = 1;
		return;
	}
	for (i = 0, k = 0; i < n;)
	{
		const size_t l = percent(s, i, n, &c, &what);
		if (l)
		{
			i += l;
			if (what == 2)
			{
				on ^= c == 'u' ? 1 : c == 'o' ? 2 : 4;
				continue;
			}
		}
		else
		{
			c = s[i++];
			if (c == '^' && i < n)
			{
				c = s[i++];
				c = c == ' ' ? '^' : ' ';
			}
		}
		if (c < 32)
			c = ' ';
		line[k] = (unsigned char)on;
		s[k++] = c;
		total += advance(style->font, c);
	}
	n = k;

	dxf_point(d, e, 10, a);
	if (second && (across || up))
	{
		if (across == 3 || across == 5)
		{
			/* from one point to the other */
			const double l = dxf_hypot(b[0] - a[0], b[1] - a[1]);
			if (l > 0 && total > 0)
			{
				turn = atan2(b[1] - a[1], b[0] - a[0]) * 180 / 3.14159265358979323846;
				if (across == 3)
					h = l / (total * width);
				else
					width = l / (total * h);
			}
		}
		else
			memcpy(a, b, sizeof(a));
	}
	total *= h * width;
	if (across == 1 || across == 4)
		x = -total / 2;
	else if (across == 2)
		x = -total;
	if (across == 4)
		y = -h / 2;
	else if (across != 3 && across != 5)
		y = up == 3 ? -h : up == 2 ? -h / 2 : up == 1 ? h * 0.28 : 0;
	at = dxf_move(a[0], a[1], a[2]);
	at = dxf_mul(&o, &at);
	at = dxf_mul(m, &at);
	r = dxf_turn(turn);
	at = dxf_mul(&at, &r);
	if (gen & 6)
	{
		const DxfMat mirror = {{{gen & 2 ? -1 : 1, 0, 0, 0}, {0, gen & 4 ? -1 : 1, 0, 0}, {0, 0, 1, 0}}};
		at = dxf_mul(&at, &mirror);
	}
	for (i = 0; i < n && w->steps >= 0; i++)
	{
		const double adv = advance(style->font, s[i]) * h * width;
		glyph(w, &at, style->font, s[i], x, y, h, width, slant);
		if (line[i] & 1)
			box(w, &at, x, y - h * 0.24, x + adv, y - h * 0.17);
		if (line[i] & 2)
			box(w, &at, x, y + h * 1.17, x + adv, y + h * 1.24);
		if (line[i] & 4)
			box(w, &at, x, y + h * 0.42, x + adv, y + h * 0.49);
		x += adv;
	}
	paint(w, &at, h, &pen->color);
	free(line);
	free(s);
}

void dxf_label(DxfWalk *w, const DxfMat *m, const DxfPen *pen, DxfStr v, int wide, double h, double width, double oblique)
{
	const double slant = slant_of(oblique, 0);
	unsigned int *s, c;
	size_t n = 0, i, k;
	double x = 0;
	int what;
	if (!open_fonts() || !v.len || !(h > 0))
		return;
	if (!(width > 0) || width > 1000)
		width = 1;
	if (!wide)
		s = decode(w->d, v.s, v.len, &n);
	else if ((s = malloc((v.len / 2 + 1) * sizeof(*s))))
		for (i = 0; i + 1 < v.len; i += 2)
		{
			c = (unsigned char)v.s[i] | (unsigned int)(unsigned char)v.s[i + 1] << 8;
			if (c < 0xD800 || c > 0xDFFF)
				s[n++] = c;
			else if (c < 0xDC00)
				s[n++] = 0xFFFD;
		}
	if (!s)
	{
		w->failed = 1;
		return;
	}
	for (i = 0; i < n && w->steps >= 0;)
	{
		if ((k = percent(s, i, n, &c, &what)))
		{
			i += k;
			if (what == 2)
				continue;
		}
		else
			c = s[i++];
		if (c < 32)
			c = ' ';
		glyph(w, m, 0, c, x, 0, h, width, slant);
		x += advance(0, c) * h * width;
	}
	paint(w, m, h, &pen->color);
	free(s);
}

/* ------------------------------------------------------------------------- */
/* MTEXT                                                                     */
/* ------------------------------------------------------------------------- */

typedef struct
{
	int font, italic, lines, align;   /* lines: 1 under, 2 over, 4 through; align: 0, or l c r */
	double h, width, oblique, spacing;
	DxfColor color;
} State;

enum { CHAR, STACK, BREAK, COLUMN };

typedef struct
{
	int kind;
	unsigned int c;                   /* a character; or what is between the two of a stack */
	size_t top, ntop, low, nlow;      /* of a stack */
	double w;
	State s;
} Item;

typedef struct { size_t a, b; double w, h, x, y; int align; } Row;

static double stack_part(const State *s, const unsigned int *c, size_t n)
{
	double w = 0;
	size_t i;
	for (i = 0; i < n; i++)
		w += advance(s->font, c[i]) * s->h * s->width;
	return w;
}

/* The argument of a code, up to its semicolon. */
static size_t argument(const unsigned int *s, size_t i, size_t n, char *out, size_t size)
{
	size_t k = 0;
	for (; i < n && s[i] != ';'; i++)
		if (k + 1 < size)
			out[k++] = s[i] < 128 ? (char)s[i] : '?';
	out[k] = 0;
	return i < n ? i + 1 : n;
}

/* The same for a number, whose semicolon may be missing. */
static size_t numeric(const unsigned int *s, size_t i, size_t n, char *out, size_t size)
{
	size_t k = 0;
	for (; i < n && ((s[i] >= '0' && s[i] <= '9') || s[i] == '.' || s[i] == '-' || s[i] == '+'); i++)
		if (k + 1 < size)
			out[k++] = (char)s[i];
	if (i < n && k && (s[i] == 'x' || s[i] == 'X'))
	{
		if (k + 1 < size)
			out[k++] = 'x';
		i++;
	}
	out[k] = 0;
	return i < n && s[i] == ';' ? i + 1 : i;
}

static double number(const char *s)
{
	const DxfStr v = {s, (unsigned int)strlen(s)};
	return dxf_num(v);
}

static int font_named(const char *s, int *italic)
{
	char low[64];
	int bold, i;
	for (i = 0; s[i] && i < 63; i++)
		low[i] = (char)(s[i] >= 'A' && s[i] <= 'Z' ? s[i] + 32 : s[i]);
	low[i] = 0;
	bold = strstr(low, "|b1") != NULL;
	*italic = strstr(low, "|i1") != NULL;
	if (strstr(low, "cour") || strstr(low, "mono") || strstr(low, "consol"))
		return 3;
	if (strstr(low, "times") || strstr(low, "romanc") || strstr(low, "romant") || strstr(low, "georgia") || strstr(low, "cambria") || strstr(low, "garamond") || (strstr(low, "serif") && !strstr(low, "sans")))
		return 2;
	return bold || strstr(low, "bold") ? 1 : 0;
}

#define DEEP 32

/* Cuts the text in characters, each with the way it is written. The parts of
 * the stacks go to extra. */
static Item *parse(DxfWalk *w, unsigned int *s, size_t n, State now, size_t *count)
{
	Item *it = NULL, x;
	size_t cap = 0, k = 0, i = 0;
	State saved[DEEP];
	int depth = 0, what;
	char arg[96];
	while (i < n)
	{
		unsigned int c = s[i];
		size_t l;
		memset(&x, 0, sizeof(x));
		x.kind = CHAR;
		if (c == '\\' && i + 1 < n)
		{
			const unsigned int code = s[i + 1];
			i += 2;
			switch (code)
			{
			case '\\': case '{': case '}': c = code; break;
			case '~': c = 0xA0; break;
			case 'P': case 'X': case 'n': x.kind = BREAK; break;
			case 'N': x.kind = COLUMN; break;
			case 'L': now.lines |= 1; continue;
			case 'l': now.lines &= ~1; continue;
			case 'O': now.lines |= 2; continue;
			case 'o': now.lines &= ~2; continue;
			case 'K': now.lines |= 4; continue;
			case 'k': now.lines &= ~4; continue;
			case 'f': case 'F':
				i = argument(s, i, n, arg, sizeof(arg));
				now.font = font_named(arg, &now.italic);
				continue;
			case 'H':
			{
				double v;
				i = numeric(s, i, n, arg, sizeof(arg));
				v = fabs(number(arg));
				if (v > 0)
					now.h = strchr(arg, 'x') || strchr(arg, 'X') ? now.h * v : v;
				if (!(now.h > 1e-9))
					now.h = 1e-9;
				if (now.h > 1e9)
					now.h = 1e9;
				continue;
			}
			case 'W':
				i = numeric(s, i, n, arg, sizeof(arg));
				if (number(arg) > 0)
					now.width = dxf_min(number(arg), 100);
				continue;
			case 'Q':
				i = numeric(s, i, n, arg, sizeof(arg));
				now.oblique = number(arg);
				continue;
			case 'T':
				i = numeric(s, i, n, arg, sizeof(arg));
				if (number(arg) > 0)
					now.spacing = dxf_min(number(arg), 100);
				continue;
			case 'A':
				i = numeric(s, i, n, arg, sizeof(arg));
				continue;
			case 'C':
				i = numeric(s, i, n, arg, sizeof(arg));
				if (number(arg) > 0 && number(arg) < 256)
				{
					const unsigned char alpha = now.color.alpha;
					dxf_aci((int)dxf_min(dxf_max(number(arg), 0), 256), &now.color);
					now.color.alpha = alpha;
				}
				continue;
			case 'c':
			{
				int v;
				i = numeric(s, i, n, arg, sizeof(arg));
				v = (int)dxf_min(dxf_max(number(arg), 0), 16777215);
				now.color.rgb[0] = (unsigned char)v;
				now.color.rgb[1] = (unsigned char)(v >> 8);
				now.color.rgb[2] = (unsigned char)(v >> 16);
				now.color.fore = 0;
				continue;
			}
			case 'p':
			{
				const char *q;
				i = argument(s, i, n, arg, sizeof(arg));
				if ((q = strchr(arg, 'q')))
					now.align = q[1] == 'c' || q[1] == 'r' || q[1] == 'l' ? q[1] : 'l';
				continue;
			}
			case 'S':
			{
				/* two texts, one above the other */
				size_t from = i, to = i, *len = &x.ntop;
				x.kind = STACK;
				x.top = from;
				for (; i < n && s[i] != ';'; i++)
				{
					unsigned int v = s[i];
					if (v == '\\' && i + 1 < n)
						v = s[++i];
					else if (!x.c && (v == '^' || v == '/' || v == '#'))
					{
						x.c = v;
						x.low = to;
						len = &x.nlow;
						if (v == '^' && i + 1 < n && s[i + 1] == ' ')
							i++;
						continue;
					}
					s[to++] = v;
					++*len;
				}
				if (i < n)
					i++;
				if (!x.c)
				{
					x.low = to;
					x.c = '^';
				}
				break;
			}
			default:
				c = code;
			}
		}
		else if (c == '{')
		{
			if (depth < DEEP)
				saved[depth] = now;
			depth++;
			i++;
			continue;
		}
		else if (c == '}')
		{
			if (depth > 0 && --depth < DEEP)
			{
				const int align = now.align;
				now = saved[depth];
				now.align = align;
			}
			i++;
			continue;
		}
		else if ((l = percent(s, i, n, &c, &what)))
		{
			i += l;
			if (what == 2)
			{
				now.lines ^= c == 'u' ? 1 : c == 'o' ? 2 : 4;
				continue;
			}
		}
		else
		{
			i++;
			if (c == '^' && i < n && ((s[i] >= '@' && s[i] < 0x60) || s[i] == ' '))
			{
				const unsigned int v = s[i++];
				if (v == 'J')
					x.kind = BREAK;
				else if (v == 'M')
					continue;
				else
					c = v == ' ' ? '^' : v == 'I' ? '\t' : ' ';
			}
			else if (c == '\n')
				x.kind = BREAK;
			else if (c == '\r')
				continue;
		}
		x.s = now;
		if (x.kind == CHAR)
		{
			x.w = (c == '\t' ? 4 * advance(now.font, ' ') : advance(now.font, c < 32 ? ' ' : c)) * now.h * now.width * now.spacing;
			x.c = c == '\t' || c < 32 ? ' ' : c;
		}
		else if (x.kind == STACK)
		{
			const double a = stack_part(&now, s + x.top, x.ntop), b = stack_part(&now, s + x.low, x.nlow);
			x.w = x.c == '#' ? a + b + now.h * 0.5 : dxf_max(a, b) + (x.c == '/' ? now.h * 0.1 : 0);
		}
		if (!dxf_grow((void **)&it, &cap, k, 1, sizeof(*it)))
		{
			free(it);
			w->failed = 1;
			return NULL;
		}
		it[k++] = x;
	}
	*count = k;
	return it;
}

static void stack(DxfWalk *w, const DxfMat *m, const Item *it, const unsigned int *s, double x, double y)
{
	const State *t = &it->s;
	const double a = stack_part(t, s + it->top, it->ntop), b = stack_part(t, s + it->low, it->nlow), h = t->h, slant = slant_of(t->oblique, t->italic);
	double at = x, up = y, down = y;
	size_t i;
	if (it->c == '#')
	{
		/* side by side, with a stroke between them */
		dxf_begin(w, 1);
		dxf_add(w, m, x + a, y - h * 0.3, 0);
		dxf_add(w, m, x + a + h * 0.42, y + h * 1.3, 0);
		dxf_add(w, m, x + a + h * 0.5, y + h * 1.3, 0);
		dxf_add(w, m, x + a + h * 0.08, y - h * 0.3, 0);
		up = y + h * 0.5;
	}
	else
	{
		if (it->ntop && it->nlow)
		{
			up = y + h * 0.85;
			down = y - h * 0.45;
		}
		else if (it->ntop)
			up = y + h * 0.5;
		else
			down = y - h * 0.3;
		if (it->c == '/' && it->ntop && it->nlow)
			box(w, m, x, y + h * 0.66, x + it->w, y + h * 0.73);
		if (it->c == '/')
			at += (it->w - a) / 2;
	}
	for (i = 0; i < it->ntop; i++)
	{
		glyph(w, m, t->font, s[it->top + i], at, up, h, t->width, slant);
		at += advance(t->font, s[it->top + i]) * h * t->width;
	}
	at = it->c == '#' ? x + a + h * 0.5 : it->c == '/' ? x + (it->w - b) / 2 : x;
	for (i = 0; i < it->nlow; i++)
	{
		glyph(w, m, t->font, s[it->low + i], at, down, h, t->width, slant);
		at += advance(t->font, s[it->low + i]) * h * t->width;
	}
}

static int same_color(const DxfColor *a, const DxfColor *b)
{
	return a->fore == b->fore && a->alpha == b->alpha && !memcmp(a->rgb, b->rgb, 3);
}

void dxf_paragraphs(DxfWalk *w, const DxfMat *m, const DxfPen *pen, const DxfParagraphs *t)
{
	const DxfStyle *style = style_of(w->d, t->style);
	const int attach = t->attach < 1 || t->attach > 9 ? 1 : t->attach;
	const double limit = t->columns > 1 && t->column > 0 ? t->column : t->width;
	const double spacing = t->spacing > 0 && t->spacing < 100 ? t->spacing : 1;
	unsigned int *s;
	Item *it;
	Row *rows = NULL;
	State now;
	size_t n, k = 0, i, nrows = 0, cap = 0;
	double y = 0, high = 0, wide = 0, all;
	int col = 0;
	if (!open_fonts() || !t->len || !(t->height > 0))
		return;
	memset(&now, 0, sizeof(now));
	now.font = style->font;
	now.italic = style->italic;
	now.oblique = style->oblique;
	now.width = style->width > 0 && style->width < 1000 ? style->width : 1;
	now.h = t->height;
	now.spacing = 1;
	now.color = pen->color;
	if (!(s = decode(w->d, t->s, t->len, &n)))
	{
		w->failed = 1;
		return;
	}
	if (!(it = parse(w, s, n, now, &k)))
	{
		free(s);
		return;
	}
	/* lines: as many words as there is room for */
	for (i = 0; i < k;)
	{
		Row r = {i, i, 0, 0, 0, 0, 0};
		size_t j, fit = i;
		double sum = 0, fit_w = 0, seen = 0;
		int full = 0;
		for (j = i; j < k && it[j].kind < BREAK; j++)
		{
			const int blank = it[j].kind == CHAR && it[j].c == ' ';
			if (blank && j > i)
			{
				fit = j;
				fit_w = seen;
			}
			sum += it[j].w;
			if (!blank)
				seen = sum;
			if (!blank && limit > 0 && sum > limit * 1.0001 && fit > i)
			{
				full = 1;
				break;
			}
		}
		r.b = full ? fit : j;
		r.w = full ? fit_w : seen;
		for (j = r.a; j < r.b; j++)
			r.h = dxf_max(r.h, it[j].s.h);
		if (r.b == r.a)
			r.h = it[i].s.h;
		r.align = it[r.a].s.align;
		if (full)
			for (i = r.b; i < k && it[i].kind == CHAR && it[i].c == ' '; i++)
				;
		else
			i = r.b + 1;
		/* where it goes: under the last one, or at the top of the next column */
		if (nrows && y == 0)
			y = r.h;
		else
			y += nrows ? r.h * 5 / 3 * spacing : r.h;
		if (t->columns > 1 && col < 16 && t->tall[col] > 0 && y > t->tall[col] * 1.001 && y > r.h * 1.01 && col + 1 < t->columns)
		{
			col++;
			y = r.h;
		}
		r.y = y;
		r.x = col * (t->column + t->gutter);
		high = dxf_max(high, y);
		wide = dxf_max(wide, r.w);
		if (!full && r.b < k && it[r.b].kind == COLUMN && col + 1 < t->columns)
		{
			col++;
			y = 0;
		}
		if (!dxf_grow((void **)&rows, &cap, nrows, 1, sizeof(*rows)))
		{
			w->failed = 1;
			goto end;
		}
		rows[nrows++] = r;
	}
	all = t->columns > 1 && t->column > 0 ? t->columns * t->column + (t->columns - 1) * t->gutter : limit > wide ? limit : wide;
	{
		const int across = (attach - 1) % 3, down = (attach - 1) / 3;
		const double x0 = -all * across / 2, y0 = down == 0 ? 0 : down == 1 ? high / 2 : high;
		const double room = t->columns > 1 && t->column > 0 ? t->column : all;
		const DxfColor *color = NULL;
		double h = t->height;
		if (t->back)
		{
			const double edge = dxf_max(t->back_scale - 1, 0) * t->height;
			box(w, m, x0 - edge, y0 - high - edge, x0 + all + edge, y0 + edge);
			if (t->back == 2)
				dxf_erase(w);
			else
				dxf_fill(w, &t->back_color, DXF_UNION);
		}
		for (i = 0; i < nrows && w->steps >= 0; i++)
		{
			const Row *r = &rows[i];
			const int align = r->align == 'l' ? 0 : r->align == 'c' ? 1 : r->align == 'r' ? 2 : across;
			double x = x0 + r->x + (room - r->w) * align / 2;
			size_t j;
			for (j = r->a; j < r->b; j++)
			{
				const Item *c = &it[j];
				const double at = y0 - r->y;
				if (color && !same_color(color, &c->s.color))
				{
					paint(w, m, h, color);
					color = NULL;
				}
				if (!color)
					color = &c->s.color;
				h = c->s.h;
				if (c->kind == STACK)
					stack(w, m, c, s, x, at);
				else
					glyph(w, m, c->s.font, c->c, x, at, h, c->s.width, slant_of(c->s.oblique, c->s.italic));
				if (c->s.lines & 1)
					box(w, m, x, at - h * 0.24, x + c->w, at - h * 0.17);
				if (c->s.lines & 2)
					box(w, m, x, at + h * 1.17, x + c->w, at + h * 1.24);
				if (c->s.lines & 4)
					box(w, m, x, at + h * 0.42, x + c->w, at + h * 0.49);
				x += c->w;
			}
		}
		if (color)
			paint(w, m, h, color);
	}
end:
	free(rows);
	free(it);
	free(s);
}

/* Before release 2018, its columns are in the data of the application: a number
 * that says what comes next, then its value. */
static void old_columns(const Dxf *d, const DxfEntity *e, DxfParagraphs *t)
{
	size_t i;
	int in = 0, kind = 0, k, heights = 0;
	for (i = e->a; i + 1 < e->c; i++)
	{
		const DxfTag *g = &d->t[i];
		if (g->code == 1000)
			in = dxf_is(g->v, "ACAD_MTEXT_COLUMN_INFO_BEGIN") ? 1 : dxf_is(g->v, "ACAD_MTEXT_DEFINED_HEIGHT_BEGIN") ? 2 : 0;
		else if (in && g->code == 1070)
		{
			const DxfStr v = g[1].v;
			const int what = dxf_int(g->v);
			if (in == 2)
			{
				for (k = 0; k < 16 && what == 46 && !heights; k++)
					t->tall[k] = dxf_num(v);
				i++;
				continue;
			}
			switch (what)
			{
			case 75: kind = dxf_int(v); break;
			case 76: t->columns = dxf_int(v); break;
			case 48: t->column = dxf_num(v); break;
			case 49: t->gutter = dxf_num(v); break;
			case 50:
				for (i++; i + 1 < e->c && d->t[i + 1].code == 1040; i++)
					if (heights < 16)
						t->tall[heights++] = dxf_num(d->t[i + 1].v);
				continue;
			}
			i++;
		}
	}
	if (!kind)
		t->columns = 0;
}

void dxf_mtext(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen)
{
	const Dxf *d = w->d;
	DxfEntity own = *e;
	DxfParagraphs t;
	DxfMat at, turn;
	double p[3], x[3];
	size_t i, n = 0, columns = 0;
	char *s;
	int angle = 0;
	double a = 0;
	/* from release 2018, its columns are in an object of its own, at the end */
	for (i = e->a; i < e->b; i++)
		if (d->t[i].code == 101)
		{
			columns = i;
			own.b = i;
			break;
		}
	memset(&t, 0, sizeof(t));
	t.style = dxf_find(d->styles, d->nstyles, sizeof(DxfStyle), dxf_gets(d, &own, 7));
	t.height = dxf_get(d, &own, 40, 2.5);
	t.width = dxf_get(d, &own, 41, 0);
	t.spacing = dxf_get(d, &own, 44, 1);
	t.attach = dxf_geti(d, &own, 71, 1);
	t.back_scale = dxf_get(d, &own, 45, 1.5);
	t.back = dxf_geti(d, &own, 90, 0) & 3;
	if (t.back)
	{
		const DxfTag *c = dxf_tag(d, own.a, own.b, 421);
		t.back = t.back & 2 ? 2 : 1;
		dxf_aci(dxf_geti(d, &own, 63, 7), &t.back_color);
		if (c)
		{
			const int v = dxf_int(c->v);
			t.back_color.rgb[0] = (unsigned char)(v >> 16);
			t.back_color.rgb[1] = (unsigned char)(v >> 8);
			t.back_color.rgb[2] = (unsigned char)v;
			t.back_color.fore = 0;
		}
		t.back_color.alpha = pen->color.alpha;
	}
	if (columns)
	{
		DxfEntity c = {columns + 1, e->b, 0, 0, 0, 0};
		const int kind = dxf_geti(d, &c, 71, 0);
		if (kind)
		{
			t.columns = dxf_geti(d, &c, 72, 1);
			t.column = dxf_get(d, &c, 44, 0);
			t.gutter = dxf_get(d, &c, 45, 0);
			for (n = 0; n < 16; n++)
				t.tall[n] = kind == 2 && !dxf_geti(d, &c, 73, 0) ? 0 : dxf_get(d, &c, 41, dxf_get(d, &own, 46, 0));
			for (n = 0, i = c.a; i < c.b && kind == 2 && n < 16; i++)
				if (d->t[i].code == 46)
					t.tall[n++] = dxf_num(d->t[i].v);
		}
	}
	else
		old_columns(d, e, &t);
	if (!t.columns && t.column > 0 && t.gutter > -t.column)
	{
		/* (not said when their height is the same: from the width of all) */
		const DxfEntity c = {columns + 1, e->b, 0, 0, 0, 0};
		t.columns = columns ? (int)dxf_min(dxf_max(dxf_get(d, &c, 42, 0), 0) / (t.column + t.gutter) + 0.99, 100) : 0;
	}
	if (t.columns < 1 || t.columns > 100)
		t.columns = 1;
	if (t.columns == 1)
		t.width = t.column > 0 ? t.column : t.width;
	n = 0;

	/* the text is in pieces: 3, 3... then 1 */
	for (i = own.a; i < own.b; i++)
		if (d->t[i].code == 3 || d->t[i].code == 1)
			n += d->t[i].v.len;
	if (!n)
		return;
	if (!(s = malloc(n)))
	{
		w->failed = 1;
		return;
	}
	for (n = 0, i = own.a; i < own.b; i++)
		if (d->t[i].code == 3 || d->t[i].code == 1)
		{
			memcpy(s + n, d->t[i].v.s, d->t[i].v.len);
			n += d->t[i].v.len;
		}
	t.s = s;
	t.len = n;

	/* of a direction and an angle, the last one given */
	for (i = own.a; i < own.b; i++)
		if (d->t[i].code == 50)
		{
			angle = 1;
			a = dxf_num(d->t[i].v);
		}
		else if (d->t[i].code == 11)
			angle = 2;
	dxf_point(d, &own, 10, p);
	at = dxf_move(p[0], p[1], p[2]);
	at = dxf_mul(m, &at);
	turn = dxf_ocs(d, &own);
	x[0] = 1;
	x[1] = x[2] = 0;
	if (angle != 1 && (!angle || dxf_point(d, &own, 11, x)))
	{
		/* (of the world, brought into the plane of the text) */
		const double u = x[0] * turn.m[0][0] + x[1] * turn.m[1][0] + x[2] * turn.m[2][0], v = x[0] * turn.m[0][1] + x[1] * turn.m[1][1] + x[2] * turn.m[2][1];
		a = atan2(v, u) * 180 / 3.14159265358979323846;
	}
	at = dxf_mul(&at, &turn);
	turn = dxf_turn(a);
	at = dxf_mul(&at, &turn);
	dxf_paragraphs(w, &at, pen, &t);
	free(s);
}

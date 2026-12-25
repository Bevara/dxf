/*
 *  Drawings in the DXF format of AutoCAD, as a picture.
 *
 *  dxf_read.c cuts the file into tags and finds what is in it, dxf_walk.c turns
 *  the entities into lines and surfaces, dxf_text.c the texts, and dxf_draw.c
 *  paints them. None of it depends on GPAC: these files also build natively,
 *  which is how they are checked.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#ifndef DXF_H
#define DXF_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define DXF_WIDTH 1600                /* the longest side of the picture */
#define DXF_HEIGHT 1131

typedef enum { DXF_OK = 0, DXF_ERR_MEMORY = -1, DXF_ERR_BITSTREAM = -2, DXF_ERR_EMPTY = -3 } DxfError;

/* The solvers do not all export these to the filters. */
static inline double dxf_max(double a, double b) { return a > b ? a : b; }
static inline double dxf_min(double a, double b) { return a < b ? a : b; }
static inline double dxf_hypot(double a, double b) { return sqrt(a * a + b * b); }
static inline double dxf_mod(double a, double b) { return a - b * trunc(a / b); }

typedef struct
{
	unsigned char *rgb;               /* malloc() */
	int width, height;
	unsigned int skipped;             /* entities of a kind that is not drawn */
	int partial;                      /* the drawing was too long to finish */
} DxfPicture;

int dxf_probe(const unsigned char *data, size_t size);
int dxf_draw(const unsigned char *data, size_t size, DxfPicture *out);

/* --- the file --- */

typedef struct { const char *s; unsigned int len; } DxfStr;
typedef struct { DxfStr v; int code; } DxfTag;

typedef struct
{
	size_t a, b;                      /* its tags, without the data of applications */
	size_t c;                         /* with them */
	size_t end;                       /* with the vertices or attributes that follow */
	uint64_t handle, order;
} DxfEntity;

/* what has a name starts with it: see dxf_find() */
typedef struct { DxfStr name; size_t first, count; double base[3]; uint64_t record; } DxfBlock;
typedef struct { DxfStr name, ltype; int color, off, frozen, weight; long rgb; size_t number; } DxfLayer;
typedef struct { DxfStr name; int n; double dash[24], total; size_t number; } DxfLtype;
typedef struct { DxfStr name; int font, italic, gen; double width, oblique; } DxfStyle;
typedef struct { DxfStr name; double arrow, scale; uint64_t handle; } DxfDimStyle;
typedef struct { DxfStr name; uint64_t handle; } DxfRecord;
typedef struct { uint64_t handle; size_t a, b; } DxfObject;

typedef struct
{
	char *extra;                      /* the file written as text, when it is binary */
	DxfTag *t;
	DxfEntity *e;
	DxfBlock *blocks;
	DxfLayer *layers;
	DxfLtype *ltypes;
	DxfStyle *styles;
	DxfDimStyle *dimstyles;
	DxfRecord *records;               /* by handle */
	DxfObject *objects;               /* by handle */
	size_t nt, ne, nblocks, nlayers, nltypes, nstyles, ndimstyles, nrecords, nobjects;
	size_t ct, ce, cblocks, clayers, cltypes, cstyles, cdimstyles, crecords, cobjects;
	DxfBlock model, paper;
	int utf8, page;                   /* how texts are written: UTF-8, or a page of dxf_tables.h */
	double ltscale, pdsize;
	int pdmode, lwdisplay;
} Dxf;

int dxf_load(Dxf *d, const unsigned char *data, size_t size);
void dxf_free(Dxf *d);

int dxf_grow(void **array, size_t *cap, size_t n, size_t more, size_t item);
double dxf_num(DxfStr v);
int dxf_int(DxfStr v);
uint64_t dxf_hex(DxfStr v);
int dxf_is(DxfStr v, const char *name);          /* whatever the case */
/* The record of that name in a table, or -1. */
long dxf_find(const void *table, size_t n, size_t item, DxfStr name);
const DxfObject *dxf_object(const Dxf *d, uint64_t handle);
const DxfBlock *dxf_block_of(const Dxf *d, uint64_t record);

/* Of the tags of an entity: the first with this code. */
const DxfTag *dxf_tag(const Dxf *d, size_t a, size_t b, int code);
double dxf_get(const Dxf *d, const DxfEntity *e, int code, double other);
int dxf_geti(const Dxf *d, const DxfEntity *e, int code, int other);
DxfStr dxf_gets(const Dxf *d, const DxfEntity *e, int code);
int dxf_point(const Dxf *d, const DxfEntity *e, int code, double p[3]);

/* --- the drawing --- */

typedef struct { double m[3][4]; } DxfMat;
typedef struct { double x, y; } DxfPt;

typedef struct
{
	unsigned char rgb[3], alpha;
	unsigned char fore;               /* white or black, against the background */
} DxfColor;

typedef struct
{
	DxfColor color;
	long layer, ltype;                /* -1: none */
	int weight;                       /* hundredths of a millimetre */
	double ltscale;
} DxfPen;

typedef struct DxfFrame
{
	const struct DxfFrame *up;
	const DxfBlock *block;
	DxfMat m;
	DxfPen pen;                       /* of the block's insertion */
	int hidden;                       /* the layer of the insertion is off */
	int depth;
} DxfFrame;

typedef struct { double x0, y0, x1, y1; } DxfBox;

typedef struct DxfCanvas DxfCanvas;

typedef struct
{
	const Dxf *d;
	DxfCanvas *canvas;                /* NULL while the drawing is measured */
	DxfBox box, far_box;              /* what is drawn; where the endless lines start */
	double scale;                     /* pixels per unit, 0 while measuring */
	double steps;                     /* left before the drawing is cut short */
	unsigned int skipped;
	int defpoints;                    /* the layer that is never printed is drawn too */
	int failed;
	DxfBox *clip;                     /* while measuring */

	DxfPt *p;                         /* the path */
	size_t *starts;                   /* of its parts */
	unsigned char *closed;
	size_t np, cp, ns, cs, cc;
} DxfWalk;

/* the path is made of parts, each begun then given points */
void dxf_begin(DxfWalk *w, int closed);
void dxf_add(DxfWalk *w, const DxfMat *m, double x, double y, double z);
/* Both empty the path. */
void dxf_stroke(DxfWalk *w, const DxfPen *pen);
typedef enum { DXF_EVEN_ODD, DXF_UNION } DxfRule;
void dxf_fill(DxfWalk *w, const DxfColor *color, DxfRule rule);
/* In the colour of the background: what a WIPEOUT hides. */
void dxf_erase(DxfWalk *w);
/* Cuts what follows to the path, until the clip is given back. */
void *dxf_clip(DxfWalk *w);
void dxf_unclip(DxfWalk *w, void *clip);
void dxf_view(const DxfWalk *w, DxfBox *box);    /* the part of the plane in the picture */

void dxf_walk(DxfWalk *w, const DxfBlock *block);
DxfMat dxf_mul(const DxfMat *a, const DxfMat *b);
DxfMat dxf_move(double x, double y, double z);
DxfMat dxf_turn(double angle);                   /* degrees */
DxfMat dxf_plane(double normal[3]);
DxfMat dxf_ocs(const Dxf *d, const DxfEntity *e);
double dxf_scale_of(const DxfMat *m);
void dxf_aci(int number, DxfColor *c);
int dxf_raw_color(int raw, DxfColor *c);         /* 1 if it is a colour of its own */

/* To the last part of the path: an ellipse of centre c and half axes u and v,
 * between two angles (radians). */
void dxf_arc(DxfWalk *w, const DxfMat *m, const double c[3], const double u[3], const double v[3], double a0, double a1);

typedef struct { double x, y, w0, w1, bulge; } DxfVertex;
void dxf_polyline(DxfWalk *w, const DxfMat *m, const DxfVertex *v, size_t n, int closed, double z, const DxfPen *pen);
/* Draws what an unknown entity gives in place of itself; 0 if it gives nothing. */
int dxf_proxy(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen);

/* A text as it is, UTF-16 if wide, from the origin of m. */
void dxf_label(DxfWalk *w, const DxfMat *m, const DxfPen *pen, DxfStr s, int wide, double h, double width, double oblique);
/* TEXT, ATTRIB and ATTDEF; the text is under this code */
void dxf_text(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen, int code);
void dxf_mtext(DxfWalk *w, const DxfMat *m, const DxfEntity *e, const DxfPen *pen);

typedef struct
{
	const char *s; size_t len;        /* as it is in the file */
	long style;
	double height, width, spacing;    /* a width of 0: no wrapping */
	int attach;                       /* 1 to 9, from the top left */
	int columns; double column, gutter;
	double tall[16];                  /* of each column: 0, as high as its text */
	int back;                         /* 0, 1: back_color, 2: the background */
	DxfColor back_color;
	double back_scale;
} DxfParagraphs;
void dxf_paragraphs(DxfWalk *w, const DxfMat *m, const DxfPen *pen, const DxfParagraphs *t);

extern const unsigned char dxf_font_sans[], dxf_font_bold[], dxf_font_serif[], dxf_font_mono[];

#endif

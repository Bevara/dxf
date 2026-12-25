/*
 *			GPAC - Multimedia Framework C SDK
 *
 *  This file is part of GPAC / DXF drawing filter.
 *
 *  Takes a whole drawing and outputs it as one raw RGB frame, seen from above.
 *  The reader and the painter (dxf_*.c) have no GPAC dependency.
 */

#include <gpac/filters.h>
#include <gpac/constants.h>
#include <stdlib.h>
#include <string.h>

#include "dxf.h"

typedef struct
{
	GF_FilterPid *ipid, *opid;
} GF_DxfCtx;

static void dxfdec_set_size(GF_FilterPid *opid, u32 width, u32 height)
{
	gf_filter_pid_set_property(opid, GF_PROP_PID_WIDTH, &PROP_UINT(width));
	gf_filter_pid_set_property(opid, GF_PROP_PID_HEIGHT, &PROP_UINT(height));
	gf_filter_pid_set_property(opid, GF_PROP_PID_STRIDE, &PROP_UINT(width * 3));
}

static GF_Err dxfdec_configure_pid(GF_Filter *filter, GF_FilterPid *pid, Bool is_remove)
{
	GF_DxfCtx *ctx = (GF_DxfCtx *)gf_filter_get_udta(filter);

	if (is_remove)
	{
		if (ctx->opid)
		{
			gf_filter_pid_remove(ctx->opid);
			ctx->opid = NULL;
		}
		ctx->ipid = NULL;
		return GF_OK;
	}
	if (!gf_filter_pid_check_caps(pid))
		return GF_NOT_SUPPORTED;

	ctx->ipid = pid;
	gf_filter_pid_set_framing_mode(pid, GF_TRUE);

	if (!ctx->opid)
		ctx->opid = gf_filter_pid_new(filter);

	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_STREAM_TYPE, &PROP_UINT(GF_STREAM_VISUAL));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_CODECID, &PROP_UINT(GF_CODECID_RAW));
	gf_filter_pid_set_property(ctx->opid, GF_PROP_PID_PIXFMT, &PROP_UINT(GF_PIXEL_RGB));
	/* its real size is known once it is drawn: the graph is resolved from this one */
	dxfdec_set_size(ctx->opid, DXF_WIDTH, DXF_HEIGHT);

	return GF_OK;
}

static GF_Err dxfdec_error(int status)
{
	switch (status)
	{
	case DXF_ERR_MEMORY:
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[DxfDec] Not enough memory for this drawing\n"));
		return GF_OUT_OF_MEM;
	case DXF_ERR_EMPTY:
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[DxfDec] Nothing to draw in this file\n"));
		return GF_NOT_SUPPORTED;
	default:
		GF_LOG(GF_LOG_ERROR, GF_LOG_CODEC, ("[DxfDec] Not a DXF drawing, or a damaged one\n"));
		return GF_NON_COMPLIANT_BITSTREAM;
	}
}

static GF_Err dxfdec_process(GF_Filter *filter)
{
	GF_FilterPacket *pck, *dst_pck;
	const u8 *data;
	u8 *output;
	u32 size;
	DxfPicture pic;
	int status;
	GF_DxfCtx *ctx = (GF_DxfCtx *)gf_filter_get_udta(filter);

	pck = gf_filter_pid_get_packet(ctx->ipid);
	if (!pck)
	{
		if (gf_filter_pid_is_eos(ctx->ipid))
		{
			gf_filter_pid_set_eos(ctx->opid);
			return GF_EOS;
		}
		return GF_OK;
	}
	data = gf_filter_pck_get_data(pck, &size);
	if (!data)
	{
		gf_filter_pid_drop_packet(ctx->ipid);
		return GF_IO_ERR;
	}

	/* (a file is one picture) */
	status = dxf_draw(data, size, &pic);
	gf_filter_pid_drop_packet(ctx->ipid);
	if (status != DXF_OK)
		return dxfdec_error(status);

	if (pic.skipped || pic.partial)
		GF_LOG(GF_LOG_WARNING, GF_LOG_CODEC, ("[DxfDec] %u objects are of a kind this filter does not draw%s\n", pic.skipped, pic.partial ? "; the drawing is too large, some of it is left out" : ""));
	dxfdec_set_size(ctx->opid, (u32)pic.width, (u32)pic.height);

	dst_pck = gf_filter_pck_new_alloc(ctx->opid, (u32)pic.width * pic.height * 3, &output);
	if (!dst_pck)
	{
		free(pic.rgb);
		return GF_OUT_OF_MEM;
	}
	memcpy(output, pic.rgb, (size_t)pic.width * pic.height * 3);
	free(pic.rgb);

	gf_filter_pck_set_cts(dst_pck, 0);
	gf_filter_pck_set_sap(dst_pck, GF_FILTER_SAP_1);
	gf_filter_pck_send(dst_pck);

	gf_filter_pid_set_eos(ctx->opid);
	return GF_EOS;
}

/* Servers send drawings under many types, or none: the first bytes tell. */
static const char *dxfdec_probe_data(const u8 *data, u32 size, GF_FilterProbeScore *score)
{
	if (dxf_probe(data, size))
	{
		*score = GF_FPROBE_SUPPORTED;
		return "image/vnd.dxf";
	}
	*score = GF_FPROBE_NOT_SUPPORTED;
	return NULL;
}

static const GF_FilterCapability DxfDecCaps[] =
	{
		CAP_UINT(GF_CAPS_INPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_FILE),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_FILE_EXT, "dxf"),
		CAP_STRING(GF_CAPS_INPUT, GF_PROP_PID_MIME, "image/vnd.dxf"),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_STREAM_TYPE, GF_STREAM_VISUAL),
		CAP_UINT(GF_CAPS_OUTPUT, GF_PROP_PID_CODECID, GF_CODECID_RAW),
};

GF_FilterRegister DxfDecoderRegister = {
	.name = "dxfdec",
	GF_FS_SET_DESCRIPTION("DXF drawing decoder")
		GF_FS_SET_HELP("This filter draws DXF files, text or binary, as a picture seen from above.")
			.private_size = sizeof(GF_DxfCtx),
	SETCAPS(DxfDecCaps),
	.configure_pid = dxfdec_configure_pid,
	.process = dxfdec_process,
	.probe_data = dxfdec_probe_data,
};

const GF_FilterRegister *EMSCRIPTEN_KEEPALIVE dxfdec_register(GF_FilterSession *session)
{
	return &DxfDecoderRegister;
}

#include "filter_register.h"
__attribute__((constructor))
void register_dxfdec(void) {
    gf_filter_auto_register("dxfdec", dxfdec_register);
}

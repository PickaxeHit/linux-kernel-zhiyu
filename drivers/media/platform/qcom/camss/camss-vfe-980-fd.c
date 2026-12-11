// SPDX-License-Identifier: GPL-2.0
/*
 * SM8750 IFE2 FD pipeline configuration and IQ parameter programming.
 * Input: even SBGGR10 Bayer, VC0, single exposure in context 0.
 * Output: dynamic NV12 via MNDS23 + CRC13 + WM7/WM8.
 * IQ blocks: CC131 (3x3 CCM + WB in [G, B, R]), GLUT160 (64-entry MMIO DMI
 * gamma LUT with ping-pong bank switching), and CST120 (RGB->YUV).
 */
#include <linux/io.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "camss-vfe.h"

#define VFE980_CC131_CTX_CFG		0x65f4
#define VFE980_CC131_MODULE_CFG		0x6460
#define VFE980_CC131_COEFF_BASE		0x6468

#define VFE980_GLUT_DMI_CFG		0x6b08
#define VFE980_GLUT_DMI_LUT_CFG		0x6b0c
#define VFE980_GLUT_DMI_DATA		0x6b10
#define VFE980_GLUT_DMI_BANK_CFG	0x6b58
#define VFE980_GLUT_MOD_BANK_CFG	0x6b5c
#define VFE980_GLUT_MODULE_CFG		0x6b60
#define VFE980_GLUT_CTX_CFG		0x6cf4

#define VFE980_CST120_CTX_CFG		0x6ef4
#define VFE980_CST120_MODULE_CFG	0x6d60
#define VFE980_CST120_COEFF_BASE	0x6d68

struct vfe980_register {
	u16 offset;
	u32 value;
};

/*
 * Static single-context front-end profile. Dynamic geometry and IQ blocks
 * (CC131, GLUT160, CST120) are programmed separately.
 */
static const struct vfe980_register vfe980_fd_profile[] = {
	/* Common input and FD throttles. */
	{ 0x0024, 0 }, { 0x0048, 0 }, { 0x004c, 0 },
	/* Disable the separate comp/decomp bypass branch for FD-only capture. */
	{ 0x8ef4, 0 }, { 0x8d60, 0 },

	/* Fixed BGGR input phase, with unity defaults. */
	{ 0xdbf4, 0 }, { 0xda60, 0x100001 },
	{ 0xda68, 0xca }, { 0xda6c, 0x9c },
	{ 0xda70, 0x4620462 }, { 0xda74, 0x4620462 },
	{ 0xda78, 0x402 }, { 0xda7c, 0x401 },
	{ 0xda80, 0x401 }, { 0xda84, 0x401 },
	{ 0xda88, 0 }, { 0xda8c, 0 }, { 0xda90, 0 }, { 0xda94, 0 },
	{ 0xe1f4, 0 }, { 0xe060, 1 },
	{ 0xe068, 0x400 }, { 0xe06c, 0x400 }, { 0xe070, 0x400 },
	{ 0xe074, 0 }, { 0xe078, 0 }, { 0xe07c, 0 },
	{ 0xe080, 0 }, { 0xe084, 0 }, { 0xe088, 0 },

	/* BDS2 demosaic. */
	{ 0x78f4, 0 }, { 0x7760, 1 }, { 0x7794, 0x100 },
	{ 0x7768, 0 }, { 0x776c, 0 }, { 0x7770, 0 }, { 0x7774, 0 },
	{ 0x7778, 0 }, { 0x777c, 0 }, { 0x7780, 0 }, { 0x7784, 0 },
	{ 0x7788, 0 }, { 0x778c, 0 }, { 0x7790, 0 },
	{ 0x78a0, 0x4001 }, { 0x78a4, 0x80 }, { 0x78a8, 0x80 },
	{ 0x78ac, 0x66 }, { 0x78e4, 1 },

	/* FD comp/decomp. */
	{ 0x63f4, 0x400 }, { 0x6260, 9 },
	{ 0x6268, 0 }, { 0x626c, 0x400 }, { 0x6270, 0x4dc },
	{ 0x6274, 0x5b8 }, { 0x6278, 0x690 }, { 0x627c, 0x76c },
	{ 0x6280, 0x848 }, { 0x6284, 0x924 }, { 0x6288, 0x9fc },
	{ 0x628c, 0xad8 }, { 0x6290, 0xbb4 }, { 0x6294, 0xc90 },
	{ 0x6298, 0xd6c }, { 0x629c, 0xe44 }, { 0x62a0, 0xf20 },
	{ 0x62b4, 0 }, { 0x62b8, 0 }, { 0x62bc, 0x100 },
	{ 0x62c0, 0x17a }, { 0x62c4, 0x20c }, { 0x62c8, 0x2b2 },
	{ 0x62cc, 0x373 }, { 0x62d0, 0x44b }, { 0x62d4, 0x53b },
	{ 0x62d8, 0x63e }, { 0x62dc, 0x75d }, { 0x62e0, 0x893 },
	{ 0x62e4, 0x9e1 }, { 0x62e8, 0xb47 }, { 0x62ec, 0xcbe },
	{ 0x62f0, 0xe53 },
	{ 0x6300, 0x20000000 }, { 0x6304, 0x2a79237e }, { 0x6308, 0x3825312f },
	{ 0x630c, 0x22e93ed6 }, { 0x6310, 0x29bf265f }, { 0x6314, 0x30952d17 },
	{ 0x6318, 0x378e3413 }, { 0x631c, 0x3d6b3ae9 },
	{ 0x6334, 0xf000e }, { 0x6338, 0xe000e }, { 0x633c, 0xe000e },
	{ 0x6340, 0xd000e }, { 0x6344, 0xd000d }, { 0x6348, 0xd000d },
	{ 0x634c, 0xd000d }, { 0x6350, 0xd000d },

	/* Bypass GTM; GLUT160 is programmed via MMIO DMI. */
	{ 0x6660, 0 },

	/* MNDS23 and CRC13 static controls. */
	{ 0x6f60, 1 }, { 0x6f64, 0x600 },
	{ 0x6f70, 0 },
	{ 0x6f78, 0 }, { 0x6f7c, 0 }, { 0x6f80, 0 }, { 0x6f84, 0 },
	{ 0x7160, 1 }, { 0x7164, 0x600 },
	{ 0x7170, 0 },
	{ 0x7178, 0 }, { 0x717c, 0 }, { 0x7180, 0 }, { 0x7184, 0 },
	{ 0x7360, 0xe01 },
	{ 0x7370, 0 }, { 0x7374, 0x10 }, { 0x7378, 0 }, { 0x737c, 0 },
	{ 0x7380, 0 }, { 0x7384, 0 }, { 0x7388, 0xff },
	{ 0x738c, 0 }, { 0x7390, 0 }, { 0x7394, 0 },
	{ 0x7560, 0x3e01 },
	{ 0x7570, 0 }, { 0x7574, 0x10 }, { 0x7578, 0 }, { 0x757c, 0x10 },
	{ 0x7580, 0 }, { 0x7584, 0 }, { 0x7588, 0xff }, { 0x758c, 0xff },
	{ 0x7590, 0 }, { 0x7594, 0 },
};

/* Identity 3x3 CCM in Q8 (1.0 = 0x100, range -8.0..+7.996) in [G, B, R] order. */
static const u32 vfe980_fd_default_cc131[VFE980_FD_CC131_WORDS] = {
	0x00000100, 0x00000000,
	0x01000000, 0x00000000,
	0x00000000, 0x00000100,
	0x00000000, 0x00000000, 0x00000000, 0x00000001,
};

/*
 * 64-entry piecewise-linear sRGB (gamma 1/2.2) LUT for GLUT160:
 * [9:0]   = 10-bit unsigned base (0..1023)
 * [19:10] = 10-bit signed delta (next_base - base)
 */
static const u32 vfe980_fd_default_srgb_lut[VFE980_FD_GLUT_ENTRIES] = {
	0x26800, 0x0e89a, 0x0acd4, 0x08cff, 0x07d22, 0x07141, 0x0655d, 0x06176,
	0x0558e, 0x055a3, 0x04db8, 0x04dcb, 0x049de, 0x045f0, 0x04201, 0x04211,
	0x03e21, 0x03e30, 0x03a3f, 0x03a4d, 0x0365b, 0x03a68, 0x03276, 0x03682,
	0x0328f, 0x0329b, 0x032a7, 0x032b3, 0x02ebf, 0x02eca, 0x02ed5, 0x02ee0,
	0x02aeb, 0x02af5, 0x02eff, 0x02b0a, 0x02714, 0x02b1d, 0x02b27, 0x02731,
	0x02b3a, 0x02744, 0x0274d, 0x02756, 0x0275f, 0x02368, 0x02770, 0x02779,
	0x02382, 0x0238a, 0x02792, 0x0239b, 0x023a3, 0x023ab, 0x023b3, 0x023bb,
	0x023c3, 0x01fcb, 0x023d2, 0x01fda, 0x023e1, 0x01fe9, 0x023f0, 0x01ff8,
};

/* BT.601 10-bit full-range RGB([G, B, R]) -> YUV matrix. */
static const u32 vfe980_fd_default_cst120[VFE980_FD_CST120_WORDS] = {
	0x00750259, 0x00000132, 0x00000000, 0x00000000, 0x00000000, 0x000003ff,
	0x01fe1eae, 0x00001f54, 0x00000200, 0x00000000, 0x00000000, 0x000003ff,
	0x1fad1e55, 0x000001fe, 0x00000200, 0x00000000, 0x00000000, 0x000003ff,
};

void vfe980_fd_iq_init(struct vfe_device *vfe)
{
	struct vfe980_fd_iq *iq = &vfe->fd_iq;
	unsigned int ch;

	spin_lock_init(&iq->lock);
	iq->dirty = 0;
	iq->glut_enable = true;
	iq->glut_bank = 0;
	memcpy(iq->cc131, vfe980_fd_default_cc131, sizeof(iq->cc131));
	for (ch = 0; ch < 3; ch++)
		memcpy(iq->glut[ch], vfe980_fd_default_srgb_lut, sizeof(iq->glut[ch]));
	memcpy(iq->cst120, vfe980_fd_default_cst120, sizeof(iq->cst120));
}

static void vfe980_fd_write_iq_locked(struct vfe_device *vfe, u32 dirty,
				      bool ping_pong)
{
	struct vfe980_fd_iq *iq = &vfe->fd_iq;
	unsigned int i, ch;

	if (dirty & VFE980_FD_DIRTY_CC131) {
		if (!ping_pong) {
			writel(0x400, vfe->base + VFE980_CC131_CTX_CFG);
			writel(1, vfe->base + VFE980_CC131_MODULE_CFG);
		}
		for (i = 0; i < 3; i++) {
			u32 w0 = iq->cc131[i * 2];
			u32 w1 = iq->cc131[i * 2 + 1];

			if (iq->swap_rb) {
				u32 cg = w0 & 0xffff;
				u32 cb = (w0 >> 16) & 0xffff;
				u32 cr = w1 & 0xffff;

				w0 = cg | (cr << 16);
				w1 = cb;
			}
			writel(w0, vfe->base + VFE980_CC131_COEFF_BASE + (i * 2) * 4);
			writel(w1, vfe->base + VFE980_CC131_COEFF_BASE + (i * 2 + 1) * 4);
		}
		for (i = 6; i < VFE980_FD_CC131_WORDS; i++)
			writel(iq->cc131[i],
			       vfe->base + VFE980_CC131_COEFF_BASE + i * 4);
	}

	if (dirty & VFE980_FD_DIRTY_GLUT_LUT) {
		u8 bank = ping_pong ? (iq->glut_bank ^ 1) : 0;

		if (!ping_pong)
			writel(0x400, vfe->base + VFE980_GLUT_CTX_CFG);
		writel(bank, vfe->base + VFE980_GLUT_DMI_BANK_CFG);
		for (ch = 0; ch < 3; ch++) {
			writel(ch + 1, vfe->base + VFE980_GLUT_DMI_LUT_CFG);
			writel(0, vfe->base + VFE980_GLUT_DMI_CFG);
			for (i = 0; i < VFE980_FD_GLUT_ENTRIES; i++)
				writel(iq->glut[ch][i],
				       vfe->base + VFE980_GLUT_DMI_DATA);
		}
		writel(0, vfe->base + VFE980_GLUT_DMI_LUT_CFG);
		writel(bank, vfe->base + VFE980_GLUT_MOD_BANK_CFG);
		iq->glut_bank = bank;
	}

	if (dirty & VFE980_FD_DIRTY_GLUT_EN)
		writel(iq->glut_enable ? 1 : 0,
		       vfe->base + VFE980_GLUT_MODULE_CFG);

	if (dirty & VFE980_FD_DIRTY_CST120) {
		if (!ping_pong) {
			writel(0x400, vfe->base + VFE980_CST120_CTX_CFG);
			writel(1, vfe->base + VFE980_CST120_MODULE_CFG);
		}
		for (i = 0; i < VFE980_FD_CST120_WORDS; i++)
			writel(iq->cst120[i],
			       vfe->base + VFE980_CST120_COEFF_BASE + i * 4);
	}
}

static u32 vfe980_fd_phase(unsigned int input, unsigned int output)
{
	u64 step = DIV_ROUND_CLOSEST_ULL((u64)input << 21, output);
	u32 interp_reso;

	if (step <= (16ULL << 21))
		interp_reso = 3;
	else if (step <= (32ULL << 21))
		interp_reso = 2;
	else if (step <= (64ULL << 21))
		interp_reso = 1;
	else
		interp_reso = 0;

	return (interp_reso << 30) | (u32)(step & GENMASK(28, 0));
}

static void vfe980_fd_geometry(struct vfe_device *vfe,
			       unsigned int width_in, unsigned int height_in,
			       unsigned int width, unsigned int height)
{
	const u32 source_size = (width_in - 1) << 16 | (height_in - 1);

	/* MNDS supplies two extra samples on each side to the CRC. */
	writel(source_size, vfe->base + 0x6f68);
	writel(vfe980_fd_phase(width_in, width + 4), vfe->base + 0x6f6c);
	writel(vfe980_fd_phase(height_in, height), vfe->base + 0x6f74);
	writel(source_size, vfe->base + 0x7168);
	writel(vfe980_fd_phase(width_in, width / 2 + 2), vfe->base + 0x716c);
	writel(vfe980_fd_phase(height_in, height / 2), vfe->base + 0x7174);

	/* Inclusive CRC end coordinates, with one crop pixel per side for C. */
	writel(height - 1, vfe->base + 0x7368);
	writel(2U << 16 | (width + 1), vfe->base + 0x736c);
	writel(height / 2 - 1, vfe->base + 0x7568);
	writel(1U << 16 | (width / 2), vfe->base + 0x756c);
}

void vfe980_program_fd(struct vfe_device *vfe, u32 sink_code,
		       unsigned int in_width, unsigned int in_height,
		       unsigned int out_width, unsigned int out_height)
{
	bool is_rggb = sink_code == MEDIA_BUS_FMT_SRGGB10_1X10;
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe980_fd_profile); i++)
		writel(vfe980_fd_profile[i].value,
		       vfe->base + vfe980_fd_profile[i].offset);

	if (is_rggb) {
		writel(0xc9, vfe->base + 0xda68);
		writel(0xac, vfe->base + 0xda6c);
	}

	vfe980_fd_geometry(vfe, in_width, in_height, out_width, out_height);

	spin_lock_irqsave(&vfe->fd_iq.lock, flags);
	vfe->fd_iq.swap_rb = is_rggb;
	vfe->fd_iq.dirty = 0;
	vfe980_fd_write_iq_locked(vfe, VFE980_FD_DIRTY_ALL, false);
	spin_unlock_irqrestore(&vfe->fd_iq.lock, flags);
}

bool vfe980_fd_apply_pending_iq(struct vfe_device *vfe)
{
	unsigned long flags;
	u32 dirty;

	spin_lock_irqsave(&vfe->fd_iq.lock, flags);
	dirty = vfe->fd_iq.dirty;
	if (dirty) {
		vfe980_fd_write_iq_locked(vfe, dirty, true);
		vfe->fd_iq.dirty = 0;
	}
	spin_unlock_irqrestore(&vfe->fd_iq.lock, flags);

	return dirty != 0;
}

#define V4L2_CID_QCOM_IFE980_CC131		(V4L2_CID_USER_BASE + 0x1000)
#define V4L2_CID_QCOM_IFE980_GLUT160		(V4L2_CID_USER_BASE + 0x1001)
#define V4L2_CID_QCOM_IFE980_GLUT160_ENABLE	(V4L2_CID_USER_BASE + 0x1002)

static int vfe980_fd_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vfe_line *line = container_of(ctrl->handler, struct vfe_line, ctrls);
	struct vfe_device *vfe = to_vfe(line);
	struct vfe980_fd_iq *iq = &vfe->fd_iq;
	unsigned long flags;
	u32 gain_q8;

	spin_lock_irqsave(&iq->lock, flags);
	switch (ctrl->id) {
	case V4L2_CID_RED_BALANCE:
		gain_q8 = clamp_t(u32, (ctrl->val + 2) >> 2, 0, 2047);
		iq->cc131[5] = gain_q8;
		iq->cc131[9] = 1;
		iq->dirty |= VFE980_FD_DIRTY_CC131;
		break;
	case V4L2_CID_BLUE_BALANCE:
		gain_q8 = clamp_t(u32, (ctrl->val + 2) >> 2, 0, 2047);
		iq->cc131[2] = (iq->cc131[2] & 0x0000ffff) | (gain_q8 << 16);
		iq->cc131[9] = 1;
		iq->dirty |= VFE980_FD_DIRTY_CC131;
		break;
	case V4L2_CID_QCOM_IFE980_CC131:
		memcpy(iq->cc131, ctrl->p_new.p_u32, sizeof(iq->cc131));
		iq->dirty |= VFE980_FD_DIRTY_CC131;
		break;
	case V4L2_CID_QCOM_IFE980_GLUT160:
		memcpy(iq->glut, ctrl->p_new.p_u32, sizeof(iq->glut));
		iq->dirty |= VFE980_FD_DIRTY_GLUT_LUT;
		break;
	case V4L2_CID_QCOM_IFE980_GLUT160_ENABLE:
		iq->glut_enable = !!ctrl->val;
		iq->dirty |= VFE980_FD_DIRTY_GLUT_EN;
		break;
	default:
		spin_unlock_irqrestore(&iq->lock, flags);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&iq->lock, flags);

	return 0;
}

static const struct v4l2_ctrl_ops vfe980_fd_ctrl_ops = {
	.s_ctrl = vfe980_fd_s_ctrl,
};

static const struct v4l2_ctrl_config vfe980_fd_cc131_ctrl = {
	.ops = &vfe980_fd_ctrl_ops,
	.id = V4L2_CID_QCOM_IFE980_CC131,
	.name = "IFE980 CC131 Matrix",
	.type = V4L2_CTRL_TYPE_U32,
	.min = 0,
	.max = U32_MAX,
	.step = 1,
	.dims = { VFE980_FD_CC131_WORDS },
};

static const struct v4l2_ctrl_config vfe980_fd_glut160_ctrl = {
	.ops = &vfe980_fd_ctrl_ops,
	.id = V4L2_CID_QCOM_IFE980_GLUT160,
	.name = "IFE980 GLUT160 LUT",
	.type = V4L2_CTRL_TYPE_U32,
	.min = 0,
	.max = 0x000fffff,
	.step = 1,
	.dims = { 3, VFE980_FD_GLUT_ENTRIES },
};

static const struct v4l2_ctrl_config vfe980_fd_glut160_enable_ctrl = {
	.ops = &vfe980_fd_ctrl_ops,
	.id = V4L2_CID_QCOM_IFE980_GLUT160_ENABLE,
	.name = "IFE980 GLUT160 Enable",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 1,
};

int vfe980_fd_init_ctrls(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct v4l2_ctrl *cc131_ctrl, *glut_ctrl;
	int ret;

	ret = v4l2_ctrl_handler_init(&line->ctrls, 5);
	if (ret)
		return ret;

	v4l2_ctrl_new_std(&line->ctrls, &vfe980_fd_ctrl_ops,
			  V4L2_CID_RED_BALANCE, 0, 8191, 1, 1024);
	v4l2_ctrl_new_std(&line->ctrls, &vfe980_fd_ctrl_ops,
			  V4L2_CID_BLUE_BALANCE, 0, 8191, 1, 1024);
	cc131_ctrl = v4l2_ctrl_new_custom(&line->ctrls, &vfe980_fd_cc131_ctrl, NULL);
	glut_ctrl = v4l2_ctrl_new_custom(&line->ctrls, &vfe980_fd_glut160_ctrl, NULL);
	v4l2_ctrl_new_custom(&line->ctrls, &vfe980_fd_glut160_enable_ctrl, NULL);

	if (line->ctrls.error) {
		ret = line->ctrls.error;
		v4l2_ctrl_handler_free(&line->ctrls);
		return ret;
	}

	if (cc131_ctrl)
		memcpy(cc131_ctrl->p_cur.p_u32, vfe->fd_iq.cc131,
		       sizeof(vfe->fd_iq.cc131));
	if (glut_ctrl)
		memcpy(glut_ctrl->p_cur.p_u32, vfe->fd_iq.glut,
		       sizeof(vfe->fd_iq.glut));

	line->subdev.ctrl_handler = &line->ctrls;
	return 0;
}

void vfe980_fd_free_ctrls(struct vfe_line *line)
{
	v4l2_ctrl_handler_free(&line->ctrls);
	line->subdev.ctrl_handler = NULL;
}

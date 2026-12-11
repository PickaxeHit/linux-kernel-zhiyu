// SPDX-License-Identifier: GPL-2.0
/*
 * Fixed SM8750 IFE2 FD profile for the TB378FC OV13B10.
 * Input: 4208x3120 SBGGR10, VC0, one exposure in context 0.
 * Output: 640x480 or 1280x960 NV12. No sensor or per-frame statistics configuration.
 */
#include <linux/io.h>

#include "camss-vfe.h"

struct vfe980_register {
	u16 offset;
	u32 value;
};

/*
 * Single-context parameters for both sizes. Program the geometry separately.
 */
static const struct vfe980_register vfe980_fd_profile[] = {
	/* Common input and FD throttles. */
	{ 0x0024, 0 }, { 0x0048, 0 }, { 0x004c, 0 },
	/* Disable the separate comp/decomp bypass branch for FD-only capture. */
	{ 0x8ef4, 0 }, { 0x8d60, 0 },

	/* Fixed BGGR input phase, with unity white balance. */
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

	/* FD comp/decomp and identity CCM. */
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
	{ 0x65f4, 0x400 }, { 0x6460, 1 },
	{ 0x6468, 0x80 }, { 0x646c, 0 }, { 0x6470, 0x800000 },
	{ 0x6474, 0 }, { 0x6478, 0 }, { 0x647c, 0x80 },
	{ 0x6480, 0 }, { 0x6484, 0 }, { 0x6488, 0 }, { 0x648c, 0 },

	/* Bypass GTM and gamma for the initial linear capture. */
	{ 0x6660, 0 }, { 0x6cf4, 0x400 }, { 0x6b60, 0 },

	/* CST120. */
	{ 0x6ef4, 0x400 }, { 0x6d60, 1 },
	{ 0x6d68, 0x750259 }, { 0x6d6c, 0x132 },
	{ 0x6d70, 0 }, { 0x6d74, 0 }, { 0x6d78, 0 }, { 0x6d7c, 0x3ff },
	{ 0x6d80, 0x1fe1eae }, { 0x6d84, 0x1f54 }, { 0x6d88, 0x200 },
	{ 0x6d8c, 0 }, { 0x6d90, 0 }, { 0x6d94, 0x3ff },
	{ 0x6d98, 0x1fad1e55 }, { 0x6d9c, 0x1fe }, { 0x6da0, 0x200 },
	{ 0x6da4, 0 }, { 0x6da8, 0 }, { 0x6dac, 0x3ff },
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

void vfe980_program_fd(struct vfe_device *vfe, unsigned int in_width,
		       unsigned int in_height, unsigned int out_width,
		       unsigned int out_height)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe980_fd_profile); i++)
		writel(vfe980_fd_profile[i].value,
		       vfe->base + vfe980_fd_profile[i].offset);

	vfe980_fd_geometry(vfe, in_width, in_height, out_width, out_height);
}

// SPDX-License-Identifier: GPL-2.0-only
/*
 * OmniVision OV9234 Monochrome / IR CMOS Image Sensor Driver
 *
 * Target Kernel: Linux 6.12+ / 7.x
 * Architecture: V4L2 Subdevice + Media Controller API (active subdev state)
 *               + MIPI CCI regmap helpers (v4l2-cci)
 * Datasheet Reference: OV9234 Rev 2.01 (May 2017)
 */

#include <linux/acpi.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>

#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define OV9234_DRIVER_NAME			"ov9234"

/* External Master Clock (XVCLK: 6 MHz to 27 MHz; 19.2 MHz on Intel IPU6, 24 MHz typ) */
#define OV9234_XVCLK_MIN_HZ			6000000UL
#define OV9234_XVCLK_MAX_HZ			27000000UL

/* Internal Clock & MIPI Link Rates */
#define OV9234_VCO_TARGET_HZ			720000000ULL /* 720 MHz VCO */
#define OV9234_PLL_PRE_DIV_REG			0x02         /* Pre-PLL divider = /2 */
#define OV9234_PLL_PRE_DIV_FACTOR		2U
#define OV9234_LINK_FREQ_360MBPS		180000000ULL /* 360 Mbps DDR */
#define OV9234_SYS_PIXEL_RATE_HZ		36000000ULL  /* 36 MHz SYS_CLK timing domain */

/* Power-up / Power-down XVCLK cycle constraints */
#define OV9234_PWRUP_MIN_XVCLK_CYCLES		8192U
#define OV9234_PWRUP_MIN_DELAY_US		1000U
#define OV9234_PWRDN_MIN_XVCLK_CYCLES		512U
#define OV9234_SW_RESET_DELAY_US		1000U
#define OV9234_AUTOSUSPEND_DELAY_MS		1000

/* Physical Pixel Array Geometry (1296 x 736 total; 8-px dummy border on all sides) */
#define OV9234_NATIVE_WIDTH			1296U
#define OV9234_NATIVE_HEIGHT			736U
#define OV9234_ACTIVE_START_LEFT		8U
#define OV9234_ACTIVE_START_TOP			8U
#define OV9234_ACTIVE_WIDTH			1280U
#define OV9234_ACTIVE_HEIGHT			720U

/* 6.1 General Status & System Control Registers */
#define OV9234_REG_MODE_SELECT			CCI_REG8(0x0100)
#define OV9234_MODE_STANDBY			0x00
#define OV9234_MODE_STREAMING			BIT(0)

#define OV9234_REG_SOFTWARE_RESET		CCI_REG8(0x0103)
#define OV9234_SW_RESET_TRIG			BIT(0)

#define OV9234_REG_FAST_STANDBY_CTRL		CCI_REG8(0x0106)
#define OV9234_REG_CCI_ADDRESS_PGM_ID		CCI_REG8(0x0107)

/* 6.3 I/O & Chip Identification Registers */
#define OV9234_REG_PCLK_HREF_VSYNC_OEN		CCI_REG8(0x3001)
#define OV9234_REG_GPIO_OEN			CCI_REG8(0x3002)
#define OV9234_REG_PAD_DRIVE_CAP		CCI_REG8(0x3009)
#define OV9234_REG_CHIP_ID			CCI_REG16(0x300a)
#define OV9234_CHIP_ID				0x9734 /* Shared silicon ID with OV9734 */

#define OV9234_REG_PLL_PCLK_DIV			CCI_REG8(0x301e)
#define OV9234_REG_CHIP_REVISION		CCI_REG8(0x302a)
#define OV9234_CHIP_REV_A0			0xa0

#define OV9234_REG_PLL_DAC_SA1_DIV		CCI_REG8(0x3030)
#define OV9234_REG_SCCB_CTRL			CCI_REG8(0x3031)

/* 6.4 Clock & PLL Configuration Registers */
#define OV9234_REG_PRE_PLL_CLK_DIV		CCI_REG8(0x3080)
#define OV9234_REG_PLL_MULTIPLIER		CCI_REG8(0x3081)
#define OV9234_REG_VT_SYS_CLK_DIV		CCI_REG8(0x3082)
#define OV9234_REG_VT_PIXEL_CLK_DIV		CCI_REG8(0x3083)
#define OV9234_REG_PLL_DAC_DIV			CCI_REG8(0x3084)
#define OV9234_REG_PLL_MIPI_DIV			CCI_REG8(0x3089)
#define OV9234_REG_PLL_PHY_DIV			CCI_REG8(0x308a)
#define OV9234_REG_PLL_SLEEP_CTRL		CCI_REG8(0x308b)
#define OV9234_PLL_SLEEP_GATE			BIT(0)
#define OV9234_REG_SYS_CLK_DIV			CCI_REG8(0x3103)

/* 2.11 Group Write Atomic Update Control */
#define OV9234_REG_GROUP_ACCESS			CCI_REG8(0x3208)
#define OV9234_GROUP_HOLD_START_G0		0x00
#define OV9234_GROUP_HOLD_END_G0		0x10
#define OV9234_GROUP_LAUNCH_G0			0xa0

/* 6.10 AEC / AGC Control Registers */
#define OV9234_REG_EXPOSURE			CCI_REG24(0x3500) /* 20-bit Q16.4 */
#define OV9234_REG_AEC_MANUAL			CCI_REG8(0x3503)
#define OV9234_AEC_MANUAL_EN			BIT(0)
#define OV9234_AGC_MANUAL_EN			BIT(1)
#define OV9234_VTS_MANUAL_EN			BIT(3)
#define OV9234_GAIN_DELAY_EN			BIT(4)
#define OV9234_GAIN_DELAY_1FRAME		BIT(5)

#define OV9234_REG_AEC_CTRL_9			CCI_REG8(0x3509)
#define OV9234_REG_ANALOG_GAIN			CCI_REG16(0x350a) /* 10-bit Q6.4 */

/* Exposure & Gain Constraints */
#define OV9234_EXPO_MIN_LINES			4U
#define OV9234_EXPO_MARGIN_LINES		4U
#define OV9234_EXPO_DEFAULT_LINES		512U
#define OV9234_EXPO_Q16_4_SHIFT			4U
#define OV9234_EXPO_MASK			GENMASK(19, 0)

#define OV9234_ANA_GAIN_MIN			0x010 /* 1.0x gain in Q6.4 (16) */
#define OV9234_ANA_GAIN_MAX			0x0f8 /* 15.5x gain in Q6.4 (248) */
#define OV9234_ANA_GAIN_STEP			1U
#define OV9234_ANA_GAIN_DEFAULT			0x010
#define OV9234_ANA_GAIN_MASK			GENMASK(9, 0)

/* 6.6 Output Format & Standby Power Control */
#define OV9234_REG_FMT_CTRL			CCI_REG8(0x3654)
#define OV9234_FMT_CTRL_RAW8_SEL		BIT(5) /* 0: RAW10, 1: RAW8 */
#define OV9234_FMT_CTRL_DEFAULT			0x10

#define OV9234_REG_STANDBY_PWR_58		CCI_REG8(0x3658)
#define OV9234_REG_STANDBY_PWR_59		CCI_REG8(0x3659)
#define OV9234_REG_STANDBY_PWR_5A		CCI_REG8(0x365a)

/* Binning Control */
#define OV9234_REG_BIN_AVG			CCI_REG8(0x37c0)
#define OV9234_BIN_AVG_ENABLE			BIT(2) /* 0: Sum, 1: Average */
#define OV9234_BIN_AVG_DEFAULT			0x07

/* 6.9 Frame Timing & Windowing Registers */
#define OV9234_REG_X_ADDR_START			CCI_REG16(0x3800)
#define OV9234_REG_Y_ADDR_START			CCI_REG16(0x3802)
#define OV9234_REG_X_ADDR_END			CCI_REG16(0x3804)
#define OV9234_REG_Y_ADDR_END			CCI_REG16(0x3806)
#define OV9234_REG_X_OUTPUT_SIZE		CCI_REG16(0x3808)
#define OV9234_REG_Y_OUTPUT_SIZE		CCI_REG16(0x380a)
#define OV9234_REG_HTS				CCI_REG16(0x380c)
#define OV9234_REG_VTS				CCI_REG16(0x380e)
#define OV9234_REG_ISP_X_WIN			CCI_REG16(0x3810)
#define OV9234_REG_ISP_Y_WIN			CCI_REG16(0x3812)

#define OV9234_VTS_MAX				0x7fff

/* Orientation & Binning Registers */
#define OV9234_REG_FORMAT0_ORIENTATION		CCI_REG8(0x3820)
#define OV9234_ORIENT_VBIN_EN			BIT(0)
#define OV9234_ORIENT_HBIN_EN			BIT(1)
#define OV9234_ORIENT_VFLIP_EN			BIT(2)
#define OV9234_ORIENT_HMIRROR_EN		BIT(3)
#define OV9234_ORIENT_BLC_FLIP_EN		BIT(4) /* Must match BIT(2) vflip */

#define OV9234_REG_FORMAT1_SUBSAMPLING		CCI_REG8(0x3821)
#define OV9234_SUB_FULL				0x00
#define OV9234_SUB_HSUB2_VSUB2			0x05 /* hsub=01, vsub=01 */

/* 6.11 Black Level Calibration (BLC) & 6.13 MIPI Control */
#define OV9234_REG_BLC_CTRL_00			CCI_REG8(0x4000)
#define OV9234_REG_BLC_CTRL_01			CCI_REG8(0x4001)
#define OV9234_REG_BLC_TARGET			CCI_REG16(0x4002)

#define OV9234_REG_FRAME_COUNT			CCI_REG8(0x4a00)
#define OV9234_REG_MIPI_CTRL00			CCI_REG8(0x4800)
#define OV9234_MIPI_CTRL00_DEFAULT		0x00
#define OV9234_MIPI_GATE_SC_EN			BIT(5) /* Non-continuous clock lane */

/* 6.14 & 6.15 ISP, DPC & Test Pattern Control */
#define OV9234_REG_ISP_CTRL00			CCI_REG8(0x5000)
#define OV9234_ISP_CTRL00_DEFAULT		0x2f

#define OV9234_REG_PRE_ISP_CTRL0		CCI_REG8(0x5080)
#define OV9234_TEST_PATTERN_EN			BIT(7)
#define OV9234_TEST_PATTERN_STYLE_MASK		GENMASK(3, 2)

#define OV9234_REG_DPC_CTRL00			CCI_REG8(0x5780)

struct ov9234_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_def;
	u32 vts_min;
	struct v4l2_rect crop;
	bool binning_enabled;
	const struct cci_reg_sequence *reg_list;
	unsigned int num_regs;
};

/*
 * Common PLL clock-tree branch dividers (from 720 MHz VCO -> 360 Mbps MIPI /
 * 36 MHz SYS_CLK). Pre-PLL divider (0x3080) and multiplier (0x3081) are
 * programmed dynamically from the actual XVCLK rate (19.2 MHz -> x75,
 * 24 MHz -> x60).
 */
static const struct cci_reg_sequence ov9234_pll_common_regs[] = {
	{ CCI_REG8(0x3030), 0x19 }, /* PLL_DAC_SA1_DIV */
	{ CCI_REG8(0x3082), 0x04 }, /* VT_SYS_CLK_DIV: /(1 + 4) = /5 */
	{ CCI_REG8(0x3083), 0x00 }, /* VT_PIXEL_CLK_DIV */
	{ CCI_REG8(0x3084), 0x02 }, /* PLL_DAC_DIV */
	{ CCI_REG8(0x3085), 0x01 }, /* PLL loop / CP config */
	{ CCI_REG8(0x3086), 0x01 }, /* PLL loop / CP config */
	{ CCI_REG8(0x3089), 0x01 }, /* PLL_MIPI_DIV: /(1 + 1) = /2 -> 360 Mbps */
	{ CCI_REG8(0x308a), 0x00 }, /* PLL_PHY_DIV */
	{ CCI_REG8(0x301e), 0x15 }, /* PLL_PCLK_DIV */
	{ CCI_REG8(0x3103), 0x01 }, /* SYS_CLK_DIV */
};

/*
 * Silicon initialization sequence shared with the OV9734 (Chip ID 0x9734):
 * analog bias & readout timing (0x36xx/0x37xx), OTP/array defaults (0x3dxx),
 * VFIFO/formatter (0x43xx/0x46xx/0x4fxx), MIPI D-PHY timing (0x48xx),
 * BLC, unity MWB gain, and DPC.
 */
static const struct cci_reg_sequence ov9234_common_init_regs[] = {
	{ CCI_REG8(0x3001), 0x00 },
	{ CCI_REG8(0x3002), 0x00 },
	{ CCI_REG8(0x3007), 0x00 },
	{ CCI_REG8(0x3010), 0x00 },
	{ CCI_REG8(0x3011), 0x08 },
	{ CCI_REG8(0x3014), 0x22 },
	{ CCI_REG8(0x3600), 0x55 },
	{ CCI_REG8(0x3601), 0x02 },
	{ CCI_REG8(0x3605), 0x22 },
	{ CCI_REG8(0x3611), 0xe7 },
	{ CCI_REG8(0x3654), 0x10 },
	{ CCI_REG8(0x3655), 0x77 },
	{ CCI_REG8(0x3656), 0x77 },
	{ CCI_REG8(0x3657), 0x07 },
	{ CCI_REG8(0x3658), 0x22 }, /* Active analog power config (do not zero!) */
	{ CCI_REG8(0x3659), 0x22 },
	{ CCI_REG8(0x365a), 0x02 },
	{ CCI_REG8(0x3784), 0x05 },
	{ CCI_REG8(0x3785), 0x55 },
	{ CCI_REG8(0x3816), 0x00 },
	{ CCI_REG8(0x3817), 0x00 },
	{ CCI_REG8(0x3818), 0x00 },
	{ CCI_REG8(0x3819), 0x04 },
	{ CCI_REG8(0x382c), 0x06 },
	{ OV9234_REG_AEC_MANUAL, OV9234_AEC_MANUAL_EN | OV9234_AGC_MANUAL_EN },
	{ CCI_REG8(0x3504), 0x00 },
	{ CCI_REG8(0x3505), 0x00 },
	{ OV9234_REG_AEC_CTRL_9, 0x10 },
	{ CCI_REG8(0x3d00), 0x00 },
	{ CCI_REG8(0x3d01), 0x00 },
	{ CCI_REG8(0x3d02), 0x00 },
	{ CCI_REG8(0x3d03), 0x00 },
	{ CCI_REG8(0x3d04), 0x00 },
	{ CCI_REG8(0x3d05), 0x00 },
	{ CCI_REG8(0x3d06), 0x00 },
	{ CCI_REG8(0x3d07), 0x00 },
	{ CCI_REG8(0x3d08), 0x00 },
	{ CCI_REG8(0x3d09), 0x00 },
	{ CCI_REG8(0x3d0a), 0x00 },
	{ CCI_REG8(0x3d0b), 0x00 },
	{ CCI_REG8(0x3d0c), 0x00 },
	{ CCI_REG8(0x3d0d), 0x00 },
	{ CCI_REG8(0x3d0e), 0x00 },
	{ CCI_REG8(0x3d0f), 0x00 },
	{ CCI_REG8(0x3d80), 0x00 },
	{ CCI_REG8(0x3d81), 0x00 },
	{ CCI_REG8(0x3d82), 0x38 },
	{ CCI_REG8(0x3d83), 0xa4 },
	{ CCI_REG8(0x3d84), 0x00 },
	{ CCI_REG8(0x3d85), 0x00 },
	{ CCI_REG8(0x3d86), 0x1f },
	{ CCI_REG8(0x3d87), 0x03 },
	{ CCI_REG8(0x3d8b), 0x00 },
	{ CCI_REG8(0x3d8f), 0x00 },
	{ OV9234_REG_BLC_CTRL_00, 0xc1 },
	{ OV9234_REG_BLC_CTRL_01, 0xe0 },
	{ OV9234_REG_BLC_TARGET,  0x0010 },
	{ CCI_REG8(0x4009), 0x0b },
	{ CCI_REG8(0x4300), 0x03 },
	{ CCI_REG8(0x4301), 0xff },
	{ CCI_REG8(0x4304), 0x00 },
	{ CCI_REG8(0x4305), 0x00 },
	{ CCI_REG8(0x4309), 0x00 },
	{ CCI_REG8(0x4600), 0x00 },
	{ CCI_REG8(0x4601), 0x80 },
	{ CCI_REG8(0x4805), 0x00 },
	{ CCI_REG8(0x4821), 0x50 }, /* CLK_POST_MIN */
	{ CCI_REG8(0x4823), 0x50 }, /* CLK_TRAIL_MIN */
	{ CCI_REG8(0x4837), 0x2d }, /* PCLK_PERIOD for 360 Mbps */
	{ CCI_REG8(0x4a00), 0x00 },
	{ CCI_REG8(0x4f00), 0x80 },
	{ CCI_REG8(0x4f01), 0x10 },
	{ CCI_REG8(0x4f02), 0x00 },
	{ CCI_REG8(0x4f03), 0x00 },
	{ CCI_REG8(0x4f04), 0x00 },
	{ CCI_REG8(0x4f05), 0x00 },
	{ CCI_REG8(0x4f06), 0x00 },
	{ CCI_REG8(0x4f07), 0x00 },
	{ CCI_REG8(0x4f08), 0x00 },
	{ CCI_REG8(0x4f09), 0x00 },
	{ OV9234_REG_ISP_CTRL00, 0x2f },
	{ CCI_REG8(0x500c), 0x00 },
	{ CCI_REG8(0x500d), 0x00 },
	{ CCI_REG8(0x500e), 0x00 },
	{ CCI_REG8(0x500f), 0x00 },
	{ CCI_REG8(0x5010), 0x00 },
	{ CCI_REG8(0x5011), 0x00 },
	{ CCI_REG8(0x5012), 0x00 },
	{ CCI_REG8(0x5013), 0x00 },
	{ CCI_REG8(0x5014), 0x00 },
	{ CCI_REG8(0x5015), 0x00 },
	{ CCI_REG8(0x5016), 0x00 },
	{ CCI_REG8(0x5017), 0x00 },
	{ CCI_REG16(0x5180), 0x0100 }, /* MWB R gain = 1.0x */
	{ CCI_REG16(0x5182), 0x0100 }, /* MWB G gain = 1.0x */
	{ CCI_REG16(0x5184), 0x0100 }, /* MWB B gain = 1.0x */
	{ CCI_REG8(0x5708), 0x06 },
	{ CCI_REG8(0x5780), 0x3e },
	{ CCI_REG8(0x5781), 0x0f },
	{ CCI_REG8(0x5782), 0x44 },
	{ CCI_REG8(0x5783), 0x02 },
	{ CCI_REG8(0x5784), 0x01 },
	{ CCI_REG8(0x5785), 0x01 },
	{ CCI_REG8(0x5786), 0x00 },
	{ CCI_REG8(0x5787), 0x04 },
	{ CCI_REG8(0x5788), 0x02 },
	{ CCI_REG8(0x5789), 0x0f },
	{ CCI_REG8(0x578a), 0xfd },
	{ CCI_REG8(0x578b), 0xf5 },
	{ CCI_REG8(0x578c), 0xf5 },
	{ CCI_REG8(0x578d), 0x03 },
	{ CCI_REG8(0x578e), 0x08 },
	{ CCI_REG8(0x578f), 0x0c },
	{ CCI_REG8(0x5790), 0x08 },
	{ CCI_REG8(0x5791), 0x04 },
	{ CCI_REG8(0x5792), 0x00 },
	{ CCI_REG8(0x5793), 0x52 },
	{ CCI_REG8(0x5794), 0xa3 },
	{ OV9234_REG_ISP_CTRL00, 0x3f },
};

/* Mode 0: 720p (1280x720) @ 30 fps full resolution readout (1288x728 array) */
static const struct cci_reg_sequence ov9234_mode_720p_30fps_regs[] = {
	{ OV9234_REG_X_ADDR_START,        4 },
	{ OV9234_REG_Y_ADDR_START,        4 },
	{ OV9234_REG_X_ADDR_END,          1291 }, /* 1288 width */
	{ OV9234_REG_Y_ADDR_END,          731 },  /* 728 height */
	{ OV9234_REG_X_OUTPUT_SIZE,       1280 },
	{ OV9234_REG_Y_OUTPUT_SIZE,       720 },
	{ OV9234_REG_HTS,                 1478 },
	{ OV9234_REG_VTS,                 802 },
	{ OV9234_REG_ISP_X_WIN,           4 },
	{ OV9234_REG_ISP_Y_WIN,           4 },
	{ OV9234_REG_BIN_AVG,             OV9234_BIN_AVG_DEFAULT },
	{ OV9234_REG_FORMAT1_SUBSAMPLING, OV9234_SUB_FULL },
};

/* Mode 1: VGA (640x480) @ 45 fps center crop (648x488 array readout) */
static const struct cci_reg_sequence ov9234_mode_vga_45fps_regs[] = {
	{ OV9234_REG_X_ADDR_START,        324 },
	{ OV9234_REG_Y_ADDR_START,        124 },
	{ OV9234_REG_X_ADDR_END,          971 },  /* 648 width */
	{ OV9234_REG_Y_ADDR_END,          611 },  /* 488 height */
	{ OV9234_REG_X_OUTPUT_SIZE,       640 },
	{ OV9234_REG_Y_OUTPUT_SIZE,       480 },
	{ OV9234_REG_HTS,                 1478 },
	{ OV9234_REG_VTS,                 541 },  /* ~45 fps at 36 MHz */
	{ OV9234_REG_ISP_X_WIN,           4 },
	{ OV9234_REG_ISP_Y_WIN,           4 },
	{ OV9234_REG_BIN_AVG,             OV9234_BIN_AVG_DEFAULT },
	{ OV9234_REG_FORMAT1_SUBSAMPLING, OV9234_SUB_FULL },
};

/*
 * Mode 2: 360p (640x360) @ 60 fps 2x2 B&W binning (644x364 post-bin readout)
 * Horizontal neighbor pixel averaging + vertical neighbor subsampling.
 */
static const struct cci_reg_sequence ov9234_mode_360p_60fps_regs[] = {
	{ OV9234_REG_X_ADDR_START,        4 },
	{ OV9234_REG_Y_ADDR_START,        4 },
	{ OV9234_REG_X_ADDR_END,          1291 },
	{ OV9234_REG_Y_ADDR_END,          731 },
	{ OV9234_REG_X_OUTPUT_SIZE,       640 },
	{ OV9234_REG_Y_OUTPUT_SIZE,       360 },
	{ OV9234_REG_HTS,                 1478 },
	{ OV9234_REG_VTS,                 406 },  /* ~60 fps at 36 MHz */
	{ OV9234_REG_ISP_X_WIN,           2 },    /* 644 -> 640 */
	{ OV9234_REG_ISP_Y_WIN,           2 },    /* 364 -> 360 */
	{ OV9234_REG_BIN_AVG,             OV9234_BIN_AVG_DEFAULT | OV9234_BIN_AVG_ENABLE },
	{ OV9234_REG_FORMAT1_SUBSAMPLING, OV9234_SUB_HSUB2_VSUB2 },
};

static const struct ov9234_mode ov9234_supported_modes[] = {
	{
		/* 720p 30fps Full Resolution Readout */
		.width = 1280,
		.height = 720,
		.hts = 1478,
		.vts_def = 802,
		.vts_min = 720 + 20,
		.crop = {
			.left = OV9234_ACTIVE_START_LEFT,
			.top = OV9234_ACTIVE_START_TOP,
			.width = 1280,
			.height = 720,
		},
		.binning_enabled = false,
		.reg_list = ov9234_mode_720p_30fps_regs,
		.num_regs = ARRAY_SIZE(ov9234_mode_720p_30fps_regs),
	},
	{
		/* VGA 45fps Center Crop */
		.width = 640,
		.height = 480,
		.hts = 1478,
		.vts_def = 541,
		.vts_min = 480 + 20,
		.crop = {
			.left = 328,
			.top = 128,
			.width = 640,
			.height = 480,
		},
		.binning_enabled = false,
		.reg_list = ov9234_mode_vga_45fps_regs,
		.num_regs = ARRAY_SIZE(ov9234_mode_vga_45fps_regs),
	},
	{
		/* 360p 60fps 2x2 B&W Binning */
		.width = 640,
		.height = 360,
		.hts = 1478,
		.vts_def = 406,
		.vts_min = 360 + 20,
		.crop = {
			.left = OV9234_ACTIVE_START_LEFT,
			.top = OV9234_ACTIVE_START_TOP,
			.width = 1280,
			.height = 720,
		},
		.binning_enabled = true,
		.reg_list = ov9234_mode_360p_60fps_regs,
		.num_regs = ARRAY_SIZE(ov9234_mode_360p_60fps_regs),
	},
};

static const u32 ov9234_mbus_codes[] = {
	MEDIA_BUS_FMT_Y10_1X10, /* 10-bit monochrome / IR (0x3654[5] = 0) */
	MEDIA_BUS_FMT_Y8_1X8,   /* 8-bit monochrome / IR (0x3654[5] = 1) */
};

static const s64 ov9234_link_freq_menu[] = {
	OV9234_LINK_FREQ_360MBPS,
};

static const char * const ov9234_test_pattern_menu[] = {
	"Disabled",
	"Standard Bar (Type 1)",
	"Top-Bottom Darker Bar (Type 2)",
	"Right-Left Darker Bar (Type 3)",
	"Bottom-Top Darker Bar (Type 4)",
};

struct ov9234 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xvclk;
	u32 xvclk_freq;
	u8 pll_mult;
	unsigned long link_freq_bitmap;
	bool noncontinuous_clock;

	/*
	 * Power supplies: AVDD (2.8V) and DOVDD (1.8V) may ramp in any order,
	 * whereas DVDD (1.2V) must ramp up AFTER AVDD/DOVDD and ramp down
	 * BEFORE AVDD/DOVDD.
	 */
	struct regulator_bulk_data io_analog_supplies[2];
	struct regulator *dvdd_supply;

	/*
	 * On DT, XSHUTDN is exposed as "reset". On Intel ACPI (INT3472),
	 * firmware may classify XSHUTDN as either "reset" or "powerdown".
	 */
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure_ctrl;
	struct v4l2_ctrl *again_ctrl;
	struct {
		/* Clustered hflip/vflip controls written atomically to 0x3820 */
		struct v4l2_ctrl *hflip_ctrl;
		struct v4l2_ctrl *vflip_ctrl;
	};
	struct v4l2_ctrl *vblank_ctrl;
	struct v4l2_ctrl *hblank_ctrl;
	struct v4l2_ctrl *pixel_rate_ctrl;
	struct v4l2_ctrl *link_freq_ctrl;

	const struct ov9234_mode *cur_mode;
	bool identified;
	bool streaming;
};

static inline struct ov9234 *to_ov9234(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov9234, sd);
}

/*
 * Group Write Atomic Update Helper (Register 0x3208)
 * Buffers writes in sensor SRAM and latches them at the next frame boundary
 * when streaming. Always closes group hold on error to prevent SRAM overflow.
 */
static int ov9234_write_grouped(struct ov9234 *ov9234, u32 reg, u64 val)
{
	int ret, end_ret = 0;

	if (!ov9234->streaming)
		return cci_write(ov9234->regmap, reg, val, NULL);

	ret = cci_write(ov9234->regmap, OV9234_REG_GROUP_ACCESS,
			OV9234_GROUP_HOLD_START_G0, NULL);
	if (ret)
		return ret;

	ret = cci_write(ov9234->regmap, reg, val, NULL);

	cci_write(ov9234->regmap, OV9234_REG_GROUP_ACCESS,
		  OV9234_GROUP_HOLD_END_G0, &end_ret);
	if (!ret)
		cci_write(ov9234->regmap, OV9234_REG_GROUP_ACCESS,
			  OV9234_GROUP_LAUNCH_G0, &end_ret);

	return ret ? ret : end_ret;
}

/*
 * Control Primitives
 */
static int ov9234_set_exposure(struct ov9234 *ov9234, u32 exposure_lines)
{
	/*
	 * Exposure is encoded in Q16.4 fixed-point format across 0x3500..0x3502:
	 *   reg_20bit = exposure_lines << 4
	 */
	u32 reg_20bit = (exposure_lines << OV9234_EXPO_Q16_4_SHIFT) & OV9234_EXPO_MASK;

	return ov9234_write_grouped(ov9234, OV9234_REG_EXPOSURE, reg_20bit);
}

static int ov9234_set_analog_gain(struct ov9234 *ov9234, u32 gain_code)
{
	/*
	 * Analog gain is encoded in Q6.4 fixed-point format across 0x350A..0x350B:
	 *   0x010 (16) = 1.0x gain, 0x0F8 (248) = 15.5x gain
	 */
	gain_code = clamp_val(gain_code, OV9234_ANA_GAIN_MIN, OV9234_ANA_GAIN_MAX);

	return ov9234_write_grouped(ov9234, OV9234_REG_ANALOG_GAIN,
				    gain_code & OV9234_ANA_GAIN_MASK);
}

static int ov9234_set_orientation(struct ov9234 *ov9234, bool hflip, bool vflip)
{
	u8 val = 0;

	/*
	 * Register 0x3820 (FORMAT0_ORIENTATION):
	 *   Bit[4]: BLC_Flip (MUST match Bit[2] vflip: 0=OFF, 1=ON)
	 *   Bit[3]: Mirror (Horizontal mirror: 0=OFF, 1=ON)
	 *   Bit[2]: vflip (Vertical flip: 0=OFF, 1=ON)
	 *   Bit[1]: hbin (Preserve based on current mode)
	 *   Bit[0]: vbin (Preserve based on current mode)
	 */
	if (ov9234->cur_mode->binning_enabled)
		val |= OV9234_ORIENT_HBIN_EN | OV9234_ORIENT_VBIN_EN;

	if (hflip)
		val |= OV9234_ORIENT_HMIRROR_EN;

	if (vflip)
		val |= OV9234_ORIENT_VFLIP_EN | OV9234_ORIENT_BLC_FLIP_EN;

	return cci_write(ov9234->regmap, OV9234_REG_FORMAT0_ORIENTATION, val, NULL);
}

static int ov9234_set_vts(struct ov9234 *ov9234, u32 vts)
{
	vts = clamp_val(vts, ov9234->cur_mode->vts_min, OV9234_VTS_MAX);

	return ov9234_write_grouped(ov9234, OV9234_REG_VTS, vts);
}

static int ov9234_set_test_pattern(struct ov9234 *ov9234, u32 pattern_idx)
{
	u8 val = 0;

	/*
	 * Register 0x5080 (PRE_ISP_CTRL0):
	 *   Bit[7]: Test pattern enable (0: Disable, 1: Enable)
	 *   Bits[3:2]: Style (00: Type 1, 01: Type 2, 10: Type 3, 11: Type 4)
	 */
	if (pattern_idx > 0) {
		val = OV9234_TEST_PATTERN_EN |
		      FIELD_PREP(OV9234_TEST_PATTERN_STYLE_MASK, pattern_idx - 1);
	}

	return cci_write(ov9234->regmap, OV9234_REG_PRE_ISP_CTRL0, val, NULL);
}

static int ov9234_configure_mbus_format(struct ov9234 *ov9234, u32 code)
{
	u8 fmt_ctrl = OV9234_FMT_CTRL_DEFAULT;

	/*
	 * Register 0x3654[5] selects RAW10 (0 -> CSI-2 DT 0x2B) vs RAW8
	 * (1 -> CSI-2 DT 0x2A). Leaving 0x4814[6] at default 0 lets the MIPI
	 * transmitter emit the matching standard CSI-2 data type automatically.
	 */
	if (code == MEDIA_BUS_FMT_Y8_1X8)
		fmt_ctrl |= OV9234_FMT_CTRL_RAW8_SEL;

	return cci_write(ov9234->regmap, OV9234_REG_FMT_CTRL, fmt_ctrl, NULL);
}

static int ov9234_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov9234 *ov9234 =
		container_of(ctrl->handler, struct ov9234, ctrl_handler);
	u32 vts, max_expo;
	int ret = 0;

	/* Update exposure upper bound dynamically whenever VBLANK changes */
	if (ctrl->id == V4L2_CID_VBLANK) {
		vts = ov9234->cur_mode->height + ctrl->val;
		max_expo = vts - OV9234_EXPO_MARGIN_LINES;
		__v4l2_ctrl_modify_range(ov9234->exposure_ctrl,
					 OV9234_EXPO_MIN_LINES, max_expo, 1,
					 min_t(u32, OV9234_EXPO_DEFAULT_LINES,
					       max_expo));
	}

	/* Apply register writes only if the sensor is powered on */
	if (pm_runtime_get_if_in_use(ov9234->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = ov9234_set_exposure(ov9234, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = ov9234_set_analog_gain(ov9234, ctrl->val);
		break;
	case V4L2_CID_HFLIP:
		ret = ov9234_set_orientation(ov9234, ov9234->hflip_ctrl->val,
					     ov9234->vflip_ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = ov9234_set_vts(ov9234,
				     ov9234->cur_mode->height + ctrl->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = ov9234_set_test_pattern(ov9234, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_mark_last_busy(ov9234->dev);
	pm_runtime_put_autosuspend(ov9234->dev);
	return ret;
}

static const struct v4l2_ctrl_ops ov9234_ctrl_ops = {
	.s_ctrl = ov9234_s_ctrl,
};

/*
 * Power-Up & Power-Down Lifecycle Sequences (Datasheet Section 2)
 */
static int ov9234_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov9234 *ov9234 = to_ov9234(sd);
	u32 settle_us;
	int ret;

	/*
	 * Step 1: Assert XSHUTDN LOW (logical 1 for active-low reset/powerdown)
	 * to hold the sensor in hardware standby while rails ramp up.
	 */
	gpiod_set_value_cansleep(ov9234->reset_gpio, 1);
	gpiod_set_value_cansleep(ov9234->powerdown_gpio, 1);

	/*
	 * Step 2: Enable AVDD (2.8V) and DOVDD (1.8V) in any order (t0/t1 >= 0 ns).
	 */
	ret = regulator_bulk_enable(ARRAY_SIZE(ov9234->io_analog_supplies),
				    ov9234->io_analog_supplies);
	if (ret) {
		dev_err(dev, "Failed to enable AVDD/DOVDD supplies: %d\n", ret);
		return ret;
	}

	/*
	 * Step 3: Enable DVDD (1.2V) AFTER AVDD and DOVDD have risen (t8 >= 0 ns).
	 */
	ret = regulator_enable(ov9234->dvdd_supply);
	if (ret) {
		dev_err(dev, "Failed to enable DVDD supply: %d\n", ret);
		goto err_disable_io_analog;
	}

	/*
	 * Step 4: Enable XVCLK and deassert XSHUTDN HIGH (logical 0) (t2 >= 0 ns).
	 */
	ret = clk_prepare_enable(ov9234->xvclk);
	if (ret) {
		dev_err(dev, "Failed to enable XVCLK: %d\n", ret);
		goto err_disable_dvdd;
	}

	gpiod_set_value_cansleep(ov9234->powerdown_gpio, 0);
	gpiod_set_value_cansleep(ov9234->reset_gpio, 0);

	/*
	 * Step 5: Wait at least t3/t4 (8192 XVCLK cycles; ~342 us at 24 MHz,
	 * ~427 us at 19.2 MHz; recommended driver delay 1.0 ms) before first SCCB I/O.
	 */
	settle_us = DIV_ROUND_UP_ULL((u64)OV9234_PWRUP_MIN_XVCLK_CYCLES * USEC_PER_SEC,
				     ov9234->xvclk_freq);
	settle_us = max_t(u32, settle_us, OV9234_PWRUP_MIN_DELAY_US);
	fsleep(settle_us);

	return 0;

err_disable_dvdd:
	regulator_disable(ov9234->dvdd_supply);
err_disable_io_analog:
	regulator_bulk_disable(ARRAY_SIZE(ov9234->io_analog_supplies),
			       ov9234->io_analog_supplies);
	return ret;
}

static int ov9234_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov9234 *ov9234 = to_ov9234(sd);
	u32 wait_us;

	/*
	 * Step 1: Software standby (0x0100 = 0x00) is entered in disable_streams.
	 * Step 2: Maintain XVCLK active for at least 512 XVCLK cycles (t1/t2)
	 * after the last SCCB transaction before asserting XSHUTDN LOW.
	 */
	wait_us = DIV_ROUND_UP_ULL((u64)OV9234_PWRDN_MIN_XVCLK_CYCLES * USEC_PER_SEC,
				   ov9234->xvclk_freq);
	fsleep(wait_us);

	/*
	 * Step 3: Assert XSHUTDN LOW (logical 1) and gate XVCLK.
	 */
	gpiod_set_value_cansleep(ov9234->reset_gpio, 1);
	gpiod_set_value_cansleep(ov9234->powerdown_gpio, 1);
	clk_disable_unprepare(ov9234->xvclk);

	/*
	 * Step 4: Disable DVDD (1.2V) first (t8 >= 0 ns).
	 */
	regulator_disable(ov9234->dvdd_supply);

	/*
	 * Step 5: Disable AVDD (2.8V) and DOVDD (1.8V) after DVDD falls.
	 */
	regulator_bulk_disable(ARRAY_SIZE(ov9234->io_analog_supplies),
			       ov9234->io_analog_supplies);

	return 0;
}

/*
 * Chip Identification (Registers 0x300A, 0x300B, 0x302A)
 */
static int ov9234_detect_chip(struct ov9234 *ov9234)
{
	u64 chip_id = 0, rev = 0;
	int ret = 0;

	if (ov9234->identified)
		return 0;

	cci_read(ov9234->regmap, OV9234_REG_CHIP_ID, &chip_id, &ret);
	if (ret)
		return ret;

	if (chip_id != OV9234_CHIP_ID) {
		dev_err(ov9234->dev,
			"Unexpected Chip ID 0x%04llx (expected 0x%04x)\n",
			chip_id, OV9234_CHIP_ID);
		return -ENODEV;
	}

	cci_read(ov9234->regmap, OV9234_REG_CHIP_REVISION, &rev, &ret);
	if (ret)
		return ret;

	dev_info(ov9234->dev,
		 "Detected OmniVision OV9234 (Chip ID 0x%04llx, Rev 0x%02llx, XVCLK %u Hz, PLL x%u)\n",
		 chip_id, rev, ov9234->xvclk_freq, ov9234->pll_mult);

	ov9234->identified = true;
	return 0;
}

/*
 * V4L2 Subdevice Pad & Streaming Operations (Linux 6.12+ / 7.x State API)
 */
static int ov9234_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct ov9234 *ov9234 = to_ov9234(sd);
	const struct v4l2_mbus_framefmt *fmt;
	u8 mipi_ctrl00;
	int ret;

	if (streams_mask != BIT_ULL(0))
		return -EINVAL;

	ret = pm_runtime_resume_and_get(ov9234->dev);
	if (ret < 0)
		return ret;

	/* Verify chip presence if ACPI deferred power-on during probe */
	ret = ov9234_detect_chip(ov9234);
	if (ret)
		goto err_pm_put;

	/* Issue software reset and wait 1 ms settling time */
	ret = cci_write(ov9234->regmap, OV9234_REG_SOFTWARE_RESET,
			OV9234_SW_RESET_TRIG, NULL);
	if (ret)
		goto err_pm_put;
	fsleep(OV9234_SW_RESET_DELAY_US);

	/* Program dynamic PLL input stage (pre_div=/2, mult -> 720 MHz VCO) */
	cci_write(ov9234->regmap, OV9234_REG_PRE_PLL_CLK_DIV,
		  OV9234_PLL_PRE_DIV_REG, &ret);
	cci_write(ov9234->regmap, OV9234_REG_PLL_MULTIPLIER,
		  ov9234->pll_mult, &ret);
	cci_multi_reg_write(ov9234->regmap, ov9234_pll_common_regs,
			    ARRAY_SIZE(ov9234_pll_common_regs), &ret);

	/* Program silicon analog, VFIFO, MIPI timing, BLC, and DPC registers */
	cci_multi_reg_write(ov9234->regmap, ov9234_common_init_regs,
			    ARRAY_SIZE(ov9234_common_init_regs), &ret);

	/* Match MIPI CSI-2 clock lane mode to host receiver endpoint flags */
	mipi_ctrl00 = OV9234_MIPI_CTRL00_DEFAULT;
	if (ov9234->noncontinuous_clock)
		mipi_ctrl00 |= OV9234_MIPI_GATE_SC_EN;
	cci_write(ov9234->regmap, OV9234_REG_MIPI_CTRL00, mipi_ctrl00, &ret);

	/* Program mode-specific windowing, timing, and binning registers */
	cci_multi_reg_write(ov9234->regmap, ov9234->cur_mode->reg_list,
			    ov9234->cur_mode->num_regs, &ret);
	if (ret)
		goto err_pm_put;

	/* Configure RAW10 (Y10) vs RAW8 (Y8) output format */
	fmt = v4l2_subdev_state_get_format(state, 0);
	ret = ov9234_configure_mbus_format(ov9234, fmt->code);
	if (ret)
		goto err_pm_put;

	/* Apply current V4L2 control values (exposure, gain, flip, blanking) */
	ret = __v4l2_ctrl_handler_setup(&ov9234->ctrl_handler);
	if (ret)
		goto err_pm_put;

	/* Enter streaming mode (0x0100 = 0x01) */
	ret = cci_write(ov9234->regmap, OV9234_REG_MODE_SELECT,
			OV9234_MODE_STREAMING, NULL);
	if (ret)
		goto err_pm_put;

	ov9234->streaming = true;

	{
		u64 mode_reg = 0, fc1 = 0, fc2 = 0, fmt_reg = 0, mipi_reg = 0;

		cci_read(ov9234->regmap, OV9234_REG_MODE_SELECT, &mode_reg, NULL);
		cci_read(ov9234->regmap, OV9234_REG_FMT_CTRL, &fmt_reg, NULL);
		cci_read(ov9234->regmap, OV9234_REG_MIPI_CTRL00, &mipi_reg, NULL);
		cci_read(ov9234->regmap, OV9234_REG_FRAME_COUNT, &fc1, NULL);
		msleep(100);
		cci_read(ov9234->regmap, OV9234_REG_FRAME_COUNT, &fc2, NULL);
		dev_info(ov9234->dev,
			 "stream_on: %ux%u code=0x%04x mode=0x%02llx fmt=0x%02llx mipi00=0x%02llx frame_cnt=%llu->%llu (100ms)\n",
			 ov9234->cur_mode->width, ov9234->cur_mode->height,
			 fmt->code, mode_reg, fmt_reg, mipi_reg, fc1, fc2);
	}

	return 0;

err_pm_put:
	pm_runtime_mark_last_busy(ov9234->dev);
	pm_runtime_put_autosuspend(ov9234->dev);
	return ret;
}

static int ov9234_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct ov9234 *ov9234 = to_ov9234(sd);
	u64 fc_end = 0;
	int ret;

	if (streams_mask != BIT_ULL(0))
		return -EINVAL;

	cci_read(ov9234->regmap, OV9234_REG_FRAME_COUNT, &fc_end, NULL);
	dev_info(ov9234->dev, "stream_off: frame_cnt=%llu\n", fc_end);

	ov9234->streaming = false;

	/* Enter software standby (0x0100 = 0x00); runtime PM cuts rails on idle */
	ret = cci_write(ov9234->regmap, OV9234_REG_MODE_SELECT,
			OV9234_MODE_STANDBY, NULL);
	if (ret)
		dev_err(ov9234->dev, "Failed to enter software standby: %d\n", ret);

	pm_runtime_mark_last_busy(ov9234->dev);
	pm_runtime_put_autosuspend(ov9234->dev);
	return ret;
}

static int ov9234_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(ov9234_mbus_codes))
		return -EINVAL;

	code->code = ov9234_mbus_codes[code->index];
	return 0;
}

static int ov9234_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	unsigned int i;
	bool valid_code = false;

	for (i = 0; i < ARRAY_SIZE(ov9234_mbus_codes); i++) {
		if (fse->code == ov9234_mbus_codes[i]) {
			valid_code = true;
			break;
		}
	}

	if (!valid_code || fse->index >= ARRAY_SIZE(ov9234_supported_modes))
		return -EINVAL;

	fse->min_width = ov9234_supported_modes[fse->index].width;
	fse->max_width = ov9234_supported_modes[fse->index].width;
	fse->min_height = ov9234_supported_modes[fse->index].height;
	fse->max_height = ov9234_supported_modes[fse->index].height;

	return 0;
}

static u32 ov9234_validate_mbus_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ov9234_mbus_codes); i++) {
		if (code == ov9234_mbus_codes[i])
			return code;
	}

	return MEDIA_BUS_FMT_Y10_1X10;
}

static void ov9234_fill_pad_format(const struct ov9234_mode *mode,
				   u32 mbus_code,
				   struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = ov9234_validate_mbus_code(mbus_code);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov9234_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *format)
{
	struct ov9234 *ov9234 = to_ov9234(sd);
	const struct ov9234_mode *mode;
	struct v4l2_mbus_framefmt *fmt;
	struct v4l2_rect *crop;
	s32 vblank_def, vblank_min, hblank;

	/* Allow TRY format queries even while streaming; block ACTIVE changes */
	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE && ov9234->streaming)
		return -EBUSY;

	mode = v4l2_find_nearest_size(ov9234_supported_modes,
				      ARRAY_SIZE(ov9234_supported_modes),
				      width, height,
				      format->format.width,
				      format->format.height);

	ov9234_fill_pad_format(mode, format->format.code, &format->format);

	fmt = v4l2_subdev_state_get_format(state, 0);
	*fmt = format->format;

	crop = v4l2_subdev_state_get_crop(state, 0);
	*crop = mode->crop;

	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		ov9234->cur_mode = mode;

		vblank_def = mode->vts_def - mode->height;
		vblank_min = mode->vts_min - mode->height;
		__v4l2_ctrl_modify_range(ov9234->vblank_ctrl, vblank_min,
					 OV9234_VTS_MAX - mode->height, 1,
					 vblank_def);
		__v4l2_ctrl_s_ctrl(ov9234->vblank_ctrl, vblank_def);

		hblank = mode->hts - mode->width;
		__v4l2_ctrl_modify_range(ov9234->hblank_ctrl, hblank, hblank,
					 1, hblank);
	}

	return 0;
}

static int ov9234_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = OV9234_NATIVE_WIDTH;
		sel->r.height = OV9234_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = OV9234_ACTIVE_START_LEFT;
		sel->r.top = OV9234_ACTIVE_START_TOP;
		sel->r.width = OV9234_ACTIVE_WIDTH;
		sel->r.height = OV9234_ACTIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov9234_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	const struct ov9234_mode *def_mode = &ov9234_supported_modes[0];
	struct v4l2_mbus_framefmt *fmt;
	struct v4l2_rect *crop;

	fmt = v4l2_subdev_state_get_format(state, 0);
	ov9234_fill_pad_format(def_mode, MEDIA_BUS_FMT_Y10_1X10, fmt);

	crop = v4l2_subdev_state_get_crop(state, 0);
	*crop = def_mode->crop;

	return 0;
}

static const struct v4l2_subdev_core_ops ov9234_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops ov9234_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov9234_pad_ops = {
	.enum_mbus_code = ov9234_enum_mbus_code,
	.enum_frame_size = ov9234_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov9234_set_fmt,
	.get_selection = ov9234_get_selection,
	.enable_streams = ov9234_enable_streams,
	.disable_streams = ov9234_disable_streams,
};

static const struct v4l2_subdev_ops ov9234_subdev_ops = {
	.core = &ov9234_core_ops,
	.video = &ov9234_video_ops,
	.pad = &ov9234_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov9234_internal_ops = {
	.init_state = ov9234_init_state,
};

static int ov9234_init_controls(struct ov9234 *ov9234)
{
	const struct ov9234_mode *mode = ov9234->cur_mode;
	struct v4l2_ctrl_handler *hdl = &ov9234->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	u32 vblank_def, vblank_min, hblank, max_expo;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 11);
	if (ret)
		return ret;

	/* Link Frequency (180 MHz DDR = 360 Mbps MIPI CSI-2, read-only) */
	ov9234->link_freq_ctrl =
		v4l2_ctrl_new_int_menu(hdl, NULL,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(ov9234_link_freq_menu) - 1,
				       0, ov9234_link_freq_menu);
	if (ov9234->link_freq_ctrl)
		ov9234->link_freq_ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Pixel Rate (36 MHz system timing domain, read-only) */
	ov9234->pixel_rate_ctrl =
		v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
				  OV9234_SYS_PIXEL_RATE_HZ,
				  OV9234_SYS_PIXEL_RATE_HZ, 1,
				  OV9234_SYS_PIXEL_RATE_HZ);
	if (ov9234->pixel_rate_ctrl)
		ov9234->pixel_rate_ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Horizontal & Vertical Blanking */
	vblank_def = mode->vts_def - mode->height;
	vblank_min = mode->vts_min - mode->height;
	ov9234->vblank_ctrl =
		v4l2_ctrl_new_std(hdl, &ov9234_ctrl_ops, V4L2_CID_VBLANK,
				  vblank_min, OV9234_VTS_MAX - mode->height,
				  1, vblank_def);

	hblank = mode->hts - mode->width;
	ov9234->hblank_ctrl =
		v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
				  hblank, hblank, 1, hblank);
	if (ov9234->hblank_ctrl)
		ov9234->hblank_ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Manual Exposure in lines (Min = 4, Max = VTS - 4, Q16.4 in hardware) */
	max_expo = mode->vts_def - OV9234_EXPO_MARGIN_LINES;
	ov9234->exposure_ctrl =
		v4l2_ctrl_new_std(hdl, &ov9234_ctrl_ops, V4L2_CID_EXPOSURE,
				  OV9234_EXPO_MIN_LINES, max_expo, 1,
				  OV9234_EXPO_DEFAULT_LINES);

	/* Global Analog Gain in Q6.4 units (16 = 1.0x to 248 = 15.5x) */
	ov9234->again_ctrl =
		v4l2_ctrl_new_std(hdl, &ov9234_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
				  OV9234_ANA_GAIN_MIN, OV9234_ANA_GAIN_MAX,
				  OV9234_ANA_GAIN_STEP,
				  OV9234_ANA_GAIN_DEFAULT);

	/* Horizontal Mirror & Vertical Flip (clustered; toggles BLC_Flip with V-Flip) */
	ov9234->hflip_ctrl =
		v4l2_ctrl_new_std(hdl, &ov9234_ctrl_ops, V4L2_CID_HFLIP,
				  0, 1, 1, 0);
	ov9234->vflip_ctrl =
		v4l2_ctrl_new_std(hdl, &ov9234_ctrl_ops, V4L2_CID_VFLIP,
				  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &ov9234->hflip_ctrl);

	/* Test Pattern Generator (0x5080) */
	v4l2_ctrl_new_std_menu_items(hdl, &ov9234_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov9234_test_pattern_menu) - 1,
				     0, 0, ov9234_test_pattern_menu);

	/* Parse orientation/rotation properties from DT or ipu-bridge ACPI swnode */
	ret = v4l2_fwnode_device_parse(ov9234->dev, &props);
	if (ret) {
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	v4l2_ctrl_new_fwnode_properties(hdl, NULL, &props);

	if (hdl->error) {
		ret = hdl->error;
		dev_err(ov9234->dev, "Control handler init failed: %d\n", ret);
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ov9234->sd.ctrl_handler = hdl;
	return 0;
}

static int ov9234_parse_fwnode(struct ov9234 *ov9234)
{
	struct device *dev = ov9234->dev;
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	/*
	 * On Intel IPU6 ACPI systems, ipu-bridge attaches a secondary software_node
	 * with the CSI-2 graph endpoint when intel-ipu6 initializes. Defer probe
	 * until the endpoint appears so v4l2-async links cleanly to IPU6 CSI2.
	 */
	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "Waiting for CSI-2 endpoint (ensure ipu-bridge supports OVTI9234)\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to parse CSI-2 endpoint\n");

	/* OV9234 uses a 1-lane MIPI CSI-2 D-PHY interface */
	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 1) {
		ret = dev_err_probe(dev, -EINVAL,
				    "Unsupported data lanes: %u (expected 1)\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes);
		goto out_free_bus;
	}

	ov9234->noncontinuous_clock =
		!!(bus_cfg.bus.mipi_csi2.flags & V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK);

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov9234_link_freq_menu,
				       ARRAY_SIZE(ov9234_link_freq_menu),
				       &ov9234->link_freq_bitmap);
	if (ret)
		dev_err_probe(dev, ret,
			      "No supported link-frequencies found (180 MHz required)\n");

out_free_bus:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int ov9234_compute_pll(struct ov9234 *ov9234)
{
	u64 target_scaled = OV9234_VCO_TARGET_HZ * OV9234_PLL_PRE_DIV_FACTOR;
	u64 mult;
	u32 rem;

	/*
	 * With pre_div = /2 (0x3080 = 0x02):
	 *   f_VCO = (f_XVCLK / 2) * pll_mult = 720 MHz
	 * Exact integer multipliers:
	 *   24.0 MHz -> x60 (0x3c)
	 *   19.2 MHz -> x75 (0x4b)  [Standard Intel IPU6 / ThinkPad MCLK]
	 */
	mult = div_u64_rem(target_scaled, ov9234->xvclk_freq, &rem);
	if (rem || mult == 0 || mult > U8_MAX)
		return dev_err_probe(ov9234->dev, -EINVAL,
				     "Unsupported XVCLK %u Hz for exact 720 MHz VCO (supported e.g. 19.2 MHz, 24 MHz)\n",
				     ov9234->xvclk_freq);

	ov9234->pll_mult = (u8)mult;
	return 0;
}

static int ov9234_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov9234 *ov9234;
	bool full_power;
	int ret;

	ov9234 = devm_kzalloc(dev, sizeof(*ov9234), GFP_KERNEL);
	if (!ov9234)
		return -ENOMEM;

	ov9234->dev = dev;
	ov9234->cur_mode = &ov9234_supported_modes[0];

	ret = ov9234_parse_fwnode(ov9234);
	if (ret)
		return ret;

	ov9234->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov9234->regmap))
		return dev_err_probe(dev, PTR_ERR(ov9234->regmap),
				     "Failed to initialize CCI regmap\n");

	/*
	 * Acquire XVCLK via devm_v4l2_sensor_clk_get(dev, NULL) so it works
	 * seamlessly on Device Tree, Intel INT3472 discrete clocks (con_id=NULL),
	 * and ACPI platforms providing only a "clock-frequency" property.
	 */
	ov9234->xvclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ov9234->xvclk))
		return dev_err_probe(dev, PTR_ERR(ov9234->xvclk),
				     "Failed to get sensor clock\n");

	ov9234->xvclk_freq = clk_get_rate(ov9234->xvclk);
	if (ov9234->xvclk_freq < OV9234_XVCLK_MIN_HZ ||
	    ov9234->xvclk_freq > OV9234_XVCLK_MAX_HZ)
		return dev_err_probe(dev, -EINVAL,
				     "Unsupported xvclk rate %u Hz (expected 6-27 MHz)\n",
				     ov9234->xvclk_freq);

	ret = ov9234_compute_pll(ov9234);
	if (ret)
		return ret;

	/* Acquire XSHUTDN GPIO (may be named "reset" or "powerdown" in ACPI INT3472) */
	ov9234->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov9234->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov9234->reset_gpio),
				     "Failed to get reset GPIO\n");

	ov9234->powerdown_gpio = devm_gpiod_get_optional(dev, "powerdown",
							 GPIOD_OUT_HIGH);
	if (IS_ERR(ov9234->powerdown_gpio))
		return dev_err_probe(dev, PTR_ERR(ov9234->powerdown_gpio),
				     "Failed to get powerdown GPIO\n");

	/* Acquire AVDD (2.8V), DOVDD (1.8V), and DVDD (1.2V) regulators */
	ov9234->io_analog_supplies[0].supply = "avdd";
	ov9234->io_analog_supplies[1].supply = "dovdd";
	ret = devm_regulator_bulk_get(dev,
				      ARRAY_SIZE(ov9234->io_analog_supplies),
				      ov9234->io_analog_supplies);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to get AVDD/DOVDD regulators\n");

	ov9234->dvdd_supply = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(ov9234->dvdd_supply))
		return dev_err_probe(dev, PTR_ERR(ov9234->dvdd_supply),
				     "Failed to get DVDD regulator\n");

	/* Initialize V4L2 subdevice and Media Entity */
	v4l2_i2c_subdev_init(&ov9234->sd, client, &ov9234_subdev_ops);
	ov9234->sd.internal_ops = &ov9234_internal_ops;
	ov9234->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	ov9234->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ov9234->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ov9234->sd.entity, 1, &ov9234->pad);
	if (ret)
		return ret;

	/*
	 * On ACPI platforms where the device is not in D0 during probe (e.g.
	 * privacy shutter closed or powered off by firmware), defer Chip ID
	 * verification to first stream-on.
	 */
	full_power = acpi_dev_state_d0(dev);
	if (full_power) {
		ret = ov9234_power_on(dev);
		if (ret)
			goto err_clean_entity;

		ret = ov9234_detect_chip(ov9234);
		if (ret)
			goto err_power_off;
	}

	ret = ov9234_init_controls(ov9234);
	if (ret)
		goto err_power_off;

	ov9234->sd.state_lock = ov9234->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&ov9234->sd);
	if (ret)
		goto err_free_ctrls;

	/*
	 * Enable runtime PM with 1s autosuspend to avoid power-rail thrashing
	 * during userspace camera enumeration (libcamera/PipeWire/V4L2).
	 */
	if (full_power) {
		pm_runtime_set_active(dev);
		pm_runtime_get_noresume(dev);
	}
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&ov9234->sd);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register V4L2 async subdev\n");
		goto err_pm_disable;
	}

	pm_runtime_set_autosuspend_delay(dev, OV9234_AUTOSUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(dev);
	if (full_power) {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
	}

	return 0;

err_pm_disable:
	pm_runtime_disable(dev);
	if (full_power)
		pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&ov9234->sd);
err_free_ctrls:
	v4l2_ctrl_handler_free(&ov9234->ctrl_handler);
err_power_off:
	if (full_power)
		ov9234_power_off(dev);
err_clean_entity:
	media_entity_cleanup(&ov9234->sd.entity);
	return ret;
}

static void ov9234_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov9234 *ov9234 = to_ov9234(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov9234->ctrl_handler);

	pm_runtime_dont_use_autosuspend(&client->dev);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ov9234_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov9234_pm_ops, ov9234_power_off,
				 ov9234_power_on, NULL);

static const struct of_device_id ov9234_of_match[] = {
	{ .compatible = "omnivision,ov9234" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov9234_of_match);

static const struct acpi_device_id ov9234_acpi_match[] = {
	{ "OVTI9234", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(acpi, ov9234_acpi_match);

static struct i2c_driver ov9234_i2c_driver = {
	.driver = {
		.name = OV9234_DRIVER_NAME,
		.pm = pm_ptr(&ov9234_pm_ops),
		.of_match_table = ov9234_of_match,
		.acpi_match_table = ACPI_PTR(ov9234_acpi_match),
	},
	.probe = ov9234_probe,
	.remove = ov9234_remove,
};
module_i2c_driver(ov9234_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV9234 Monochrome/IR CMOS Image Sensor Driver");
MODULE_AUTHOR("Embedded Camera Subsystem Engineering");
MODULE_LICENSE("GPL");

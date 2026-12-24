/**
 * @file    ov7725_regs.h
 * @brief   Register map and bitfield masks for the OmniVision OV7725 CMOS image sensor.
 *
 * All macros carry the OV7725_ prefix to prevent identifier collisions.
 * Reference: OmniVision OV7725 Datasheet / Register Set (Rev 1.1-1.31).
 */

#ifndef OV7725_REGS_H
#define OV7725_REGS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* SCCB addressing and device identifiers                                     */
/* -------------------------------------------------------------------------- */

#define OV7725_SCCB_ADDR_7BIT       (0x21u)     /**< 8-bit addresses: WR = 0x42, RD = 0x43. */
#define OV7725_MANUF_ID_EXPECTED    (0x7FA2u)   /**< MIDH:MIDL (0x1C:0x1D). */
#define OV7725_PID_EXPECTED         (0x77u)     /**< PID register (0x0A). */
#define OV7725_DEV_ID_MIN           (0x7721u)   /**< Typical PID:VER = 0x7721. */
#define OV7725_DEV_ID_MAX           (0x7723u)   /**< Supported revisions: 0x7721..0x7723. */

/* -------------------------------------------------------------------------- */
/* Register addresses                                                         */
/* -------------------------------------------------------------------------- */

#define OV7725_REG_GAIN             (0x00u)     /**< AGC gain. */
#define OV7725_REG_BLUE             (0x01u)     /**< AWB blue channel gain. */
#define OV7725_REG_RED              (0x02u)     /**< AWB red channel gain. */
#define OV7725_REG_GREEN            (0x03u)     /**< AWB green channel gain. */
#define OV7725_REG_BAVG             (0x05u)     /**< U/B average level. */
#define OV7725_REG_GAVG             (0x06u)     /**< Y/Gb average level. */
#define OV7725_REG_RAVG             (0x07u)     /**< V/R average level. */
#define OV7725_REG_AECH             (0x08u)     /**< AEC exposure MSB [15:8]. */
#define OV7725_REG_COM2             (0x09u)     /**< Common control 2. */
#define OV7725_REG_PID              (0x0Au)     /**< Product ID MSB (RO, 0x77). */
#define OV7725_REG_VER              (0x0Bu)     /**< Product ID LSB (RO, 0x21). */
#define OV7725_REG_COM3             (0x0Cu)     /**< Common control 3 (default 0x10). */
#define OV7725_REG_COM4             (0x0Du)     /**< Common control 4 (PLL, AEC window). */
#define OV7725_REG_COM5             (0x0Eu)     /**< Common control 5 (AFR / night mode). */
#define OV7725_REG_COM6             (0x0Fu)     /**< Common control 6. */
#define OV7725_REG_AEC              (0x10u)     /**< AEC exposure LSB [7:0]. */
#define OV7725_REG_CLKRC            (0x11u)     /**< Internal clock prescaler. */
#define OV7725_REG_COM7             (0x12u)     /**< Common control 7 (reset, resolution, format). */
#define OV7725_REG_COM8             (0x13u)     /**< Common control 8 (AGC/AWB/AEC). */
#define OV7725_REG_COM9             (0x14u)     /**< Common control 9 (AGC ceiling). */
#define OV7725_REG_COM10            (0x15u)     /**< Common control 10 (sync polarities). */
#define OV7725_REG_REG16            (0x16u)     /**< Bit shift test pattern. */
#define OV7725_REG_HSTART           (0x17u)     /**< Sensor H start MSBs. */
#define OV7725_REG_HSIZE            (0x18u)     /**< Sensor H size MSBs. */
#define OV7725_REG_VSTART           (0x19u)     /**< Sensor V start MSBs. */
#define OV7725_REG_VSIZE            (0x1Au)     /**< Sensor V size MSBs. */
#define OV7725_REG_PSHFT            (0x1Bu)     /**< Pixel delay select. */
#define OV7725_REG_MIDH             (0x1Cu)     /**< Manufacturer ID MSB (RO, 0x7F). */
#define OV7725_REG_MIDL             (0x1Du)     /**< Manufacturer ID LSB (RO, 0xA2). */
#define OV7725_REG_LAEC             (0x1Fu)     /**< Fine AEC. */
#define OV7725_REG_COM11            (0x20u)     /**< Single frame control. */
#define OV7725_REG_BDBASE           (0x22u)     /**< Banding filter minimum AEC. */
#define OV7725_REG_BDSTEP           (0x23u)     /**< Banding filter maximum step. */
#define OV7725_REG_AEW              (0x24u)     /**< AGC/AEC upper limit. */
#define OV7725_REG_AEB              (0x25u)     /**< AGC/AEC lower limit. */
#define OV7725_REG_VPT              (0x26u)     /**< AGC/AEC fast mode region. */
#define OV7725_REG_REG28            (0x28u)     /**< Dummy rows N. */
#define OV7725_REG_HOUTSIZE         (0x29u)     /**< Output H size MSBs (width >> 2). */
#define OV7725_REG_EXHCH            (0x2Au)     /**< Dummy pixel MSB and H/V output size LSBs. */
#define OV7725_REG_EXHCL            (0x2Bu)     /**< Dummy pixel LSB. */
#define OV7725_REG_VOUTSIZE         (0x2Cu)     /**< Output V size MSBs (height >> 1). */
#define OV7725_REG_ADVFL            (0x2Du)     /**< Dummy rows in VSYNC LSB. */
#define OV7725_REG_ADVFH            (0x2Eu)     /**< Dummy rows in VSYNC MSB. */
#define OV7725_REG_YAVE             (0x2Fu)     /**< Y/G average value. */
#define OV7725_REG_LUMHTH           (0x30u)     /**< Histogram AEC high threshold. */
#define OV7725_REG_LUMLTH           (0x31u)     /**< Histogram AEC low threshold. */
#define OV7725_REG_HREF             (0x32u)     /**< Image start/size LSBs and flip alignment. */
#define OV7725_REG_DM_LNL           (0x33u)     /**< Dummy row low 8 bits. */
#define OV7725_REG_DM_LNH           (0x34u)     /**< Dummy row high 8 bits. */
#define OV7725_REG_COM12            (0x3Du)     /**< DC offset compensation. */
#define OV7725_REG_COM13            (0x3Eu)     /**< BLC control. */
#define OV7725_REG_TGT_B            (0x42u)     /**< BLC B target. */
#define OV7725_REG_TGT_R            (0x43u)     /**< BLC R target. */
#define OV7725_REG_TGT_GB           (0x44u)     /**< BLC Gb target. */
#define OV7725_REG_TGT_GR           (0x45u)     /**< BLC Gr target. */
#define OV7725_REG_LC_CTR           (0x46u)     /**< Lens correction control. */
#define OV7725_REG_LC_XC            (0x47u)     /**< Lens correction center X. */
#define OV7725_REG_LC_YC            (0x48u)     /**< Lens correction center Y. */
#define OV7725_REG_LC_COEF          (0x49u)     /**< Lens correction coefficient. */
#define OV7725_REG_LC_RADI          (0x4Au)     /**< Lens correction radius. */
#define OV7725_REG_LC_COEFB         (0x4Bu)     /**< Lens correction B coefficient. */
#define OV7725_REG_LC_COEFR         (0x4Cu)     /**< Lens correction R coefficient. */
#define OV7725_REG_FIXGAIN          (0x4Du)     /**< Analog fix gain. */
#define OV7725_REG_AWB_CTRL0        (0x63u)     /**< AWB control 0. */
#define OV7725_REG_DSP_CTRL1        (0x64u)     /**< DSP control 1. */
#define OV7725_REG_DSP_CTRL2        (0x65u)     /**< DSP control 2. */
#define OV7725_REG_DSP_CTRL3        (0x66u)     /**< DSP control 3. */
#define OV7725_REG_DSP_CTRL4        (0x67u)     /**< DSP control 4. */
#define OV7725_REG_AWB_CTRL3        (0x6Bu)     /**< AWB control 3. */
#define OV7725_REG_GAM1             (0x7Eu)     /**< Gamma curve segment 1..15 (0x7E..0x8C). */
#define OV7725_REG_GAM2             (0x7Fu)
#define OV7725_REG_GAM3             (0x80u)
#define OV7725_REG_GAM4             (0x81u)
#define OV7725_REG_GAM5             (0x82u)
#define OV7725_REG_GAM6             (0x83u)
#define OV7725_REG_GAM7             (0x84u)
#define OV7725_REG_GAM8             (0x85u)
#define OV7725_REG_GAM9             (0x86u)
#define OV7725_REG_GAM10            (0x87u)
#define OV7725_REG_GAM11            (0x88u)
#define OV7725_REG_GAM12            (0x89u)
#define OV7725_REG_GAM13            (0x8Au)
#define OV7725_REG_GAM14            (0x8Bu)
#define OV7725_REG_GAM15            (0x8Cu)
#define OV7725_REG_SLOP             (0x8Du)     /**< Gamma highest segment slope. */
#define OV7725_REG_DNSTH            (0x8Eu)     /**< De-noise threshold. */
#define OV7725_REG_EDGE0            (0x8Fu)     /**< Edge enhancement strength. */
#define OV7725_REG_EDGE1            (0x90u)     /**< Edge enhancement threshold. */
#define OV7725_REG_DNSOFF           (0x91u)     /**< Auto de-noise threshold. */
#define OV7725_REG_EDGE2            (0x92u)     /**< Edge upper limit. */
#define OV7725_REG_EDGE3            (0x93u)     /**< Edge upper limit. */
#define OV7725_REG_MTX1             (0x94u)     /**< Color matrix coefficients 1..6. */
#define OV7725_REG_MTX2             (0x95u)
#define OV7725_REG_MTX3             (0x96u)
#define OV7725_REG_MTX4             (0x97u)
#define OV7725_REG_MTX5             (0x98u)
#define OV7725_REG_MTX6             (0x99u)
#define OV7725_REG_MTX_CTRL         (0x9Au)     /**< Matrix control. */
#define OV7725_REG_BRIGHTNESS       (0x9Bu)     /**< Brightness. */
#define OV7725_REG_CONTRAST         (0x9Cu)     /**< Contrast. */
#define OV7725_REG_UVADJ0           (0x9Eu)     /**< Auto UV adjust 0. */
#define OV7725_REG_UVADJ1           (0x9Fu)     /**< Auto UV adjust 1. */
#define OV7725_REG_SCAL0            (0xA0u)     /**< DCW ratio control. */
#define OV7725_REG_SCAL1            (0xA1u)     /**< Horizontal zoom out. */
#define OV7725_REG_SCAL2            (0xA2u)     /**< Vertical zoom out. */
#define OV7725_REG_FIFODLYM         (0xA3u)     /**< FIFO manual delay. */
#define OV7725_REG_FIFODLYA         (0xA4u)     /**< FIFO auto delay. */
#define OV7725_REG_SDE              (0xA6u)     /**< Special digital effects. */
#define OV7725_REG_USAT             (0xA7u)     /**< U saturation gain. */
#define OV7725_REG_VSAT             (0xA8u)     /**< V saturation gain. */
#define OV7725_REG_HUECOS           (0xA9u)     /**< Hue cosine. */
#define OV7725_REG_HUESIN           (0xAAu)     /**< Hue sine. */
#define OV7725_REG_SIGN_BIT         (0xABu)     /**< Sign bit for hue/brightness. */
#define OV7725_REG_DSPAUTO          (0xACu)     /**< DSP auto functions. */

/* -------------------------------------------------------------------------- */
/* Key register bitfield masks                                                */
/* -------------------------------------------------------------------------- */

/* COM2 (0x09) */
#define OV7725_COM2_SOFT_SLEEP      (0x10u)
#define OV7725_COM2_OUT_DRIVE_1X    (0x00u)
#define OV7725_COM2_OUT_DRIVE_2X    (0x01u)
#define OV7725_COM2_OUT_DRIVE_3X    (0x02u)
#define OV7725_COM2_OUT_DRIVE_4X    (0x03u)

/* COM3 (0x0C): YUV byte order is selected by {COM3[4], DSP_CTRL3[7]}:
 *   00 = YUYV, 01 = YVYU, 10 = UYVY (default COM3=0x10), 11 = VYUY. */
#define OV7725_COM3_VFLIP           (0x80u)
#define OV7725_COM3_HMIRROR         (0x40u)
#define OV7725_COM3_SWAP_BR         (0x20u)
#define OV7725_COM3_SWAP_YUV        (0x10u)
#define OV7725_COM3_SWAP_MSB        (0x08u)
#define OV7725_COM3_TRI_CLOCK       (0x04u)
#define OV7725_COM3_TRI_DATA        (0x02u)
#define OV7725_COM3_COLOR_BAR       (0x01u)

/* COM4 (0x0D) */
#define OV7725_COM4_PLL_MASK        (0xC0u)
#define OV7725_COM4_PLL_BYPASS      (0x00u)
#define OV7725_COM4_PLL_4X          (0x40u)
#define OV7725_COM4_PLL_6X          (0x80u)
#define OV7725_COM4_PLL_8X          (0xC0u)

/* CLKRC (0x11): F_int = F_xclk * PLL / ((CLKRC[5:0] + 1) * 2) */
#define OV7725_CLKRC_NO_PRESCALE    (0x40u)
#define OV7725_CLKRC_PRESCALER_MASK (0x3Fu)

/* COM7 (0x12) */
#define OV7725_COM7_RESET           (0x80u)
#define OV7725_COM7_RES_MASK        (0x40u)
#define OV7725_COM7_RES_VGA         (0x00u)
#define OV7725_COM7_RES_QVGA        (0x40u)
#define OV7725_COM7_BT656           (0x20u)
#define OV7725_COM7_SENSOR_RAW      (0x10u)
/* Full format mask [3:0] covering both output format and RGB565/555/444 sub-mode bits. */
#define OV7725_COM7_FMT_MASK        (0x0Fu)
#define OV7725_COM7_RGB_GBR422      (0x00u)
#define OV7725_COM7_RGB_565         (0x04u)
#define OV7725_COM7_RGB_555         (0x08u)
#define OV7725_COM7_RGB_444         (0x0Cu)
#define OV7725_COM7_OUT_YUV         (0x00u)
#define OV7725_COM7_OUT_P_BAYER     (0x01u)
#define OV7725_COM7_OUT_RGB         (0x02u)
#define OV7725_COM7_OUT_R_BAYER     (0x03u)

/* COM8 (0x13) */
#define OV7725_COM8_FAST_AUTO       (0x80u)
#define OV7725_COM8_STEP_UNLIMIT    (0x40u)
#define OV7725_COM8_BANDF_EN        (0x20u)
#define OV7725_COM8_AEC_BANDF       (0x10u)
#define OV7725_COM8_AEC_FINE_EN     (0x08u)
#define OV7725_COM8_AGC_EN          (0x04u)
#define OV7725_COM8_AWB_EN          (0x02u)
#define OV7725_COM8_AEC_EN          (0x01u)

/* COM10 (0x15) */
#define OV7725_COM10_NEGATIVE       (0x80u)
#define OV7725_COM10_HSYNC_EN       (0x40u)     /**< 0 = HREF, 1 = HSYNC. */
#define OV7725_COM10_PCLK_MASK      (0x20u)     /**< 1 = gate PCLK during HBLANK. */
#define OV7725_COM10_PCLK_REV       (0x10u)
#define OV7725_COM10_HREF_REV       (0x08u)
#define OV7725_COM10_VSYNC_RISING   (0x04u)
#define OV7725_COM10_VSYNC_NEG      (0x02u)     /**< VSYNC LOW during blanking. */
#define OV7725_COM10_OUT_RANGE_8    (0x01u)

/* HREF (0x32) */
#define OV7725_HREF_VFLIP_ALIGN     (0x40u)

/* DSP_CTRL2 (0x65) */
#define OV7725_DSP_CTRL2_VDCW_EN    (0x08u)
#define OV7725_DSP_CTRL2_HDCW_EN    (0x04u)
#define OV7725_DSP_CTRL2_VZOOM_EN   (0x02u)
#define OV7725_DSP_CTRL2_HZOOM_EN   (0x01u)

/* DSP_CTRL3 (0x66) */
#define OV7725_DSP_CTRL3_UV_SWAP    (0x80u)     /**< LSB of the {COM3[4], DSP_CTRL3[7]} byte-order pair. */
#define OV7725_DSP_CTRL3_CBAR_EN    (0x20u)     /**< DSP color bar test pattern enable. */
#define OV7725_DSP_CTRL3_FIFO_PWDN  (0x08u)
#define OV7725_DSP_CTRL3_SCAL1_PWDN (0x04u)
#define OV7725_DSP_CTRL3_SCAL2_PWDN (0x02u)
#define OV7725_DSP_CTRL3_INTRP_PWDN (0x01u)

/* DSP_CTRL4 (0x67): bit[2] = AEC ref (0 before / 1 after gamma), bits[1:0] = out sel */
#define OV7725_DSP_CTRL4_OUT_MASK   (0x03u)
#define OV7725_DSP_CTRL4_YUV_RGB    (0x00u)
#define OV7725_DSP_CTRL4_RAW8       (0x02u)
#define OV7725_DSP_CTRL4_RAW10      (0x03u)

/* SDE (0xA6) */
#define OV7725_SDE_NEGATIVE_EN      (0x40u)
#define OV7725_SDE_GRAYSCALE_EN     (0x20u)
#define OV7725_SDE_V_FIXED_EN       (0x10u)
#define OV7725_SDE_U_FIXED_EN       (0x08u)
#define OV7725_SDE_CONT_BRIGHT_EN   (0x04u)
#define OV7725_SDE_SATURATION_EN    (0x02u)
#define OV7725_SDE_HUE_EN           (0x01u)

#ifdef __cplusplus
}
#endif

#endif /* OV7725_REGS_H */
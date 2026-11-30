// SPDX-License-Identifier: GPL-2.0
/*
 * Oland (Southern Islands) BACO command tables.
 *
 * si_hwmgr.c used ci_baco.c, but the Bonaire/CI-family table set is not
 * what the Windows display driver runs for these parts: the Oland path
 * is the PhwSIslands engine (baco_sislands.c of amdkmdag.sys), a
 * different table machine.  The SI tables diverge at:
 *
 *  - SMU gpio quiesce: the smu_6 GPIOPAD block (0x5e6-0x5f4), not the
 *    smu_7_0_1 offset window (0x182-0x193) the ci set pokes,
 *  - SPLL reroute and clock muxes: direct MMIO (mmCG_SPLL_FUNC_CNTL and
 *    friends) instead of the GCK_SMC_IND indexing window,
 *  - the CI-only GCK index 0xC0300024 step is replaced by raising
 *    BACO_CNTL.BACO_HANG_PROTECTION_EN, which the exit table clears
 *    again during reconfiguration,
 *  - the UPLL and the VCEPLL (the latter via the CG_IND window) are
 *    shut down as their own phases,
 *  - the CI-set's mmMPLL_CONTROL trigger and the MC_IO/MC_SEQ steps do
 *    not exist here, nor does the post-exit clean table
 *    (BIOS_SCRATCH_6/7 and CP_PFP_UCODE_ADDR are CI-side),
 *  - BACO exit adds a 1ms settle pause after BACO_ANA_ISO_DIS is set.
 *
 * Each table below is the Windows SI record for its step, expressed as
 * struct baco_cmd_entry the way common_baco.c executes it.
 */

#include "amdgpu.h"
#include "si_baco.h"

#include "gmc/gmc_6_0_d.h"
#include "gmc/gmc_6_0_sh_mask.h"

#include "bif/bif_4_1_d.h"
#include "bif/bif_4_1_sh_mask.h"

#include "dce/dce_6_0_d.h"
#include "dce/dce_6_0_sh_mask.h"

#include "smu/smu_6_0_d.h"
#include "smu/smu_6_0_sh_mask.h"

#include "gca/gfx_6_0_d.h"

/*
 * SI register offsets the asic_reg headers never carried (they exist
 * for later generations only); offsets and bit fields below are taken
 * from the Windows SI tables.
 */
#define mmDCCG_CLKPIN_CNTL			0x13E  /* OSC_EN[0], XTALIN_SEL[12:10] */
#define mmCG_UPLL_FUNC_CNTL			0x18D  /* UPLL_RESET[0], UPLL_SLEEP[1] */
#define mmCG_UPLL_FUNC_CNTL_4			0x191  /* BG_PDN[22] */
#define mmCG_IND_ADDR				0x23C
#define mmCG_IND_DATA				0x23D
#define ixCG_VCEPLL_FUNC_CNTL			0x0600
#define ixCG_VCEPLL_FUNC_CNTL_4			0x0603

/*
 * Bit fields without SI sh-mask defines either (Windows SI values):
 * CG_SPLL/UPLL FUNC_CNTL_4.BG_PDN gate the PLL bandgap, MISC_CLK_CNTL.
 * DFT_SMS_PG_CLK_SEL[23:16] selects the SMS power-gating clock.
 */
#define CG_UPLL_FUNC_CNTL__UPLL_RESET_MASK	0x1
#define CG_UPLL_FUNC_CNTL__UPLL_SLEEP_MASK	0x2
#define CG_SPLL_FUNC_CNTL_4__BG_PDN_MASK	0x400000
#define CG_UPLL_FUNC_CNTL_4__BG_PDN_MASK	0x400000
#define MISC_CLK_CNTL__DFT_SMS_PG_CLK_SEL_MASK	0xFF0000
#define MISC_CLK_CNTL__DFT_SMS_PG_CLK_SEL__SHIFT 0x10

static const struct baco_cmd_entry si_gpio_tbl[] = {
	{ CMD_WRITE, mmGPIOPAD_EN, 0, 0, 0, 0x0 },
	{ CMD_WRITE, mmGPIOPAD_PD_EN, 0, 0, 0, 0x0 },
	{ CMD_WRITE, mmGPIOPAD_PU_EN, 0, 0, 0, 0x0 },
	{ CMD_WRITE, mmGPIOPAD_MASK, 0, 0, 0, 0xff77ffff },
	{ CMD_WRITE, mmDC_GPIO_DVODATA_EN, 0, 0, 0, 0x0 },
	{ CMD_WRITE, mmDC_GPIO_DVODATA_MASK, 0, 0, 0, 0xffffffff },
	{ CMD_WRITE, mmDC_GPIO_GENERIC_EN, 0, 0, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmDC_GPIO_GENERIC_MASK, 0, 0, 0, 0x03333333 },
	{ CMD_WRITE, mmDC_GPIO_SYNCA_EN, 0, 0, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmDC_GPIO_SYNCA_MASK, 0, 0, 0, 0x00001111 }
};

/* SI's FB enable step pairs the request-rejection with the
 * BACO_HANG_PROTECTION_EN handshake; the Windows record only verifies
 * BIF_FB_EN is zeroed, so clear it here like the ci set does. */
static const struct baco_cmd_entry si_enable_fb_req_rej_tbl[] = {
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_HANG_PROTECTION_EN_MASK, BACO_CNTL__BACO_HANG_PROTECTION_EN__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmBIF_FB_EN, BIF_FB_EN__FB_READ_EN_MASK | BIF_FB_EN__FB_WRITE_EN_MASK, 0, 0, 0x0 }
};

static const struct baco_cmd_entry si_use_bclk_tbl[] = {
	{ CMD_READMODIFYWRITE, mmCG_SPLL_FUNC_CNTL, CG_SPLL_FUNC_CNTL__SPLL_BYPASS_EN_MASK, CG_SPLL_FUNC_CNTL__SPLL_BYPASS_EN__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmCG_SPLL_FUNC_CNTL_2, CG_SPLL_FUNC_CNTL_2__SPLL_CTLREQ_CHG_MASK, CG_SPLL_FUNC_CNTL_2__SPLL_CTLREQ_CHG__SHIFT, 0, 0x1 },
	{ CMD_WAITFOR, mmCG_SPLL_STATUS, CG_SPLL_STATUS__SPLL_CHG_STATUS_MASK, 0, 0xffffffff, 0x2 },
	{ CMD_READMODIFYWRITE, mmCG_SPLL_FUNC_CNTL_2, CG_SPLL_FUNC_CNTL_2__SPLL_CTLREQ_CHG_MASK, CG_SPLL_FUNC_CNTL_2__SPLL_CTLREQ_CHG__SHIFT, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmMPLL_BYPASSCLK_SEL, MPLL_BYPASSCLK_SEL__MPLL_CLKOUT_SEL_MASK, MPLL_BYPASSCLK_SEL__MPLL_CLKOUT_SEL__SHIFT, 0, 0x2 },
	{ CMD_READMODIFYWRITE, mmMPLL_CNTL_MODE, MPLL_CNTL_MODE__MPLL_SW_DIR_CONTROL_MASK, MPLL_CNTL_MODE__MPLL_SW_DIR_CONTROL__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmMPLL_CNTL_MODE, MPLL_CNTL_MODE__MPLL_MCLK_SEL_MASK, MPLL_CNTL_MODE__MPLL_MCLK_SEL__SHIFT, 0, 0x0 }
};

static const struct baco_cmd_entry si_turn_off_plls_tbl[] = {
	{ CMD_READMODIFYWRITE, mmDISPPLL_BG_CNTL, DISPPLL_BG_CNTL__DISPPLL_BG_PDN_MASK, DISPPLL_BG_CNTL__DISPPLL_BG_PDN__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmDCCG_CLKPIN_CNTL, 0x1, 0x0, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmDCCG_CLKPIN_CNTL, 0x1c00, 0xa, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmPLL_CNTL, PLL_CNTL__PLL_RESET_MASK, PLL_CNTL__PLL_RESET__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmPLL_CNTL, PLL_CNTL__PLL_POWER_DOWN_MASK, PLL_CNTL__PLL_POWER_DOWN__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmCG_SPLL_FUNC_CNTL, CG_SPLL_FUNC_CNTL__SPLL_RESET_MASK, CG_SPLL_FUNC_CNTL__SPLL_RESET__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmCG_SPLL_FUNC_CNTL, CG_SPLL_FUNC_CNTL__SPLL_SLEEP_MASK, CG_SPLL_FUNC_CNTL__SPLL_SLEEP__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmCG_SPLL_FUNC_CNTL_4, CG_SPLL_FUNC_CNTL_4__BG_PDN_MASK, 0x16, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmMPLL_CNTL_MODE, MPLL_CNTL_MODE__GLOBAL_MPLL_RESET_MASK, MPLL_CNTL_MODE__GLOBAL_MPLL_RESET__SHIFT, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmMCLK_PWRMGT_CNTL, MCLK_PWRMGT_CNTL__MRDCK0_PDNB_MASK, MCLK_PWRMGT_CNTL__MRDCK0_PDNB__SHIFT, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmMCLK_PWRMGT_CNTL, MCLK_PWRMGT_CNTL__MRDCK1_PDNB_MASK, MCLK_PWRMGT_CNTL__MRDCK1_PDNB__SHIFT, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmCG_UPLL_FUNC_CNTL, CG_UPLL_FUNC_CNTL__UPLL_RESET_MASK, 0x0, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmCG_UPLL_FUNC_CNTL, CG_UPLL_FUNC_CNTL__UPLL_SLEEP_MASK, 0x1, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmCG_UPLL_FUNC_CNTL_4, CG_UPLL_FUNC_CNTL_4__BG_PDN_MASK, 0x16, 0, 0x1 },
	{ CMD_WRITE, mmCG_IND_ADDR, 0, 0, 0, ixCG_VCEPLL_FUNC_CNTL },
	{ CMD_READMODIFYWRITE, mmCG_IND_DATA, 0x2, 0x1, 0, 0x1 },
	{ CMD_WRITE, mmCG_IND_ADDR, 0, 0, 0, ixCG_VCEPLL_FUNC_CNTL_4 },
	{ CMD_READMODIFYWRITE, mmCG_IND_DATA, CG_UPLL_FUNC_CNTL_4__BG_PDN_MASK, 0x16, 0, 0x1 },
	{ CMD_READMODIFYWRITE, mmCG_CLKPIN_CNTL_2, CG_CLKPIN_CNTL_2__FORCE_BIF_REFCLK_EN_MASK, CG_CLKPIN_CNTL_2__FORCE_BIF_REFCLK_EN__SHIFT, 0, 0x0 },
	{ CMD_READMODIFYWRITE, mmMPLL_BYPASSCLK_SEL, MPLL_BYPASSCLK_SEL__MPLL_CLKOUT_SEL_MASK, MPLL_BYPASSCLK_SEL__MPLL_CLKOUT_SEL__SHIFT, 0, 0x4 },
	{ CMD_READMODIFYWRITE, mmMISC_CLK_CNTL, MISC_CLK_CNTL__DEEP_SLEEP_CLK_SEL_MASK, MISC_CLK_CNTL__DEEP_SLEEP_CLK_SEL__SHIFT, 0, 0x2 },
	{ CMD_READMODIFYWRITE, mmMISC_CLK_CNTL, MISC_CLK_CNTL__ZCLK_SEL_MASK, MISC_CLK_CNTL__ZCLK_SEL__SHIFT, 0, 0x2 },
	{ CMD_READMODIFYWRITE, mmMISC_CLK_CNTL, MISC_CLK_CNTL__DFT_SMS_PG_CLK_SEL_MASK, MISC_CLK_CNTL__DFT_SMS_PG_CLK_SEL__SHIFT, 0, 0x2 }
};

static const struct baco_cmd_entry si_enter_baco_tbl[] = {
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_EN_MASK, BACO_CNTL__BACO_EN__SHIFT, 0, 0x01 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_BCLK_OFF_MASK,           BACO_CNTL__BACO_BCLK_OFF__SHIFT, 0, 0x01 },
	{ CMD_WAITFOR,         mmBACO_CNTL, BACO_CNTL__BACO_BCLK_OFF_MASK, 0, 5, 0x02 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_ISO_DIS_MASK,           BACO_CNTL__BACO_ISO_DIS__SHIFT, 0, 0x00 },
	{ CMD_WAITFOR,         mmBACO_CNTL, BACO_CNTL__BACO_ISO_DIS_MASK, 0, 5,  0x00 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_ANA_ISO_DIS_MASK,          BACO_CNTL__BACO_ANA_ISO_DIS__SHIFT, 0, 0x00 },
	{ CMD_WAITFOR,         mmBACO_CNTL, BACO_CNTL__BACO_ANA_ISO_DIS_MASK, 0, 5, 0x00 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_POWER_OFF_MASK,            BACO_CNTL__BACO_POWER_OFF__SHIFT, 0, 0x01 },
	{ CMD_WAITFOR,         mmBACO_CNTL, BACO_CNTL__BACO_POWER_OFF_MASK, 0, 5, 0x08 },
	{ CMD_WAITFOR,         mmBACO_CNTL, BACO_CNTL__BACO_MODE_MASK, 0, 0xffffffff, 0x40 }
};

#define BACO_CNTL__PWRGOOD_MASK  BACO_CNTL__PWRGOOD_GPIO_MASK+BACO_CNTL__PWRGOOD_MEM_MASK+BACO_CNTL__PWRGOOD_DVO_MASK

static const struct baco_cmd_entry si_exit_baco_pre_pwrgood_tbl[] = {
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_RESET_EN_MASK, BACO_CNTL__BACO_RESET_EN__SHIFT, 0, 0x01 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_BCLK_OFF_MASK,           BACO_CNTL__BACO_BCLK_OFF__SHIFT, 0, 0x00 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_POWER_OFF_MASK,          BACO_CNTL__BACO_POWER_OFF__SHIFT, 0, 0x00 },
	{ CMD_DELAY_MS, 0, 0, 0, 20, 0 },
	{ CMD_WAITFOR, mmBACO_CNTL, BACO_CNTL__PWRGOOD_BF_MASK, 0, 0xffffffff, 0x200 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_ISO_DIS_MASK, BACO_CNTL__BACO_ISO_DIS__SHIFT, 0, 0x01 },
};

static const struct baco_cmd_entry si_exit_baco_pwrgood_tbl[] = {
	{ CMD_WAITFOR, mmBACO_CNTL, BACO_CNTL__PWRGOOD_MASK, 0, 5, 0x1c00 },
};

static const struct baco_cmd_entry si_exit_baco_post_pwrgood_tbl[] = {
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_ANA_ISO_DIS_MASK, BACO_CNTL__BACO_ANA_ISO_DIS__SHIFT, 0, 0x01 },
	{ CMD_DELAY_MS, 0, 0, 0, 1, 0 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_RESET_EN_MASK, BACO_CNTL__BACO_RESET_EN__SHIFT, 0, 0x00 },
	{ CMD_WAITFOR, mmBACO_CNTL, BACO_CNTL__RCU_BIF_CONFIG_DONE_MASK, 0, 5, 0x100 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_HANG_PROTECTION_EN_MASK, BACO_CNTL__BACO_HANG_PROTECTION_EN__SHIFT, 0, 0x00 },
	{ CMD_READMODIFYWRITE, mmBACO_CNTL, BACO_CNTL__BACO_EN_MASK, BACO_CNTL__BACO_EN__SHIFT, 0, 0x00 },
	{ CMD_WAITFOR, mmBACO_CNTL, BACO_CNTL__BACO_MODE_MASK, 0, 0xffffffff, 0x00 }
};

static void si_baco_leakage_voltage_workaround(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = (struct amdgpu_device *)(hwmgr->adev);
	uint32_t val;

	dev_warn(adev->dev, "si: BACO exit PWRGOOD timed out, pulsing BACO_POWER_OFF (PhwSIslands_LeakageVoltageWorkAround)\n");

	val = RREG32(mmBACO_CNTL);
	WREG32(mmBACO_CNTL, val | BACO_CNTL__BACO_POWER_OFF_MASK);
	val = RREG32(mmBACO_CNTL);
	if (!(val & BACO_CNTL__BACO_POWER_OFF_MASK))
		dev_warn(adev->dev, "si: failed to set BACO_POWER_OFF\n");

	WREG32(mmBACO_CNTL, val & ~BACO_CNTL__BACO_POWER_OFF_MASK);
	val = RREG32(mmBACO_CNTL);
	if (val & BACO_CNTL__BACO_POWER_OFF_MASK)
		dev_warn(adev->dev, "si: failed to clear BACO_POWER_OFF\n");

	msleep(20);
}

static const struct baco_cmd_entry si_clean_baco_tbl[] = {
	{ CMD_WRITE, mmBIOS_SCRATCH_6, 0, 0, 0, 0 },
	{ CMD_WRITE, mmBIOS_SCRATCH_7, 0, 0, 0, 0 },
	{ CMD_WRITE, mmCP_PFP_UCODE_ADDR, 0, 0, 0, 0 }
};

int si_baco_set_state(struct pp_hwmgr *hwmgr, enum BACO_STATE state)
{
	enum BACO_STATE cur_state;

	smu7_baco_get_state(hwmgr, &cur_state);

	if (cur_state == state)
		/* asic already in the target state */
		return 0;

	if (state == BACO_STATE_IN) {
		baco_program_registers(hwmgr, si_gpio_tbl, ARRAY_SIZE(si_gpio_tbl));
		baco_program_registers(hwmgr, si_enable_fb_req_rej_tbl,
				       ARRAY_SIZE(si_enable_fb_req_rej_tbl));
		baco_program_registers(hwmgr, si_use_bclk_tbl, ARRAY_SIZE(si_use_bclk_tbl));
		baco_program_registers(hwmgr, si_turn_off_plls_tbl,
				       ARRAY_SIZE(si_turn_off_plls_tbl));
		if (baco_program_registers(hwmgr, si_enter_baco_tbl,
					   ARRAY_SIZE(si_enter_baco_tbl)))
			return 0;

	} else if (state == BACO_STATE_OUT) {
		/* HW requires at least 20ms between regulator off and on
		 * (the Windows engine's BacoStateMachine enforces the
		 * same dwell with a timer) */
		msleep(20);
		/* Execute Hardware BACO exit sequence */
		if (baco_program_registers(hwmgr, si_exit_baco_pre_pwrgood_tbl,
					   ARRAY_SIZE(si_exit_baco_pre_pwrgood_tbl))) {
			if (!baco_program_registers(hwmgr, si_exit_baco_pwrgood_tbl,
						    ARRAY_SIZE(si_exit_baco_pwrgood_tbl))) {
				/* Windows PhwSIslands_LeakageVoltageWorkAround retry */
				si_baco_leakage_voltage_workaround(hwmgr);
				if (!baco_program_registers(hwmgr, si_exit_baco_pwrgood_tbl,
							    ARRAY_SIZE(si_exit_baco_pwrgood_tbl)))
					return -EINVAL;
			}
			if (baco_program_registers(hwmgr, si_exit_baco_post_pwrgood_tbl,
						   ARRAY_SIZE(si_exit_baco_post_pwrgood_tbl))) {
				if (baco_program_registers(hwmgr, si_clean_baco_tbl,
							   ARRAY_SIZE(si_clean_baco_tbl)))
					return 0;
			}
		}
	}

	return -EINVAL;
}

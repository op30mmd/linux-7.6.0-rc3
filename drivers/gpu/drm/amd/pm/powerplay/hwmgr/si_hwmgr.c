/*
 * Copyright 2026 Advanced Micro Devices, Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * SI PowerPlay HW manager, Oland-first.
 *
 * Phase 2: backend init (legacy si_dpm_init) and VBIOS power-state
 * parsing (legacy si_parse_power_table) on top of the PowerPlay V0
 * pptable parser, plus the state adjust rules.
 *
 * Phase 3: the DPM enable/disable sequences (legacy si_dpm_enable /
 * si_dpm_disable), the power state switch (si_dpm_set_power_state),
 * forced levels, thermal + fan control, sensors and pp_dpm_* listing.
 * SMC table building lives in smumgr/si_smumgr.c. Mapping onto the
 * PowerPlay framework:
 *   asic_setup                       si_dpm_setup_asic
 *   dynamic_state_management_enable  si_dpm_enable (minus thermal start)
 *   start_thermal_controller         si_thermal_start_thermal_controller
 *                                    + late_init si_set_temperature_range
 *   apply_state_adjust_rules         pre_set_power_state
 *   power_state_set                  si_dpm_set_power_state
 *   force_dpm_level                  si_dpm_force_performance_level
 *   display_config_changed           si_program_display_gap
 * Phase 4: PowerTune/CAC/DTE per-ASIC constant tables ported in
 * si_powertune.c, and si.c flips Oland to pp_smu_ip_block.
 *
 * Preserved legacy behaviors (do not regress):
 *  - Oland OD SCLK/MCLK/TDP caps (SI_OLAND_OD_*_MAX) and 10 kHz units.
 *  - Oland MCLK OD + active display => pin all levels to OD MCLK
 *    (uncommitted si_dpm.c MCLK-switching hang fix).
 *  - Oland fan tachometer (fan1_input/target) + power1_cap hwmon.
 *  - Oland DCE6.4 quirk stays in DC/display, not here, but this
 *    backend must not force an MCLK switch behind DC's back.
 */

#include <linux/slab.h>
#include <linux/pci.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/log2.h>
#include <linux/hrtimer.h>
#include <linux/seq_file.h>
#include <linux/module.h>
#include <drm/amdgpu_drm.h>
#include <drm/amd_asic_type.h>
#include "amdgpu.h"
#include "amdgpu_reset.h"
#include "pp_debug.h"
#include "hwmgr.h"
#include "smumgr.h"
#include "si_hwmgr.h"
#include "si_smumgr.h"
#include "hardwaremanager.h"
#include "processpptables.h"
#include "ppatomctrl.h"
#include "cgs_common.h"
#include "amd_pcie.h"
#include "atom.h"
#include "smu_helper.h"
#include "si_baco.h"
#include "ivsrcid/ivsrcid_vislands30.h"
#include "pptable.h"

#include "bif/bif_3_0_d.h"
#include "bif/bif_3_0_sh_mask.h"

#include "gmc/gmc_6_0_d.h"
#include "gmc/gmc_6_0_sh_mask.h"

#include "smu/smu_6_0_d.h"
#include "smu/smu_6_0_sh_mask.h"

#include "r600_dpm.h"

/* MC_SEQ_MISC0 decode from amdgpu sid.h (not in gmc_6_0_sh_mask.h). */
#define SI_MC_SEQ_MISC0_VEN_ID_SHIFT	8
#define SI_MC_SEQ_MISC0_VEN_ID_MASK	0x00000f00
#define SI_MC_SEQ_MISC0_VEN_ID_VALUE	3
#define SI_MC_SEQ_MISC0_REV_ID_SHIFT	12
#define SI_MC_SEQ_MISC0_REV_ID_MASK	0x0000f000
#define SI_MC_SEQ_MISC0_REV_ID_VALUE	1
#define SI_MC_SEQ_MISC0_GDDR5_SHIFT	28
#define SI_MC_SEQ_MISC0_GDDR5_MASK	0xf0000000
#define SI_MC_SEQ_MISC0_GDDR5_VALUE	5

static const unsigned long PhwSIslands_Magic = (unsigned long)(PHM_SIslands_Magic);

static struct si_power_state *cast_phw_si_power_state(
				  struct pp_hw_power_state *hw_ps)
{
	PP_ASSERT_WITH_CODE((PhwSIslands_Magic == hw_ps->magic),
				"Invalid Powerstate Type!",
				 return NULL);

	return (struct si_power_state *)hw_ps;
}

/* ---- leakage voltage (legacy si_get_leakage_vddc & friends) ---- */

static void si_get_leakage_vddc(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	uint16_t vddc, count = 0;
	int i, ret;

	for (i = 0; i < SI_MAX_LEAKAGE_COUNT; i++) {
		ret = amdgpu_atombios_get_leakage_vddc_based_on_leakage_idx(adev,
					&vddc, SI_LEAKAGE_INDEX0 + i);

		if (!ret && (vddc > 0) && (vddc != (SI_LEAKAGE_INDEX0 + i))) {
			data->leakage_voltage.entries[count].voltage = vddc;
			data->leakage_voltage.entries[count].leakage_index =
				SI_LEAKAGE_INDEX0 + i;
			count++;
		}
	}
	data->leakage_voltage.count = count;
}

static int si_get_leakage_voltage_from_leakage_index(struct pp_hwmgr *hwmgr,
						     uint32_t index,
						     uint16_t *leakage_voltage)
{
	struct si_hwmgr *data = hwmgr->backend;
	int i;

	if (leakage_voltage == NULL)
		return -EINVAL;

	if ((index & 0xff00) != 0xff00)
		return -EINVAL;

	if ((index & 0xff) > SI_MAX_LEAKAGE_COUNT + 1)
		return -EINVAL;

	if (index < SI_LEAKAGE_INDEX0)
		return -EINVAL;

	for (i = 0; i < data->leakage_voltage.count; i++) {
		if (data->leakage_voltage.entries[i].leakage_index == index) {
			*leakage_voltage = data->leakage_voltage.entries[i].voltage;
			return 0;
		}
	}
	return -EAGAIN;
}

static int si_patch_single_dependency_table_based_on_leakage(struct pp_hwmgr *hwmgr,
				struct phm_clock_voltage_dependency_table *table)
{
	uint32_t i;
	int j;
	uint16_t leakage_voltage;

	if (table) {
		for (i = 0; i < table->count; i++) {
			switch (si_get_leakage_voltage_from_leakage_index(hwmgr,
								table->entries[i].v,
								&leakage_voltage)) {
			case 0:
				table->entries[i].v = leakage_voltage;
				break;
			case -EAGAIN:
				return -EINVAL;
			case -EINVAL:
			default:
				break;
			}
		}

		for (j = (table->count - 2); j >= 0; j--) {
			table->entries[j].v = (table->entries[j].v <= table->entries[j + 1].v) ?
				table->entries[j].v : table->entries[j + 1].v;
		}
	}
	return 0;
}

static int si_patch_dependency_tables_based_on_leakage(struct pp_hwmgr *hwmgr)
{
	int ret = 0;

	ret = si_patch_single_dependency_table_based_on_leakage(hwmgr,
				hwmgr->dyn_state.vddc_dependency_on_sclk);
	if (ret)
		pr_err("Could not patch vddc_on_sclk leakage table\n");
	ret = si_patch_single_dependency_table_based_on_leakage(hwmgr,
				hwmgr->dyn_state.vddc_dependency_on_mclk);
	if (ret)
		pr_err("Could not patch vddc_on_mclk leakage table\n");
	ret = si_patch_single_dependency_table_based_on_leakage(hwmgr,
				hwmgr->dyn_state.vddci_dependency_on_mclk);
	if (ret)
		pr_err("Could not patch vddci_on_mclk leakage table\n");
	return ret;
}

/* ---- PCIe (legacy si_get_current_pcie_speed / si_gen_pcie_gen_support) ---- */

static uint16_t si_get_current_pcie_speed(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t speed_cntl;

	/* PCIE_LC_SPEED_CNTL lives in the PCIE port space on SI
	 * (legacy RREG32_PCIE_PORT), not CGS_IND_REG__PCIE.
	 */
	speed_cntl = RREG32_PCIE_PORT(ixPCIE_LC_SPEED_CNTL) &
		     PCIE_LC_SPEED_CNTL__LC_CURRENT_DATA_RATE_MASK;
	speed_cntl >>= PCIE_LC_SPEED_CNTL__LC_CURRENT_DATA_RATE__SHIFT;

	return (uint16_t)speed_cntl;
}

enum si_pcie_gen si_gen_pcie_gen_support(uint32_t sys_mask,
						enum si_pcie_gen asic_gen,
						enum si_pcie_gen default_gen)
{
	switch (asic_gen) {
	case SI_PCIE_GEN1:
		return SI_PCIE_GEN1;
	case SI_PCIE_GEN2:
		return SI_PCIE_GEN2;
	case SI_PCIE_GEN3:
		return SI_PCIE_GEN3;
	default:
		if ((sys_mask & CAIL_PCIE_LINK_SPEED_SUPPORT_GEN3) &&
		    (default_gen == SI_PCIE_GEN3))
			return SI_PCIE_GEN3;
		else if ((sys_mask & CAIL_PCIE_LINK_SPEED_SUPPORT_GEN2) &&
			 (default_gen == SI_PCIE_GEN2))
			return SI_PCIE_GEN2;
		else
			return SI_PCIE_GEN1;
	}
	return SI_PCIE_GEN1;
}

/* ---- misc ASIC quirks ---- */

static void si_set_max_cu_value(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;

	if (hwmgr->chip_id == CHIP_VERDE) {
		switch (adev->pdev->device) {
		case 0x6820:
		case 0x6825:
		case 0x6821:
		case 0x6823:
		case 0x6827:
			data->max_cu = 10;
			break;
		case 0x682D:
		case 0x6824:
		case 0x682F:
		case 0x6826:
			data->max_cu = 8;
			break;
		case 0x6828:
		case 0x6830:
		case 0x6831:
		case 0x6838:
		case 0x6839:
		case 0x683D:
			data->max_cu = 10;
			break;
		case 0x683B:
		case 0x683F:
		case 0x6829:
			data->max_cu = 8;
			break;
		default:
			data->max_cu = 0;
			break;
		}
	} else {
		data->max_cu = 0;
	}
}

static bool si_is_special_1gb_platform(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	bool ret = false;
	uint32_t tmp, width, row, column, bank, density;
	bool is_memory_gddr5, is_special;

	tmp = cgs_read_register(hwmgr->device, mmMC_SEQ_MISC0);
	is_memory_gddr5 = (SI_MC_SEQ_MISC0_GDDR5_VALUE ==
			   ((tmp & SI_MC_SEQ_MISC0_GDDR5_MASK) >> SI_MC_SEQ_MISC0_GDDR5_SHIFT));
	is_special = (SI_MC_SEQ_MISC0_REV_ID_VALUE ==
		      ((tmp & SI_MC_SEQ_MISC0_REV_ID_MASK) >> SI_MC_SEQ_MISC0_REV_ID_SHIFT))
		& (SI_MC_SEQ_MISC0_VEN_ID_VALUE ==
		   ((tmp & SI_MC_SEQ_MISC0_VEN_ID_MASK) >> SI_MC_SEQ_MISC0_VEN_ID_SHIFT));

	cgs_write_register(hwmgr->device, mmMC_SEQ_IO_DEBUG_INDEX, 0xb);
	width = ((cgs_read_register(hwmgr->device, mmMC_SEQ_IO_DEBUG_DATA) >> 1) & 1) ? 16 : 32;

	tmp = cgs_read_register(hwmgr->device, mmMC_ARB_RAMCFG);
	row = ((tmp & MC_ARB_RAMCFG__NOOFROWS_MASK) >> MC_ARB_RAMCFG__NOOFROWS__SHIFT) + 10;
	column = ((tmp & MC_ARB_RAMCFG__NOOFCOLS_MASK) >> MC_ARB_RAMCFG__NOOFCOLS__SHIFT) + 8;
	bank = ((tmp & MC_ARB_RAMCFG__NOOFBANK_MASK) >> MC_ARB_RAMCFG__NOOFBANK__SHIFT) + 2;

	density = (1 << (row + column - 20 + bank)) * width;

	if ((adev->pdev->device == 0x6819) &&
	    is_memory_gddr5 && is_special && (density == 0x400))
		ret = true;

	return ret;
}

static void si_get_max_vddc(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint16_t vddc;

	if (amdgpu_atombios_get_max_vddc(hwmgr->adev, 0, 0, &vddc))
		data->max_vddc = 0;
	else
		data->max_vddc = vddc;
}

static void si_get_engine_memory_ss(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_atom_ss ss;

	data->sclk_ss = amdgpu_atombios_get_asic_ss_info(hwmgr->adev, &ss,
							 ASIC_INTERNAL_ENGINE_SS, 0);
	data->mclk_ss = amdgpu_atombios_get_asic_ss_info(hwmgr->adev, &ss,
							 ASIC_INTERNAL_MEMORY_SS, 0);
	if (amdgpu_si_dpm_quirks & SI_QUIRK_NO_SCLK_SS)
		data->sclk_ss = false;

	if (data->sclk_ss || data->mclk_ss)
		data->dynamic_ss = true;
	else
		data->dynamic_ss = false;
}

/* legacy si_dpm_init: fixed 4-entry vddc/dispclk table */
static int si_init_voltage_dependency_on_display_clock_table(struct pp_hwmgr *hwmgr)
{
	struct phm_clock_voltage_dependency_table *table;

	table = kzalloc(struct_size(table, entries, 4), GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	table->count = 4;
	table->entries[0].clk = 0;
	table->entries[0].v = 0;
	table->entries[1].clk = 36000;
	table->entries[1].v = 720;
	table->entries[2].clk = 54000;
	table->entries[2].v = 810;
	table->entries[3].clk = 72000;
	table->entries[3].v = 900;

	hwmgr->dyn_state.vddc_dependency_on_display_clock = table;

	return 0;
}


/* ---- VCE states (legacy si_parse_power_table tail) ---- */

static void si_init_vce_states(struct pp_hwmgr *hwmgr)
{
	const struct pp_table_func *pt = hwmgr->pptable_func;
	int i, n;

	hwmgr->num_vce_state_tables = 0;

	if (!pt->pptable_get_number_of_vce_state_table_entries ||
	    !pt->pptable_get_vce_state_table_entry)
		return;

	n = pt->pptable_get_number_of_vce_state_table_entries(hwmgr);
	if (n > AMD_MAX_VCE_LEVELS)
		n = AMD_MAX_VCE_LEVELS;

	for (i = 0; i < n; i++) {
		struct amd_vce_state *vce_state = &hwmgr->vce_states[i];
		const ATOM_PPLIB_SI_CLOCK_INFO *clock_info;
		void *ci = NULL;
		unsigned long flag = 0;

		if (pt->pptable_get_vce_state_table_entry(hwmgr, i, vce_state,
							  &ci, &flag))
			continue;
		if (!ci)
			continue;
		clock_info = ci;

		vce_state->sclk = le16_to_cpu(clock_info->usEngineClockLow) |
				  (clock_info->ucEngineClockHigh << 16);
		vce_state->mclk = le16_to_cpu(clock_info->usMemoryClockLow) |
				  (clock_info->ucMemoryClockHigh << 16);
		vce_state->clk_idx = i;
	}
	hwmgr->num_vce_state_tables = n;
}

/* ---- backend init/fini (legacy si_dpm_init) ---- */

static void si_smc_debugfs_remove(struct pp_hwmgr *hwmgr);
/* Stop the background GPU load sampler. Declared here because
 * si_hwmgr_backend_fini() has to cancel it before the backend it walks is
 * freed, and that runs long before the sampler's definition.
 */
static void si_busy_stop(struct pp_hwmgr *hwmgr);
/* The timer callback is set up in si_hwmgr_backend_init(), so it must be
 * declared before the init function.
 */
static enum hrtimer_restart si_busy_tick(struct hrtimer *t);
/* Put the VBIOS thermal state in place of the requested one, see
 * si_apply_thermal_state() and its use in
 * si_apply_state_adjust_rules().
 */
static void si_apply_thermal_state(struct pp_hwmgr *hwmgr,
				   struct pp_power_state *request);
/* The thermal work is queued from the interrupt handler, its handler
 * is set up in si_hwmgr_backend_init().
 */
static void si_thermal_work_handler(struct work_struct *work);
/* Dump one power state, see si_print_power_state().
 */
static void si_print_power_state(struct pp_hwmgr *hwmgr, const void *ps);
static int si_dpm_get_temp(struct pp_hwmgr *hwmgr);

/* ---- SMC transaction lock ----
 *
 * Reentrant by owner, see struct si_smc_lock. The owner check runs
 * unlocked on purpose: owner is only ever set to the task holding mtx and
 * cleared before mtx is dropped, so a stale read can only send a task that
 * is not the holder into mutex_lock(), which is exactly where it belongs.
 */

void si_smc_lock_init(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	mutex_init(&data->smc_lock.mtx);
	data->smc_lock.owner = NULL;
	data->smc_lock.depth = 0;
}

void si_smc_lock_fini(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	mutex_destroy(&data->smc_lock.mtx);
	data->smc_lock.owner = NULL;
	data->smc_lock.depth = 0;
}

void si_smc_lock(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	/* hwmgr->backend only exists from si_hwmgr_backend_init(), which is
	 * also where the lock is created; smu_init() before it touches no
	 * hardware, so there is nothing to serialize.
	 */
	if (!data)
		return;

	if (likely(READ_ONCE(data->smc_lock.owner) == current)) {
		data->smc_lock.depth++;
		return;
	}

	mutex_lock(&data->smc_lock.mtx);
	data->smc_lock.owner = current;
	data->smc_lock.depth = 1;
}

void si_smc_unlock(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (!data)
		return;

	if (WARN_ON_ONCE(data->smc_lock.owner != current))
		return;
	if (WARN_ON_ONCE(!data->smc_lock.depth))
		return;

	if (--data->smc_lock.depth)
		return;

	data->smc_lock.owner = NULL;
	mutex_unlock(&data->smc_lock.mtx);
}

/* Best-effort wake of a firmware this context halted: every error path out
 * of a halt/upload/resume transaction runs it so a failed switch leaves the
 * SMC running rather than permanently deaf. Only armed when the Halt was
 * actually accepted - if it was not, there is nothing to undo and the
 * recovery attempt would just burn another two timeouts on a firmware that
 * is already gone.
 */
static void si_smc_resume_after_failure(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (!data || !data->smc_halted)
		return;

	if (si_smc_resume(hwmgr))
		pr_err("si: SMC left halted after a failed transaction\n");
}

static void si_gpu_reset_work(struct work_struct *work);

static int si_hwmgr_backend_fini(struct pp_hwmgr *hwmgr)
{
	si_smc_debugfs_remove(hwmgr);
	kfree(hwmgr->dyn_state.vddc_dependency_on_display_clock);
	hwmgr->dyn_state.vddc_dependency_on_display_clock = NULL;

	if (hwmgr->backend) {
		struct si_hwmgr *data = hwmgr->backend;

		/* A GPU-reset recovery may be queued or running; wait it out
		 * before freeing the backend that owns its work struct.
		 */
		cancel_work_sync(&data->gpu_reset_work);
		cancel_work_sync(&data->thermal_work);
		si_busy_stop(hwmgr);
		kfree(data->pristine_ps);
	}
	si_smc_lock_fini(hwmgr);
	kfree(hwmgr->backend);
	hwmgr->backend = NULL;
	return 0;
}

/* pp_power_profile_mode. SMC6 has no workload hints, but the thresholds
 * it switches levels on are built by si_populate_smc_t() from a target
 * activity and a hysteresis either side of it, so a profile is those
 * three numbers. Lower activity climbs sooner, wider hysteresis stays
 * put longer; the defaults reproduce the VBIOS-derived behaviour.
 */
static const struct si_activity_profile si_default_profiles[PP_SMC_POWER_PROFILE_COUNT] = {
	[PP_SMC_POWER_PROFILE_BOOTUP_DEFAULT] = { 100, R600_AH_DFLT, R600_AH_DFLT },
	[PP_SMC_POWER_PROFILE_FULLSCREEN3D]   = {  70, R600_AH_DFLT, R600_AH_DFLT * 2 },
	[PP_SMC_POWER_PROFILE_POWERSAVING]    = { 130, R600_AH_DFLT, R600_AH_DFLT * 2 },
	[PP_SMC_POWER_PROFILE_VIDEO]          = { 120, R600_AH_DFLT * 3, R600_AH_DFLT * 3 },
	[PP_SMC_POWER_PROFILE_VR]             = {  70, R600_AH_DFLT, R600_AH_DFLT * 2 },
	[PP_SMC_POWER_PROFILE_COMPUTE]        = {  60, R600_AH_DFLT, R600_AH_DFLT * 2 },
	[PP_SMC_POWER_PROFILE_CUSTOM]         = { 100, R600_AH_DFLT, R600_AH_DFLT },
};
static int si_hwmgr_backend_init(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	struct si_hwmgr *data;
	struct atom_clock_dividers dividers;
	uint16_t vddc, vddci, mvdd;
	int ret;

	data = kzalloc(sizeof(struct si_hwmgr), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	hwmgr->backend = data;
	data->hwmgr = hwmgr;
	mutex_init(&data->busy_lock);
	hrtimer_setup(&data->busy_timer, si_busy_tick, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	si_smc_lock_init(hwmgr);
	INIT_WORK(&data->gpu_reset_work, si_gpu_reset_work);
	INIT_WORK(&data->thermal_work, si_thermal_work_handler);
	data->thermal_state_index = -1;

	data->sys_pcie_mask =
		adev->pm.pcie_gen_mask & CAIL_PCIE_LINK_SPEED_SUPPORT_MASK;
	data->force_pcie_gen = SI_PCIE_GEN_INVALID;
	data->boot_pcie_gen = si_get_current_pcie_speed(hwmgr);

	si_set_max_cu_value(hwmgr);

	si_get_max_vddc(hwmgr);
	/* Oland 0x6611 rev 0x87 (R7 350 / Radeon 430 / 520): the SMC stepping
	 * through the 400 and 730 MHz levels under a heavy load hangs the
	 * gfx ring within seconds, while a direct 300 <-> top transition is
	 * solid (tested to 1000 MHz core / 1300 MHz memory through 20 forced
	 * and 20 SMC-driven ramps with 3x glmark2 on top; every other quirk
	 * combination died within 7 ramps). Upstream's 780 MHz clamp for this
	 * device id only shrank the last step.
	 *
	 * Default to the ladder Adrenalin runs on the same board (GPU-Z):
	 * the full VBIOS ladder with the level below the top scaled by the
	 * OD ratios at its stock voltage, see si_apply_state_adjust_rules().
	 * amdgpu.si_dpm_quirks=0x10 gets the plain two-level ladder,
	 * =0x100 the unscaled VBIOS one.
	 */
	data->dpm_quirks = amdgpu_si_dpm_quirks;
	if (hwmgr->chip_id == CHIP_OLAND && adev->pdev->device == 0x6611 &&
	    adev->pdev->revision == 0x87 &&
	    !(data->dpm_quirks & (SI_QUIRK_FULL_LADDER |
				  SI_QUIRK_TWO_LEVEL_LADDER |
				  SI_QUIRK_DROP_LEVEL_BELOW_TOP))) {
		data->dpm_quirks |= SI_QUIRK_SCALED_MID_LEVEL;
		dev_info(adev->dev, "si: Windows OD-scaled DPM ladder for Oland 0x6611 rev 0x87 (si_dpm_quirks=0x10 two-level, 0x100 unscaled ladder)\n");
	}

	si_get_leakage_vddc(hwmgr);

	/* Leakage-indexed entries in the VDDC dependency tables.
	 *
	 * Legacy si_dpm_init() (and radeon before it) patches these before
	 * amdgpu_parse_extended_power_table() has parsed the tables, so the
	 * patch has always been a no-op there: entries stay as raw 0xff0x
	 * values, si_apply_voltage_dependency_rules() reads them as an
	 * impossibly high voltage and clamps such levels to max_voltage, and
	 * si_get_std_voltage_value() never matches them, which lowers the
	 * top level's std_vddc/PwrEfficiencyRatio and with it PowerTune's
	 * power estimate. On Oland 0x6611 rev 0x87 that accidental extra
	 * voltage on the 730 MHz level is what keeps the FULL ladder's
	 * 2<->3 transitions alive under load (resolving it to its real
	 * 1100 mV hangs the gfx ring within seconds), so the unscaled full
	 * ladder keeps upstream's behaviour. A reshaped ladder gets the
	 * correctly resolved tables, which is also what puts the OD-scaled
	 * level at the 1100 mV Windows runs it at, and PowerTune estimates
	 * the top level's power the way the VBIOS (and Catalyst) intend,
	 * i.e. throttling a power virus earlier instead of cooking the
	 * board.
	 */
	if (!(hwmgr->chip_id == CHIP_OLAND &&
	      adev->pdev->device == 0x6611 &&
	      adev->pdev->revision == 0x87 &&
	      !(data->dpm_quirks & SI_QUIRK_RESHAPED_LADDER)))
		si_patch_dependency_tables_based_on_leakage(hwmgr);

	/* what the VBIOS hands us for the clock/voltage envelope, for
	 * comparing against what another OS runs this board at
	 */
	{
		struct phm_clock_voltage_dependency_table *dep;
		unsigned int i;

		dev_info(adev->dev, "si vbios max vddc %u mV, %u leakage entries\n",
			 data->max_vddc, data->leakage_voltage.count);
		for (i = 0; i < data->leakage_voltage.count; i++)
			dev_info(adev->dev, "si   leakage idx 0x%x -> %u mV\n",
				 data->leakage_voltage.entries[i].leakage_index,
				 data->leakage_voltage.entries[i].voltage);
		dep = hwmgr->dyn_state.vddc_dependency_on_sclk;
		for (i = 0; dep && i < dep->count; i++)
			dev_info(adev->dev, "si   vddc_on_sclk[%u]: %u MHz -> %u mV\n", i,
				 dep->entries[i].clk / 100, dep->entries[i].v);
		dep = hwmgr->dyn_state.vddci_dependency_on_mclk;
		for (i = 0; dep && i < dep->count; i++)
			dev_info(adev->dev, "si   vddci_on_mclk[%u]: %u MHz -> %u mV\n", i,
				 dep->entries[i].clk / 100, dep->entries[i].v);
		dep = hwmgr->dyn_state.vddc_dependency_on_mclk;
		for (i = 0; dep && i < dep->count; i++)
			dev_info(adev->dev, "si   vddc_on_mclk[%u]: %u MHz -> %u mV\n", i,
				 dep->entries[i].clk / 100, dep->entries[i].v);
	}

	data->acpi_vddc = 0;
	data->acpi_vddci = 0;
	data->min_vddc_in_table = 0xffff;
	data->max_vddc_in_table = 0;

	/* VBIOS boot state: legacy si_parse_pplib_clock_info overrides the
	 * boot performance level with these in place of the table values.
	 */
	amdgpu_atombios_get_default_voltages(adev, &vddc, &vddci, &mvdd);
	data->vbios_boot_state.sclk_bootup_value = adev->clock.default_sclk;
	data->vbios_boot_state.mclk_bootup_value = adev->clock.default_mclk;
	data->vbios_boot_state.vddc_bootup_value = vddc;
	data->vbios_boot_state.vddci_bootup_value = vddci;
	data->vbios_boot_state.mvdd_bootup_value = mvdd;
	data->mvdd_bootup_value = mvdd;

	/* legacy adev->pm.dpm.tdp_od_limit / power_control: PowerPlay
	 * keeps them in platform_descriptor (processpptables
	 * init_dpm2_parameters). Oland OverDrive: guarantee +20% TDP
	 * headroom even if the BIOS table reports a smaller (or zero)
	 * OD limit.
	 */
	data->tdp_od_limit = hwmgr->platform_descriptor.TDPODLimit;
	data->power_control = phm_cap_enabled(hwmgr->platform_descriptor.platformCaps,
					      PHM_PlatformCaps_PowerControl);
	data->stable_pstate_sclk_dpm_percentage = 75;
	if (hwmgr->chip_id == CHIP_OLAND) {
		if (data->tdp_od_limit < SI_OLAND_OD_TDP_MAX) {
			data->tdp_od_limit = SI_OLAND_OD_TDP_MAX;
			hwmgr->platform_descriptor.TDPODLimit = SI_OLAND_OD_TDP_MAX;
			data->power_control = true;
			phm_cap_set(hwmgr->platform_descriptor.platformCaps,
				    PHM_PlatformCaps_PowerControl);
		}
		phm_cap_set(hwmgr->platform_descriptor.platformCaps,
			    PHM_PlatformCaps_DisableSMUUVDHandshake);
	}
	data->medium_state_down_hyst_timeout = 0;
	data->od_sclk = 0;
	data->od_mclk = 0;
	data->od_tdp = 0;
	data->od_levels_mask = 0;
	data->manual_level_mask = 0;

	memcpy(data->profile, si_default_profiles, sizeof(data->profile));
	hwmgr->power_profile_mode = PP_SMC_POWER_PROFILE_BOOTUP_DEFAULT;
	hwmgr->default_power_profile_mode = PP_SMC_POWER_PROFILE_BOOTUP_DEFAULT;

	/* pp_get/set_power_limit() work in Watts against these; the OD
	 * ceiling is default_power_limit * (100 + TDPODLimit) / 100.
	 */
	hwmgr->default_power_limit = hwmgr->platform_descriptor.TDPLimit;
	hwmgr->power_limit = hwmgr->default_power_limit;

	ret = si_init_voltage_dependency_on_display_clock_table(hwmgr);
	if (ret)
		goto fail;

	pp_tables_get_response_times(hwmgr, &data->voltage_response_time,
				     &data->backbias_response_time);
	if (data->voltage_response_time == 0)
		data->voltage_response_time = SI_VOLTAGERESPONSETIME_DFLT;
	if (data->backbias_response_time == 0)
		data->backbias_response_time = SI_BACKBIASRESPONSETIME_DFLT;

	/* VR-Hot and AC/DC transition GPIO resolution & conflict detection (FUN_1419abd70) */
	{
		pp_atomctrl_gpio_pin_assignment vrhot_pin, acdc_pin;
		bool has_vrhot_pin = atomctrl_get_pp_assign_pin(hwmgr, VDDC_VRHOT_GPIO_PINID, &vrhot_pin);
		bool has_acdc_pin = atomctrl_get_pp_assign_pin(hwmgr, PP_AC_DC_SWITCH_GPIO_PINID, &acdc_pin);
		bool vrhot_cap = phm_cap_enabled(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_RegulatorHot);
		bool acdc_cap = phm_cap_enabled(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_AutomaticDCTransition);
		bool vrhot_configurable = phm_cap_enabled(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_VRHotGPIOConfigurable);

		if (has_vrhot_pin) {
			data->vr_hot_gpio = vrhot_pin.uc_gpio_pin_bit_shift;
			data->vr_hot_gpio_valid = true;
		} else if (vrhot_configurable && data->backbias_response_time != 0) {
			data->vr_hot_gpio = (uint8_t)data->backbias_response_time;
			data->vr_hot_gpio_valid = true;
		} else {
			data->vr_hot_gpio = 0;
			data->vr_hot_gpio_valid = false;
		}

		if (vrhot_cap && acdc_cap) {
			if (!vrhot_configurable && !has_vrhot_pin) {
				dev_warn(adev->dev, "si: Misconfiguration: Throttling was enabled on both AC->DC and 'Regulator Hot' events. Disabling both!\n");
				phm_cap_unset(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_RegulatorHot);
				phm_cap_unset(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_AutomaticDCTransition);
			} else if (data->vr_hot_gpio_valid && data->vr_hot_gpio == 5 &&
				   (!has_acdc_pin || acdc_pin.uc_gpio_pin_bit_shift == 5)) {
				dev_warn(adev->dev, "si: Both VR_Hot and AC/DC transition try to use GPIO pin 5, disabling VR_Hot\n");
				phm_cap_unset(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_RegulatorHot);
				phm_cap_unset(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_AutomaticDCTransition);
			}
		} else if (vrhot_cap && has_vrhot_pin && has_acdc_pin &&
			   vrhot_pin.uc_gpio_pin_bit_shift == 5 && acdc_pin.uc_gpio_pin_bit_shift == 5) {
			dev_warn(adev->dev, "si: Both VR_Hot and AC/DC transition try to use GPIO pin 5, disabling VR_Hot\n");
			phm_cap_unset(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_RegulatorHot);
		}

		dev_info(adev->dev, "si: thermal/GPIO: VRHot %s (pin %u, valid=%d), AC/DC %s (pin %u), RegulatorHot=%d, AutoDC=%d\n",
			 has_vrhot_pin ? "found" : "none",
			 data->vr_hot_gpio, data->vr_hot_gpio_valid,
			 has_acdc_pin ? "found" : "none",
			 has_acdc_pin ? acdc_pin.uc_gpio_pin_bit_shift : 0,
			 phm_cap_enabled(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_RegulatorHot),
			 phm_cap_enabled(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_AutomaticDCTransition));
	}

	ret = amdgpu_atombios_get_clock_dividers(adev, COMPUTE_ENGINE_PLL_PARAM,
						 0, false, &dividers);
	if (!ret)
		data->ref_div = dividers.ref_div + 1;
	else
		data->ref_div = SI_REFERENCEDIVIDER_DFLT;

	data->smu_uvd_hs = false;

	data->mclk_strobe_mode_threshold = 40000;
	if (si_is_special_1gb_platform(hwmgr))
		data->mclk_stutter_mode_threshold = 0;
	else
		data->mclk_stutter_mode_threshold = data->mclk_strobe_mode_threshold;
	data->mclk_edc_enable_threshold = 40000;
	data->mclk_edc_wr_enable_threshold = 40000;

	data->mclk_rtt_mode_threshold = data->mclk_edc_wr_enable_threshold;

	data->voltage_control =
		amdgpu_atombios_is_voltage_gpio(adev, SET_VOLTAGE_TYPE_ASIC_VDDC,
						VOLTAGE_OBJ_GPIO_LUT);
	if (!data->voltage_control) {
		data->voltage_control_svi2 =
			amdgpu_atombios_is_voltage_gpio(adev, SET_VOLTAGE_TYPE_ASIC_VDDC,
							VOLTAGE_OBJ_SVID2);
		if (data->voltage_control_svi2)
			amdgpu_atombios_get_svi2_info(adev, SET_VOLTAGE_TYPE_ASIC_VDDC,
						      &data->svd_gpio_id,
						      &data->svc_gpio_id);
	}

	data->mvdd_control =
		amdgpu_atombios_is_voltage_gpio(adev, SET_VOLTAGE_TYPE_ASIC_MVDDC,
						VOLTAGE_OBJ_GPIO_LUT);

	data->vddci_control =
		amdgpu_atombios_is_voltage_gpio(adev, SET_VOLTAGE_TYPE_ASIC_VDDCI,
						VOLTAGE_OBJ_GPIO_LUT);
	if (!data->vddci_control)
		data->vddci_control_svi2 =
			amdgpu_atombios_is_voltage_gpio(adev, SET_VOLTAGE_TYPE_ASIC_VDDCI,
							VOLTAGE_OBJ_SVID2);

	data->vddc_phase_shed_control =
		amdgpu_atombios_is_voltage_gpio(adev, SET_VOLTAGE_TYPE_ASIC_VDDC,
						VOLTAGE_OBJ_PHASE_LUT);

	si_get_engine_memory_ss(hwmgr);

	data->asi = SI_ASI_DFLT;
	data->pasi = SI_HASI_DFLT;
	data->vrc = SI_VRC_DFLT;

	data->sclk_deep_sleep = true;
	data->sclk_deep_sleep_above_low = false;

	/* legacy: adev->pm.int_thermal_type != THERMAL_TYPE_NONE */
	data->thermal_protection =
		(hwmgr->thermal_controller.ucType != ATOM_PP_THERMALCONTROLLER_NONE);

	/* ATOM_PP_THERMALCONTROLLER_EMC2103_WITH_INTERNAL: keep internal SMU protection */
	if (hwmgr->thermal_controller.ucType == ATOM_PP_THERMALCONTROLLER_EMC2103_WITH_INTERNAL) {
		dev_info(adev->dev, "si: EMC2103 external thermal/fan controller at I2C line %u addr 0x%02x with internal SMU protection\n",
			 hwmgr->thermal_controller.ucI2cLine,
			 hwmgr->thermal_controller.ucI2cAddress >> 1);
	}

	data->dynamic_ac_timing = true;

#if defined(CONFIG_ACPI)
	data->pcie_performance_request =
		amdgpu_acpi_is_pcie_performance_request_supported(adev);
#else
	data->pcie_performance_request = false;
#endif

	hwmgr->dyn_state.mclk_sclk_ratio = 4;
	hwmgr->dyn_state.sclk_mclk_delta = 15000;
	hwmgr->dyn_state.vddc_vddci_delta = 200;
	hwmgr->dyn_state.valid_sclk_values = NULL;
	hwmgr->dyn_state.valid_mclk_values = NULL;

	si_initialize_powertune_defaults(hwmgr);

	si_init_vce_states(hwmgr);

	data->fan_ctrl_is_in_default_mode = true;
	hwmgr->fan_ctrl_is_in_default_mode = true;

	/* Oland-first: OD is the user-visible legacy feature, keep it on.
	 * Other SI dies default the same until per-ASIC validation.
	 */
	hwmgr->od_enabled = true;

	hwmgr->platform_descriptor.hardwareActivityPerformanceLevels =
						SI_MAX_HARDWARE_POWERLEVELS;
	hwmgr->platform_descriptor.hardwarePerformanceLevels = 2;
	hwmgr->platform_descriptor.minimumClocksReductionPercentage = 50;
	hwmgr->platform_descriptor.vbiosInterruptId = 0x20000400; /* IRQ_SOURCE1_SW_INT */
	hwmgr->platform_descriptor.clockStep.engineClock = 500;
	hwmgr->platform_descriptor.clockStep.memoryClock = 500;

	return 0;
fail:
	si_hwmgr_backend_fini(hwmgr);
	return ret;
}

/* ---- power state table (legacy si_parse_power_table) ---- */

static int si_get_num_of_pp_table_entries(struct pp_hwmgr *hwmgr)
{
	unsigned long ret = 0;
	int result;

	result = pp_tables_get_num_of_entries(hwmgr, &ret);
	return result ? 0 : ret;
}

static int si_get_power_state_size(struct pp_hwmgr *hwmgr)
{
	return sizeof(struct si_power_state);
}

static bool si_is_uvd_state(const struct pp_power_state *ps)
{
	/* legacy r600_is_uvd_state() on classification/classification2 */
	return !!(ps->classification.flags & (PP_StateClassificationFlag_Uvd |
					      PP_StateClassificationFlag_HD2 |
					      PP_StateClassificationFlag_UvdHD |
					      PP_StateClassificationFlag_UvdSD |
					      PP_StateClassificationFlag_UvdMVC));
}

/* legacy si_parse_pplib_clock_info(), one call per DPM level. */
static int si_get_pp_table_entry_callback(struct pp_hwmgr *hwmgr,
					  struct pp_hw_power_state *hw_ps,
					  unsigned int index,
					  const void *clock_info)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct si_power_state *ps = cast_phw_si_power_state(hw_ps);
	const ATOM_PPLIB_SI_CLOCK_INFO *si_clk_info = clock_info;
	struct si_performance_level *pl;
	uint16_t leakage_voltage;
	int ret;

	if (!ps)
		return -EINVAL;

	/* legacy si_parse_power_table: at most SISLANDS_MAX_HARDWARE_POWERLEVELS */
	if (index >= SI_MAX_HARDWARE_POWERLEVELS)
		return 0;

	PP_ASSERT_WITH_CODE(
		(ps->performance_level_count < smum_get_mac_definition(hwmgr, SMU_MAX_LEVELS_GRAPHICS)),
		"Performance levels exceeds SMC limit!",
		return -EINVAL);

	pl = &ps->performance_levels[ps->performance_level_count++];

	pl->sclk = le16_to_cpu(si_clk_info->usEngineClockLow);
	pl->sclk |= si_clk_info->ucEngineClockHigh << 16;
	pl->mclk = le16_to_cpu(si_clk_info->usMemoryClockLow);
	pl->mclk |= si_clk_info->ucMemoryClockHigh << 16;

	pl->vddc = le16_to_cpu(si_clk_info->usVDDC);
	pl->vddci = le16_to_cpu(si_clk_info->usVDDCI);
	pl->flags = le32_to_cpu(si_clk_info->ulFlags);
	pl->pcie_gen = si_gen_pcie_gen_support(data->sys_pcie_mask,
					       data->boot_pcie_gen,
					       si_clk_info->ucPCIEGen);

	/* patch up vddc if necessary */
	ret = si_get_leakage_voltage_from_leakage_index(hwmgr, pl->vddc,
							&leakage_voltage);
	if (ret == 0)
		pl->vddc = leakage_voltage;

	if (data->min_vddc_in_table > pl->vddc)
		data->min_vddc_in_table = pl->vddc;

	if (data->max_vddc_in_table < pl->vddc)
		data->max_vddc_in_table = pl->vddc;

	return 0;
}

/* Called by pp_tables_get_entry() for the boot-classified state, i.e.
 * the "patch up boot state" branch of legacy si_parse_pplib_clock_info.
 */
static int si_patch_boot_state(struct pp_hwmgr *hwmgr,
			       struct pp_hw_power_state *hw_ps)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct si_power_state *ps = cast_phw_si_power_state(hw_ps);
	struct si_performance_level *pl;
	uint32_t i;

	if (!ps)
		return -EINVAL;

	if (ps->performance_level_count == 0)
		return -EINVAL;

	/* legacy patches every level parsed for the boot state; the VBIOS
	 * boot state carries one level, keep the loop for parity.
	 */
	for (i = 0; i < ps->performance_level_count; i++) {
		pl = &ps->performance_levels[i];
		pl->mclk = data->vbios_boot_state.mclk_bootup_value;
		pl->sclk = data->vbios_boot_state.sclk_bootup_value;
		pl->vddc = data->vbios_boot_state.vddc_bootup_value;
		pl->vddci = data->vbios_boot_state.vddci_bootup_value;
	}

	if (data->baco_ps.performance_level_count == 0) {
		memcpy(&data->baco_ps, ps, sizeof(struct si_power_state));
		data->baco_ps.performance_level_count = 1;
	}

	return 0;
}

static int si_get_pp_table_entry(struct pp_hwmgr *hwmgr,
				 unsigned long entry_index,
				 struct pp_power_state *state)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct si_power_state *ps;
	struct si_performance_level *pl;
	int result;
	unsigned int i;

	/* pp_power_state is allocated with get_power_state_size() extra
	 * bytes after .hardware (psm_init_power_state_table), so the full
	 * si_power_state lives there. Derive the pointer from the state
	 * base + offsetof rather than &state->hardware so FORTIFY does
	 * not flag the memset as a write past the 4-byte member.
	 */
	ps = (struct si_power_state *)((uint8_t *)state +
				       offsetof(struct pp_power_state, hardware));
	memset(ps, 0x00, sizeof(*ps));

	state->hardware.magic = PHM_SIslands_Magic;

	result = pp_tables_get_entry(hwmgr, entry_index, state,
				     si_get_pp_table_entry_callback);
	if (result)
		return result;

	/* legacy si_parse_pplib_non_clock_info: pre-VER2 tables have no
	 * VCLK/DCLK, UVD states fall back to the RV770 defaults.
	 */
	if (state->uvd_clocks.VCLK == 0 && state->uvd_clocks.DCLK == 0 &&
	    si_is_uvd_state(state)) {
		state->uvd_clocks.VCLK = SI_DEFAULT_VCLK_FREQ;
		state->uvd_clocks.DCLK = SI_DEFAULT_DCLK_FREQ;
	}
	ps->vclk = state->uvd_clocks.VCLK;
	ps->dclk = state->uvd_clocks.DCLK;

	/* set DC compatible flag if this state supports DC */
	if (!state->validation.disallowOnDC)
		ps->dc_compatible = true;

	if (ps->performance_level_count == 0)
		return 0;

	pl = &ps->performance_levels[0];

	if (state->classification.flags & PP_StateClassificationFlag_ACPI) {
		data->acpi_vddc = pl->vddc;
		data->acpi_vddci = pl->vddci;
		data->acpi_pcie_gen = pl->pcie_gen;
	}

	if (state->classification.flags & PP_StateClassificationFlag_ULV) {
		struct amdgpu_device *adev = hwmgr->adev;

		/* Disable ULV only on Tahiti A0 (rev 0); enable when VBIOS provides VDDC */
		data->ulv.supported = !(hwmgr->chip_id == CHIP_TAHITI &&
					adev->rev_id == 0) && (pl->vddc != 0);
		data->ulv.pl = *pl;
		data->ulv.one_pcie_lane_in_ulv = false;
		data->ulv.volt_change_delay = SI_ULVVOLTAGECHANGEDELAY_DFLT;
		data->ulv.cg_ulv_parameter = SI_CGULVPARAMETER_DFLT;
		data->ulv.cg_ulv_control = SI_CGULVCONTROL_DFLT;
	}

	if (!(state->classification.flags & (PP_StateClassificationFlag_ULV |
					     PP_StateClassificationFlag_ACPI))) {
		if (data->baco_ps.performance_level_count == 0 ||
		    (pl->sclk <= data->baco_ps.performance_levels[0].sclk &&
		     pl->mclk <= data->baco_ps.performance_levels[0].mclk)) {
			memcpy(&data->baco_ps, ps, sizeof(struct si_power_state));
			data->baco_ps.performance_level_count = 1;
		}
	}

	if (state->classification.ui_label == PP_StateUILabel_Performance) {
		/* legacy takes the last parsed level of the performance
		 * state (the loop overwrites per level).
		 */
		pl = &ps->performance_levels[ps->performance_level_count - 1];
		hwmgr->dyn_state.max_clock_voltage_on_ac.sclk = pl->sclk;
		hwmgr->dyn_state.max_clock_voltage_on_ac.mclk = pl->mclk;
		hwmgr->dyn_state.max_clock_voltage_on_ac.vddc = pl->vddc;
		hwmgr->dyn_state.max_clock_voltage_on_ac.vddci = pl->vddci;

		/* Populate UMD P-state clocks (in MHz; pp_dpm_read_sensor
		 * multiplies by 100 to return 10 kHz units).
		 */
		hwmgr->pstate_sclk_peak = pl->sclk / 100;
		hwmgr->pstate_mclk_peak = pl->mclk / 100;
		pl = &ps->performance_levels[ps->performance_level_count > 1 ?
					     ps->performance_level_count - 2 : 0];
		hwmgr->pstate_sclk = pl->sclk / 100;
		hwmgr->pstate_mclk = pl->mclk / 100;
	} else if (state->classification.ui_label == PP_StateUILabel_Battery) {
		/* legacy si_parse_pplib_clock_info(): a state classified
		 * ATOM_PPLIB_CLASSIFICATION_UI_BATTERY feeds the clock and
		 * voltage limits that apply while the GPU runs on battery.
		 * The limits are a maximum over all the states, so a limit
		 * the VBIOS limit table already provided is kept.
		 */
		pl = &ps->performance_levels[ps->performance_level_count - 1];
		if (pl->sclk > hwmgr->dyn_state.max_clock_voltage_on_dc.sclk)
			hwmgr->dyn_state.max_clock_voltage_on_dc.sclk = pl->sclk;
		if (pl->mclk > hwmgr->dyn_state.max_clock_voltage_on_dc.mclk)
			hwmgr->dyn_state.max_clock_voltage_on_dc.mclk = pl->mclk;
		if (pl->vddc > hwmgr->dyn_state.max_clock_voltage_on_dc.vddc)
			hwmgr->dyn_state.max_clock_voltage_on_dc.vddc = pl->vddc;
		if (pl->vddci > hwmgr->dyn_state.max_clock_voltage_on_dc.vddci)
			hwmgr->dyn_state.max_clock_voltage_on_dc.vddci = pl->vddci;
	}

	ps->vbios_level_count = ps->performance_level_count;

	/* the VBIOS levels as parsed, before any of the adjust-rule clamps
	 * (the Oland 0x6611 rev 0x87 780 MHz cap among them)
	 */
	dev_info(((struct amdgpu_device *)hwmgr->adev)->dev,
		 "si vbios state %lu (ui label %u, class 0x%x): %u levels\n",
		 entry_index, state->classification.ui_label,
		 state->classification.flags, ps->performance_level_count);
	for (i = 0; i < ps->performance_level_count; i++)
		dev_info(((struct amdgpu_device *)hwmgr->adev)->dev,
			 "si   vbios level %u: sclk %u mclk %u vddc %u vddci %u pcie gen%u\n",
			 i,
			 ps->performance_levels[i].sclk / 100,
			 ps->performance_levels[i].mclk / 100,
			 ps->performance_levels[i].vddc,
			 ps->performance_levels[i].vddci,
			 ps->performance_levels[i].pcie_gen + 1);

	return 0;
}

/* ---- clocks / OD / misc hooks ---- */

static uint32_t si_dpm_get_sclk(struct pp_hwmgr *hwmgr, bool low)
{
	struct pp_power_state *ps = hwmgr->request_ps;
	struct si_power_state *si_ps;

	if (!ps)
		return 0;

	si_ps = cast_phw_si_power_state(&ps->hardware);
	if (!si_ps || si_ps->performance_level_count == 0)
		return 0;

	if (low)
		return si_ps->performance_levels[0].sclk;
	else
		return si_ps->performance_levels[si_ps->performance_level_count - 1].sclk;
}

static uint32_t si_dpm_get_mclk(struct pp_hwmgr *hwmgr, bool low)
{
	struct pp_power_state *ps = hwmgr->request_ps;
	struct si_power_state *si_ps;

	if (!ps)
		return 0;

	si_ps = cast_phw_si_power_state(&ps->hardware);
	if (!si_ps || si_ps->performance_level_count == 0)
		return 0;

	if (low)
		return si_ps->performance_levels[0].mclk;
	else
		return si_ps->performance_levels[si_ps->performance_level_count - 1].mclk;
}

/* Oland OverDrive sysfs semantics, preserved from legacy si_dpm.c:
 * pp_sclk_od / pp_mclk_od are absolute MHz (0 = disabled), not the
 * CI percent delta. Stored internally in 10 kHz units.
 */
static bool si_oland_is_overdrive_supported(struct pp_hwmgr *hwmgr)
{
	return hwmgr->chip_id == CHIP_OLAND;
}

static int si_get_sclk_od(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (!si_oland_is_overdrive_supported(hwmgr))
		return -EOPNOTSUPP;

	return (int)(data->od_sclk / 100);
}

static int si_set_sclk_od(struct pp_hwmgr *hwmgr, uint32_t value)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t min_sclk = hwmgr->dyn_state.max_clock_voltage_on_ac.sclk ?
		hwmgr->dyn_state.max_clock_voltage_on_ac.sclk :
		data->vbios_boot_state.sclk_bootup_value;
	uint32_t od_clk;

	if (!si_oland_is_overdrive_supported(hwmgr))
		return -EOPNOTSUPP;
	if (value == 0) {
		data->od_sclk = 0;
		return 0;
	}
	if (value > SI_OLAND_OD_SCLK_MAX / 100)
		return -EINVAL;
	od_clk = value * 100;
	if (od_clk < min_sclk || od_clk > SI_OLAND_OD_SCLK_MAX)
		return -EINVAL;
	data->od_sclk = od_clk;
	pr_debug("si pp_sclk_od <- %u MHz\n", value);
	return 0;
}

static int si_get_mclk_od(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (!si_oland_is_overdrive_supported(hwmgr))
		return -EOPNOTSUPP;

	return (int)(data->od_mclk / 100);
}

static int si_set_mclk_od(struct pp_hwmgr *hwmgr, uint32_t value)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t min_mclk = hwmgr->dyn_state.max_clock_voltage_on_ac.mclk ?
		hwmgr->dyn_state.max_clock_voltage_on_ac.mclk :
		data->vbios_boot_state.mclk_bootup_value;
	uint32_t od_clk;

	if (!si_oland_is_overdrive_supported(hwmgr))
		return -EOPNOTSUPP;
	if (value == 0) {
		data->od_mclk = 0;
		return 0;
	}
	if (value > SI_OLAND_OD_MCLK_MAX / 100)
		return -EINVAL;
	od_clk = value * 100;
	if (od_clk < min_mclk || od_clk > SI_OLAND_OD_MCLK_MAX)
		return -EINVAL;
	data->od_mclk = od_clk;
	pr_debug("si pp_mclk_od <- %u MHz\n", value);
	return 0;
}

/* ---- state adjust rules (legacy btc_* helpers + si_apply_state_adjust_rules) ---- */

static uint16_t si_find_voltage(struct atom_voltage_table *table, uint16_t voltage)
{
	unsigned int i;

	/* voltage tables are built by si_construct_voltage_tables() during
	 * DPM enable; before that, leave the request untouched.
	 */
	if (table->count == 0)
		return voltage;

	for (i = 0; i < table->count; i++)
		if (voltage <= table->entries[i].value)
			return table->entries[i].value;

	return table->entries[table->count - 1].value;
}

static uint32_t si_find_valid_clock(struct phm_clock_array *clocks,
				    uint32_t max_clock, uint32_t requested_clock)
{
	unsigned int i;

	if ((clocks == NULL) || (clocks->count == 0))
		return (requested_clock < max_clock) ? requested_clock : max_clock;

	for (i = 0; i < clocks->count; i++) {
		if (clocks->values[i] >= requested_clock)
			return (clocks->values[i] < max_clock) ? clocks->values[i] : max_clock;
	}

	return (clocks->values[clocks->count - 1] < max_clock) ?
		clocks->values[clocks->count - 1] : max_clock;
}

static void si_get_max_clock_from_voltage_dependency_table(
			struct phm_clock_voltage_dependency_table *table,
			uint32_t *max_clock)
{
	uint32_t i, clock = 0;

	if ((table == NULL) || (table->count == 0)) {
		*max_clock = clock;
		return;
	}

	for (i = 0; i < table->count; i++) {
		if (clock < table->entries[i].clk)
			clock = table->entries[i].clk;
	}
	*max_clock = clock;
}

static void si_apply_voltage_dependency_rules(
			struct phm_clock_voltage_dependency_table *table,
			uint32_t clock, uint16_t max_voltage, uint16_t *voltage)
{
	uint32_t i;

	if ((table == NULL) || (table->count == 0))
		return;

	for (i = 0; i < table->count; i++) {
		if (clock <= table->entries[i].clk) {
			if (*voltage < table->entries[i].v)
				*voltage = (uint16_t)((table->entries[i].v < max_voltage) ?
					   table->entries[i].v : max_voltage);
			return;
		}
	}

	*voltage = (*voltage > max_voltage) ? *voltage : max_voltage;
}

static void si_adjust_clock_combinations(struct pp_hwmgr *hwmgr,
			const struct phm_clock_and_voltage_limits *max_limits,
			struct si_performance_level *pl)
{
	struct phm_dynamic_state_info *dyn = &hwmgr->dyn_state;

	if ((pl->mclk == 0) || (pl->sclk == 0))
		return;

	if (pl->mclk == pl->sclk)
		return;

	if (pl->mclk > pl->sclk) {
		if (((pl->mclk + (pl->sclk - 1)) / pl->sclk) > dyn->mclk_sclk_ratio)
			pl->sclk = si_find_valid_clock(dyn->valid_sclk_values,
						       max_limits->sclk,
						       (pl->mclk +
							(dyn->mclk_sclk_ratio - 1)) /
						       dyn->mclk_sclk_ratio);
	} else {
		if ((pl->sclk - pl->mclk) > dyn->sclk_mclk_delta)
			pl->mclk = si_find_valid_clock(dyn->valid_mclk_values,
						       max_limits->mclk,
						       pl->sclk -
						       dyn->sclk_mclk_delta);
	}
}

static void si_apply_voltage_delta_rules(struct pp_hwmgr *hwmgr,
					 uint16_t max_vddc, uint16_t max_vddci,
					 uint16_t *vddc, uint16_t *vddci)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t delta = hwmgr->dyn_state.vddc_vddci_delta;
	uint16_t new_voltage;

	if ((0 == *vddc) || (0 == *vddci))
		return;

	if (*vddc > *vddci) {
		if ((*vddc - *vddci) > delta) {
			new_voltage = si_find_voltage(&data->vddci_voltage_table,
						      (*vddc - delta));
			*vddci = (new_voltage < max_vddci) ? new_voltage : max_vddci;
		}
	} else {
		if ((*vddci - *vddc) > delta) {
			new_voltage = si_find_voltage(&data->vddc_voltage_table,
						      (*vddci - delta));
			*vddc = (new_voltage < max_vddc) ? new_voltage : max_vddc;
		}
	}
}

static uint16_t si_get_lower_of_leakage_and_vce_voltage(struct pp_hwmgr *hwmgr,
							uint16_t vce_voltage)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint16_t highest_leakage = 0;
	int i;

	for (i = 0; i < data->leakage_voltage.count; i++) {
		if (highest_leakage < data->leakage_voltage.entries[i].voltage)
			highest_leakage = data->leakage_voltage.entries[i].voltage;
	}

	if (data->leakage_voltage.count && (highest_leakage < vce_voltage))
		return highest_leakage;

	return vce_voltage;
}

static int si_get_vce_clock_voltage(struct pp_hwmgr *hwmgr,
				    uint32_t evclk, uint32_t ecclk, uint16_t *voltage)
{
	struct phm_vce_clock_voltage_dependency_table *table =
		hwmgr->dyn_state.vce_clock_voltage_dependency_table;
	uint32_t i;
	int ret = -EINVAL;

	if (((evclk == 0) && (ecclk == 0)) ||
	    (table == NULL) || (table->count == 0)) {
		*voltage = 0;
		return 0;
	}

	for (i = 0; i < table->count; i++) {
		if ((evclk <= table->entries[i].evclk) &&
		    (ecclk <= table->entries[i].ecclk)) {
			*voltage = table->entries[i].v;
			ret = 0;
			break;
		}
	}

	/* if no match return the highest voltage */
	if (ret)
		*voltage = table->entries[table->count - 1].v;

	*voltage = si_get_lower_of_leakage_and_vce_voltage(hwmgr, *voltage);

	return ret;
}

static bool si_dpm_vblank_too_short(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t vblank_time = hwmgr->display_config->min_vblank_time;
	/* we never hit the non-gddr5 limit so disable it */
	uint32_t switch_limit = adev->gmc.vram_type == AMDGPU_VRAM_TYPE_GDDR5 ? 450 : 0;

	/* Consider zero vblank time too short and disable MCLK switching.
	 * Note that the vblank time is set to maximum when no displays are attached,
	 * so we'll still enable MCLK switching in that case.
	 */
	if (vblank_time == 0)
		return true;
	else if (vblank_time < switch_limit)
		return true;
	else
		return false;
}

/* PowerPlay adjusts hwmgr->request_ps in place and re-adjusts that same
 * copy on every READJUST/DISPLAY_CONFIG task. The SI rules are not
 * idempotent (the Oland SCLK clamp cuts an OD top back to 780 MHz, OD
 * then scales the level below from that, levels get pinned to the top
 * MCLK when switching is disabled), so start from the pristine pptable
 * entry each time, the way legacy ni_update_requested_ps() re-copied
 * adev->pm.dpm.requested_ps. While UVD is active the UVD classified
 * state is used instead, mirroring legacy
 * amdgpu_dpm_pick_power_state(POWER_STATE_TYPE_INTERNAL_UVD).
 *
 * The pristine entries are a copy of hwmgr->ps taken before the first
 * adjust: ENABLE_USER_STATE (a power_dpm_state write) hands us the table
 * entry itself as the request, so adjusting it in place rewrote the
 * table every later re-seed copies from - "vbios 780/1100 -> 998/1298"
 * for the level below the top after one power_dpm_state=performance.
 */
static void si_reseed_request_state(struct pp_hwmgr *hwmgr,
				    struct pp_power_state *request)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	const struct pp_power_state *state;
	unsigned int i, src = UINT_MAX;

	if (!data || !hwmgr->ps || !hwmgr->ps_size || !hwmgr->num_ps)
		return;

	if (!data->pristine_ps) {
		data->pristine_ps = kmemdup(hwmgr->ps,
					    (size_t)hwmgr->num_ps * hwmgr->ps_size,
					    GFP_KERNEL);
		if (!data->pristine_ps)
			return;
	}

	if (adev->pm.dpm.uvd_active && hwmgr->uvd_ps) {
		src = ((unsigned long)hwmgr->uvd_ps - (unsigned long)hwmgr->ps) /
		      hwmgr->ps_size;
	} else {
		for (i = 0; i < hwmgr->num_ps; i++) {
			state = data->pristine_ps + (size_t)i * hwmgr->ps_size;
			if (state->id == request->id) {
				src = i;
				break;
			}
		}
	}
	if (src >= hwmgr->num_ps)
		return;

	memcpy(request, data->pristine_ps + (size_t)src * hwmgr->ps_size,
	       hwmgr->ps_size);
}

static int si_apply_state_adjust_rules(struct pp_hwmgr *hwmgr,
				       struct pp_power_state *prequest_ps,
				       const struct pp_power_state *pcurrent_ps)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	const struct amd_pp_display_configuration *display_cfg = hwmgr->display_config;
	struct si_power_state *ps;
	struct phm_dynamic_state_info *dyn = &hwmgr->dyn_state;
	struct phm_clock_and_voltage_limits *max_limits;
	const struct amd_vce_state *vce_state = NULL;
	bool disable_mclk_switching = false;
	bool disable_sclk_switching = false;
	uint32_t mclk, sclk;
	uint32_t pre_od_top_sclk = 0, pre_od_top_mclk = 0;
	uint16_t vddc, vddci, min_vce_voltage = 0;
	uint32_t max_sclk_vddc, max_mclk_vddci, max_mclk_vddc;
	uint32_t max_sclk = 0, max_mclk = 0;
	uint32_t high_pixelclock_count = 0;
	int i;

	si_reseed_request_state(hwmgr, prequest_ps);

	/* legacy POWER_STATE_TYPE_INTERNAL_THERMAL: while the die is too
	 * hot the VBIOS thermal state is run instead of the user state.
	 * The boot state is left alone: it is the state the GPU goes to
	 * when it is suspended or the DPM is stopped.
	 */
	if (data->thermal_active && data->thermal_state_index >= 0 &&
	    (!hwmgr->boot_ps || prequest_ps->id != hwmgr->boot_ps->id))
		si_apply_thermal_state(hwmgr, prequest_ps);

	ps = cast_phw_si_power_state(&prequest_ps->hardware);
	if (!ps)
		return -EINVAL;

	if (ps->performance_level_count == 0)
		return 0;

	if (hwmgr->chip_id == CHIP_HAINAN) {
		if ((adev->pdev->revision == 0x81) ||
		    (adev->pdev->revision == 0xC3) ||
		    (adev->pdev->device == 0x6660) ||
		    (adev->pdev->device == 0x6664) ||
		    (adev->pdev->device == 0x6665) ||
		    (adev->pdev->device == 0x6667) ||
		    (adev->pdev->device == 0x666F)) {
			max_sclk = 75000;
		}
		if ((adev->pdev->revision == 0xC3) ||
		    (adev->pdev->device == 0x6665)) {
			max_sclk = 60000;
			max_mclk = 80000;
		}
		if ((adev->pdev->device == 0x666f) &&
		    (adev->pdev->revision == 0x00)) {
			max_sclk = 80000;
			max_mclk = 95000;
		}
	} else if (hwmgr->chip_id == CHIP_OLAND) {
		if ((adev->pdev->revision == 0xC7) ||
		    (adev->pdev->revision == 0x80) ||
		    (adev->pdev->revision == 0x81) ||
		    (adev->pdev->revision == 0x83) ||
		    (adev->pdev->revision == 0x87 &&
				adev->pdev->device != 0x6611) ||
		    (adev->pdev->device == 0x6604) ||
		    (adev->pdev->device == 0x6605)) {
			max_sclk = 75000;
		} else if (adev->pdev->revision == 0x87 &&
				adev->pdev->device == 0x6611) {
			/* Radeon 430 and 520 */
			max_sclk = 78000;
		}
	}

	/* We define "high pixelclock" for SI as higher than necessary for 4K 30Hz.
	 * For example, 4K 60Hz and 1080p 144Hz fall into this category.
	 * Find number of such displays connected.
	 */
	for (i = 0; i < display_cfg->num_display; i++) {
		/* The array only contains active displays. */
		if (display_cfg->displays[i].pixel_clock > 297000)
			high_pixelclock_count++;
	}

	/* These are some ad-hoc fixes to some issues observed with SI GPUs.
	 * They are necessary because we don't have something like dce_calcs
	 * for these GPUs to calculate bandwidth requirements.
	 */
	if (high_pixelclock_count) {
		/* Work around flickering lines at the bottom edge
		 * of the screen when using a single 4K 60Hz monitor.
		 */
		disable_mclk_switching = true;

		/* On Oland, we observe some flickering when two 4K 60Hz
		 * displays are connected, possibly because voltage is too low.
		 * Raise the voltage by requiring a higher SCLK.
		 * (Voltage cannot be adjusted independently without also SCLK.)
		 */
		if (high_pixelclock_count > 1 && hwmgr->chip_id == CHIP_OLAND)
			disable_sclk_switching = true;
	}

	/* amdgpu_dpm_enable_vce() keeps adev->pm.dpm.vce_active/vce_level
	 * for the whole SI family regardless of backend.
	 */
	if (adev->pm.dpm.vce_active &&
	    adev->pm.dpm.vce_level < hwmgr->num_vce_state_tables) {
		vce_state = &hwmgr->vce_states[adev->pm.dpm.vce_level];
		ps->evclk = vce_state->evclk;
		ps->ecclk = vce_state->ecclk;
		si_get_vce_clock_voltage(hwmgr, vce_state->evclk, vce_state->ecclk,
					 &min_vce_voltage);
	} else {
		ps->evclk = 0;
		ps->ecclk = 0;
	}

	if ((display_cfg->num_display > 1) ||
	    si_dpm_vblank_too_short(hwmgr))
		disable_mclk_switching = true;

	if (ps->vclk || ps->dclk) {
		disable_mclk_switching = true;
		disable_sclk_switching = true;
	}

	/* amdgpu.si_mclk_switching: a memory clock switch that misses the
	 * vblank window hangs the gfx ring; 0 pins every level to the top
	 * MCLK (the disable_mclk_switching path below), 1 forces switching
	 * on regardless of the display checks above.
	 */
	if (amdgpu_si_mclk_switching == 0)
		disable_mclk_switching = true;
	else if (amdgpu_si_mclk_switching == 1 && !(ps->vclk || ps->dclk))
		disable_mclk_switching = false;

	pr_debug("si state adjust: %u displays, vblank %u us, dispclk %u, high_pixelclock %u, vce %u/%u, uvd_active %d, mclk_sw %s, sclk_sw %s (mclk_parm %d)\n",
		 display_cfg->num_display, display_cfg->min_vblank_time,
		 display_cfg->display_clk, high_pixelclock_count,
		 ps->vclk, ps->dclk, adev->pm.dpm.uvd_active,
		 disable_mclk_switching ? "off" : "on",
		 disable_sclk_switching ? "off" : "on",
		 amdgpu_si_mclk_switching);

	if (adev->pm.ac_power)
		max_limits = &dyn->max_clock_voltage_on_ac;
	else
		max_limits = &dyn->max_clock_voltage_on_dc;

	for (i = ps->performance_level_count - 2; i >= 0; i--) {
		if (ps->performance_levels[i].vddc > ps->performance_levels[i+1].vddc)
			ps->performance_levels[i].vddc = ps->performance_levels[i+1].vddc;
	}
	if (adev->pm.ac_power == false) {
		for (i = 0; i < ps->performance_level_count; i++) {
			if (ps->performance_levels[i].mclk > max_limits->mclk)
				ps->performance_levels[i].mclk = max_limits->mclk;
			if (ps->performance_levels[i].sclk > max_limits->sclk)
				ps->performance_levels[i].sclk = max_limits->sclk;
			if (ps->performance_levels[i].vddc > max_limits->vddc)
				ps->performance_levels[i].vddc = max_limits->vddc;
			if (ps->performance_levels[i].vddci > max_limits->vddci)
				ps->performance_levels[i].vddci = max_limits->vddci;
		}
	}

	/* limit clocks to max supported clocks based on voltage dependency tables */
	si_get_max_clock_from_voltage_dependency_table(dyn->vddc_dependency_on_sclk,
						       &max_sclk_vddc);
	si_get_max_clock_from_voltage_dependency_table(dyn->vddci_dependency_on_mclk,
						       &max_mclk_vddci);
	si_get_max_clock_from_voltage_dependency_table(dyn->vddc_dependency_on_mclk,
						       &max_mclk_vddc);

	for (i = 0; i < ps->performance_level_count; i++) {
		if (max_sclk_vddc) {
			if (ps->performance_levels[i].sclk > max_sclk_vddc)
				ps->performance_levels[i].sclk = max_sclk_vddc;
		}
		if (max_mclk_vddci) {
			if (ps->performance_levels[i].mclk > max_mclk_vddci)
				ps->performance_levels[i].mclk = max_mclk_vddci;
		}
		if (max_mclk_vddc) {
			if (ps->performance_levels[i].mclk > max_mclk_vddc)
				ps->performance_levels[i].mclk = max_mclk_vddc;
		}
		if (max_mclk) {
			if (ps->performance_levels[i].mclk > max_mclk)
				ps->performance_levels[i].mclk = max_mclk;
		}
		if (max_sclk) {
			if (ps->performance_levels[i].sclk > max_sclk)
				ps->performance_levels[i].sclk = max_sclk;
		}
	}

	/* Honour Display Core minimum SCLK/MCLK requirements (in 10 kHz) */
	for (i = 0; i < ps->performance_level_count; i++) {
		if (display_cfg->min_core_set_clock &&
		    ps->performance_levels[i].sclk < display_cfg->min_core_set_clock)
			ps->performance_levels[i].sclk = display_cfg->min_core_set_clock;
		if (display_cfg->min_mem_set_clock &&
		    ps->performance_levels[i].mclk < display_cfg->min_mem_set_clock)
			ps->performance_levels[i].mclk = display_cfg->min_mem_set_clock;
	}

	if (disable_mclk_switching) {
		mclk  = ps->performance_levels[ps->performance_level_count - 1].mclk;
		vddci = ps->performance_levels[ps->performance_level_count - 1].vddci;
	} else {
		mclk = ps->performance_levels[0].mclk;
		vddci = ps->performance_levels[0].vddci;
	}

	if (disable_sclk_switching) {
		sclk = ps->performance_levels[ps->performance_level_count - 1].sclk;
		vddc = ps->performance_levels[ps->performance_level_count - 1].vddc;
	} else {
		sclk = ps->performance_levels[0].sclk;
		vddc = ps->performance_levels[0].vddc;
	}

	if (vce_state) {
		if (sclk < vce_state->sclk)
			sclk = vce_state->sclk;
		if (mclk < vce_state->mclk)
			mclk = vce_state->mclk;
	}

	/* adjusted low state */
	ps->performance_levels[0].sclk = sclk;
	ps->performance_levels[0].mclk = mclk;
	ps->performance_levels[0].vddc = vddc;
	ps->performance_levels[0].vddci = vddci;

	if (disable_sclk_switching) {
		sclk = ps->performance_levels[0].sclk;
		for (i = 1; i < ps->performance_level_count; i++) {
			if (sclk < ps->performance_levels[i].sclk)
				sclk = ps->performance_levels[i].sclk;
		}
		for (i = 0; i < ps->performance_level_count; i++) {
			ps->performance_levels[i].sclk = sclk;
			ps->performance_levels[i].vddc = vddc;
		}
	} else {
		for (i = 1; i < ps->performance_level_count; i++) {
			if (ps->performance_levels[i].sclk < ps->performance_levels[i - 1].sclk)
				ps->performance_levels[i].sclk = ps->performance_levels[i - 1].sclk;
			if (ps->performance_levels[i].vddc < ps->performance_levels[i - 1].vddc)
				ps->performance_levels[i].vddc = ps->performance_levels[i - 1].vddc;
		}
	}

	if (disable_mclk_switching) {
		mclk = ps->performance_levels[0].mclk;
		for (i = 1; i < ps->performance_level_count; i++) {
			if (mclk < ps->performance_levels[i].mclk)
				mclk = ps->performance_levels[i].mclk;
		}
		for (i = 0; i < ps->performance_level_count; i++) {
			ps->performance_levels[i].mclk = mclk;
			ps->performance_levels[i].vddci = vddci;
		}
	} else {
		for (i = 1; i < ps->performance_level_count; i++) {
			if (ps->performance_levels[i].mclk < ps->performance_levels[i - 1].mclk)
				ps->performance_levels[i].mclk = ps->performance_levels[i - 1].mclk;
			if (ps->performance_levels[i].vddci < ps->performance_levels[i - 1].vddci)
				ps->performance_levels[i].vddci = ps->performance_levels[i - 1].vddci;
		}
	}

	for (i = 0; i < ps->performance_level_count; i++)
		si_adjust_clock_combinations(hwmgr, max_limits,
					     &ps->performance_levels[i]);

	for (i = 0; i < ps->performance_level_count; i++) {
		if (ps->performance_levels[i].vddc < min_vce_voltage)
			ps->performance_levels[i].vddc = min_vce_voltage;
		si_apply_voltage_dependency_rules(dyn->vddc_dependency_on_sclk,
						  ps->performance_levels[i].sclk,
						  max_limits->vddc,  &ps->performance_levels[i].vddc);
		si_apply_voltage_dependency_rules(dyn->vddci_dependency_on_mclk,
						  ps->performance_levels[i].mclk,
						  max_limits->vddci, &ps->performance_levels[i].vddci);
		si_apply_voltage_dependency_rules(dyn->vddc_dependency_on_mclk,
						  ps->performance_levels[i].mclk,
						  max_limits->vddc,  &ps->performance_levels[i].vddc);
		si_apply_voltage_dependency_rules(dyn->vddc_dependency_on_display_clock,
						  display_cfg->display_clk,
						  max_limits->vddc,  &ps->performance_levels[i].vddc);
	}

	for (i = 0; i < ps->performance_level_count; i++) {
		si_apply_voltage_delta_rules(hwmgr,
					     max_limits->vddc, max_limits->vddci,
					     &ps->performance_levels[i].vddc,
					     &ps->performance_levels[i].vddci);
	}

	/* Oland OverDrive: allow top performance level to exceed stock
	 * limits up to SI_OLAND_OD_SCLK_MAX / SI_OLAND_OD_MCLK_MAX.
	 * od_sclk/od_mclk are in 10 kHz units, 0 = disabled.
	 *
	 * OD levels intentionally exceed the stock voltage-mapped and
	 * board maxima above, matching Windows (ADL OD caps come from
	 * the same VBIOS PPTable). Requested clocks are never reduced
	 * here. Voltage is still raised to match via the dependency
	 * rules below.
	 */
	if (ps->performance_level_count) {
		pre_od_top_sclk = ps->performance_levels[ps->performance_level_count - 1].sclk;
		pre_od_top_mclk = ps->performance_levels[ps->performance_level_count - 1].mclk;
	}
	if (hwmgr->chip_id == CHIP_OLAND && ps->performance_level_count) {
		int top = ps->performance_level_count - 1;

		if (data->od_sclk) {
			uint32_t od_sclk = min(data->od_sclk, (uint32_t)SI_OLAND_OD_SCLK_MAX);

			ps->performance_levels[top].sclk = od_sclk;
			si_apply_voltage_dependency_rules(
				dyn->vddc_dependency_on_sclk,
				od_sclk, max_limits->vddc,
				&ps->performance_levels[top].vddc);
			pr_debug("si OD sclk: pre %u MHz -> od %u MHz @ %u mV (req %u)\n",
				 pre_od_top_sclk / 100, od_sclk / 100,
				 ps->performance_levels[top].vddc, data->od_sclk / 100);
		}
		if (data->od_mclk) {
			uint32_t od_mclk = min(data->od_mclk, (uint32_t)SI_OLAND_OD_MCLK_MAX);

			if (disable_mclk_switching) {
				for (i = 0; i < ps->performance_level_count; i++) {
					ps->performance_levels[i].mclk = od_mclk;
					ps->performance_levels[i].vddci = max_limits->vddci;
					si_apply_voltage_dependency_rules(
						dyn->vddci_dependency_on_mclk,
						od_mclk, max_limits->vddci,
						&ps->performance_levels[i].vddci);
					si_apply_voltage_dependency_rules(
						dyn->vddc_dependency_on_mclk,
						od_mclk, max_limits->vddc,
						&ps->performance_levels[i].vddc);
				}
				pr_debug("si OD mclk: all %d levels pinned to od %u MHz (switching off)\n",
					 ps->performance_level_count, od_mclk / 100);
			} else {
				ps->performance_levels[top].mclk = od_mclk;
				ps->performance_levels[top].vddci = max_limits->vddci;
				si_apply_voltage_dependency_rules(
					dyn->vddci_dependency_on_mclk,
					od_mclk, max_limits->vddci,
					&ps->performance_levels[top].vddci);
				si_apply_voltage_dependency_rules(
					dyn->vddc_dependency_on_mclk,
					od_mclk, max_limits->vddc,
					&ps->performance_levels[top].vddc);
				pr_debug("si OD mclk: top -> od %u MHz @ vddci %u vddc %u (switching on)\n",
					 od_mclk / 100,
					 ps->performance_levels[top].vddci,
					 ps->performance_levels[top].vddc);
			}
		}
		if (data->od_vddc) {
			uint16_t vddc = si_find_voltage(&data->vddc_voltage_table,
							data->od_vddc);

			ps->performance_levels[top].vddc = vddc;
			pr_debug("si OD vddc: top -> %u mV (req %u mV)\n",
				 vddc, data->od_vddc);
		}
		for (i = 0; i < top; i++) {
			if (data->od_levels_mask & (1U << i)) {
				if (data->od_sclk_levels[i]) {
					uint32_t od_lvl_sclk = min(data->od_sclk_levels[i], (uint32_t)SI_OLAND_OD_SCLK_MAX);

					ps->performance_levels[i].sclk = od_lvl_sclk;
					if (data->od_vddc_levels[i]) {
						ps->performance_levels[i].vddc =
							si_find_voltage(&data->vddc_voltage_table,
									data->od_vddc_levels[i]);
					} else {
						si_apply_voltage_dependency_rules(
							dyn->vddc_dependency_on_sclk,
							od_lvl_sclk, max_limits->vddc,
							&ps->performance_levels[i].vddc);
					}
				}
				if (data->od_mclk_levels[i]) {
					uint32_t od_lvl_mclk = min(data->od_mclk_levels[i], (uint32_t)SI_OLAND_OD_MCLK_MAX);

					ps->performance_levels[i].mclk = od_lvl_mclk;
					si_apply_voltage_dependency_rules(
						dyn->vddci_dependency_on_mclk,
						od_lvl_mclk, max_limits->vddci,
						&ps->performance_levels[i].vddci);
					if (!data->od_vddc_levels[i])
						si_apply_voltage_dependency_rules(
							dyn->vddc_dependency_on_mclk,
							od_lvl_mclk, max_limits->vddc,
							&ps->performance_levels[i].vddc);
				}
			}
		}
	}

	/* The switching-disable flags are set for states that must not change
	 * clocks at all while they run - UVD decode and the high-pixelclock
	 * cases - and the code above honours them by flattening every level
	 * to the state's top clock. The OverDrive block then raises only the
	 * top level, which puts a step back into a state that asked for none:
	 * the SMC switches mid-playback and video glitches on every switch.
	 * Flatten again after OverDrive so the whole state runs at one point.
	 */
	if (disable_sclk_switching || disable_mclk_switching) {
		uint32_t max_sclk = 0, max_mclk = 0, max_vddc = 0, max_vddci = 0;

		for (i = 0; i < ps->performance_level_count; i++) {
			max_sclk = max(max_sclk, ps->performance_levels[i].sclk);
			max_mclk = max(max_mclk, ps->performance_levels[i].mclk);
			max_vddc = max_t(uint32_t, max_vddc, ps->performance_levels[i].vddc);
			max_vddci = max_t(uint32_t, max_vddci, ps->performance_levels[i].vddci);
		}
		for (i = 0; i < ps->performance_level_count; i++) {
			if (disable_sclk_switching) {
				ps->performance_levels[i].sclk = max_sclk;
				ps->performance_levels[i].vddc = max_vddc;
			}
			if (disable_mclk_switching) {
				ps->performance_levels[i].mclk = max_mclk;
				ps->performance_levels[i].vddci = max_vddci;
			}
		}
	}

	/* Feature 8: Stable P-State Clamping (amdkmdag FUN_1419f34c4).
	 * When forced_level is PROFILE_STANDARD, or stable_pstate_ctx is set,
	 * or PHM_PlatformCaps_StablePState is enabled:
	 * Scale max SCLK by 75% (PP_StablePStateSclkDPMPercentage), find the
	 * nearest level with sclk <= target_sclk, and clamp all levels to that
	 * level's sclk, mclk, vddc, and vddci.
	 * Keep performance_level_count >= 2 so the Linux SMC firmware never wedges.
	 */
	if (hwmgr->dpm_level == AMD_DPM_FORCED_LEVEL_PROFILE_STANDARD ||
	    adev->pm.dpm.forced_level == AMD_DPM_FORCED_LEVEL_PROFILE_STANDARD ||
	    adev->pm.stable_pstate_ctx != NULL ||
	    phm_cap_enabled(hwmgr->platform_descriptor.platformCaps,
			    PHM_PlatformCaps_StablePState)) {
		uint32_t pct = data->stable_pstate_sclk_dpm_percentage ?
			       data->stable_pstate_sclk_dpm_percentage : 75;
		uint32_t target_sclk = (max_limits->sclk * pct) / 100;
		int target_lvl = 0;
		uint32_t stable_sclk, stable_mclk;
		uint16_t stable_vddc, stable_vddci;

		for (i = 0; i < ps->performance_level_count; i++) {
			if (ps->performance_levels[i].sclk <= target_sclk)
				target_lvl = i;
		}
		stable_sclk = ps->performance_levels[target_lvl].sclk;
		stable_mclk = ps->performance_levels[target_lvl].mclk;
		stable_vddc = ps->performance_levels[target_lvl].vddc;
		stable_vddci = ps->performance_levels[target_lvl].vddci;

		for (i = 0; i < ps->performance_level_count; i++) {
			ps->performance_levels[i].sclk = stable_sclk;
			ps->performance_levels[i].mclk = stable_mclk;
			ps->performance_levels[i].vddc = stable_vddc;
			ps->performance_levels[i].vddci = stable_vddci;
		}
		disable_sclk_switching = true;
		disable_mclk_switching = true;
		dev_info_ratelimited(adev->dev,
			"si: stable p-state: clamped %u levels to lvl %d (%u/%u MHz @ %u/%u mV, target %u MHz, %u%%)\n",
			ps->performance_level_count, target_lvl,
			stable_sclk / 100, stable_mclk / 100,
			stable_vddc, stable_vddci, target_sclk / 100, pct);
	}

	/* amdgpu.si_dpm_quirks ladder experiments: the SMC's own stepped
	 * ramp through the intermediate levels under load hangs some boards
	 * where a single forced jump to the top does not; these reshape the
	 * ladder so that the SMC has fewer, or voltage-free, steps to make.
	 */
	if (ps->performance_level_count > 2 &&
	    ps->performance_level_count == ps->vbios_level_count &&
	    (data->dpm_quirks & SI_QUIRK_COLLAPSED_LADDER)) {
		int top = ps->performance_level_count - 1;
		int keep = (data->dpm_quirks & SI_QUIRK_DROP_LEVEL_BELOW_TOP) ?
			   top - 1 : 1;	/* lowest levels that survive: 0..keep-1 */

		/* Really shorten the ladder rather than duplicating the top
		 * level: si_populate_smc_t() derives the SMC's up/down activity
		 * thresholds from the clock ratio of adjacent levels, and
		 * identical neighbours give it degenerate thresholds that make
		 * it flap between them, a full switch sequence each time.
		 * Remember the two VBIOS neighbours the thresholds of the new
		 * last pair are rebuilt from. Only ever collapse the VBIOS
		 * ladder (the PSM re-adjusts a table entry in place).
		 */
		ps->collapsed_next_sclk = ps->performance_levels[keep].sclk;
		ps->collapsed_below_top_sclk = ps->performance_levels[top - 1].sclk;
		ps->performance_levels[keep] = ps->performance_levels[top];
		ps->performance_level_count = keep + 1;
	}

	/* The OverDrive ladder Windows runs on this board (GPU-Z, Adrenalin
	 * OD 1000/1300 on Oland 0x6611 rev 0x87): every VBIOS level stays,
	 * the top one takes the OD clocks, and the level below it is scaled
	 * by the OD ratios at its stock voltages, i.e.
	 *   300/150 @ 800 mV, 400/1100 @ 900, 934/1298 @ 1100, 1000/1300 @ 1150
	 * from the VBIOS 300/150, 400/1100, 730/1100, 780/1100. The ratios
	 * are whole percent, as Windows computes them: 1000/780 -> 128 %,
	 * 730 * 1.28 = 934.4; 1300/1100 -> 118 %, 1100 * 1.18 = 1298.
	 * PowerTune then answers a power virus with a switch to that level
	 * instead of pulse-skipping the top one down to 450 MHz.
	 *
	 * Only a ladder that still switches is scaled. UVD and the
	 * high-pixelclock cases flattened every level to the top clock
	 * above, so levels[top - 1] is no VBIOS neighbour there and scaling
	 * it fabricates an above-top clock ("vbios 1000 MHz, pre_od_top
	 * 730 MHz, scaled 1369 MHz"); likewise the MCLK is left alone when
	 * MCLK switching is off. This relies on si_reseed_request_state()
	 * handing us the VBIOS levels on every adjust, not a state that was
	 * already clamped and scaled.
	 */
	if ((data->dpm_quirks & SI_QUIRK_SCALED_MID_LEVEL) &&
	    !disable_sclk_switching &&
	    ps->performance_level_count > 2 &&
	    ps->performance_level_count == ps->vbios_level_count) {
		int top = ps->performance_level_count - 1;
		const struct si_performance_level *hi = &ps->performance_levels[top];
		struct si_performance_level *mid = &ps->performance_levels[top - 1];
		uint32_t vbios_sclk = mid->sclk, vbios_mclk = mid->mclk;

		bool user_mid_sclk = (data->od_levels_mask & (1U << (top - 1))) &&
				     data->od_sclk_levels[top - 1];
		bool user_mid_mclk = (data->od_levels_mask & (1U << (top - 1))) &&
				     data->od_mclk_levels[top - 1];

		if (!user_mid_sclk && pre_od_top_sclk && hi->sclk > pre_od_top_sclk) {
			mid->sclk = min_t(uint32_t, hi->sclk,
					  mid->sclk * (hi->sclk * 100 / pre_od_top_sclk) / 100);
		} else if (adev->pdev->device == 0x6611 && adev->pdev->revision == 0x87 &&
			   !(data->od_levels_mask & (1U << (top - 1)))) {
			mid->vddc = max_limits->vddc;
			if (!data->od_vddc)
				ps->performance_levels[top].vddc = max_limits->vddc;
		}
		if (!user_mid_mclk && !disable_mclk_switching &&
		    pre_od_top_mclk && hi->mclk > pre_od_top_mclk)
			mid->mclk = min_t(uint32_t, hi->mclk,
					  mid->mclk * (hi->mclk * 100 / pre_od_top_mclk) / 100);
		pr_debug("si scaled mid: vbios %u/%u MHz -> %u/%u MHz @ %u/%u mV (top %u/%u MHz)\n",
			 vbios_sclk / 100, vbios_mclk / 100,
			 mid->sclk / 100, mid->mclk / 100, mid->vddc, mid->vddci,
			 hi->sclk / 100, hi->mclk / 100);
	}
	if (ps->performance_level_count > 1 &&
	    (data->dpm_quirks & SI_QUIRK_SINGLE_VDDC)) {
		int top = ps->performance_level_count - 1;

		for (i = 0; i < top; i++) {
			ps->performance_levels[i].vddc = ps->performance_levels[top].vddc;
			ps->performance_levels[i].vddci = ps->performance_levels[top].vddci;
		}
	}

	/* Never hand the SMC a level that is identical to the one below it:
	 * si_populate_smc_t() derives the up/down activity thresholds from
	 * the clock ratio of each pair, so equal neighbours give it nothing
	 * to discriminate on and it switches between them for no gain. A
	 * ladder quirk on top of the UVD/high-pixelclock flattening can
	 * produce exactly that, and the gfx ring dies under it.
	 */
	if (data->dpm_quirks & SI_QUIRK_RESHAPED_LADDER) {
		uint32_t keep = 1;

		for (i = 1; i < ps->performance_level_count; i++) {
			if (ps->performance_levels[i].sclk ==
			    ps->performance_levels[keep - 1].sclk &&
			    ps->performance_levels[i].mclk ==
			    ps->performance_levels[keep - 1].mclk)
				continue;
			ps->performance_levels[keep++] = ps->performance_levels[i];
		}
		/* A state whose levels are all one point (UVD, high pixel
		 * clock) keeps two of them: that is the shape upstream has
		 * always uploaded for those states, and a single-level state
		 * is not something this firmware is ever given.
		 */
		if (keep < 2)
			keep = min_t(uint32_t, 2, ps->performance_level_count);

		if (keep != ps->performance_level_count) {
			pr_debug("si dropped %u duplicate level(s), %u left\n",
				 ps->performance_level_count - keep, keep);
			ps->performance_level_count = keep;
		}
	}

	if (ps->performance_level_count) {
		int top = ps->performance_level_count - 1;
		int std = ps->performance_level_count > 1 ? top - 1 : 0;

		hwmgr->pstate_sclk_peak = ps->performance_levels[top].sclk / 100;
		hwmgr->pstate_mclk_peak = ps->performance_levels[top].mclk / 100;
		hwmgr->pstate_sclk = ps->performance_levels[std].sclk / 100;
		hwmgr->pstate_mclk = ps->performance_levels[std].mclk / 100;
	}

	ps->dc_compatible = true;
	for (i = 0; i < ps->performance_level_count; i++) {
		if (ps->performance_levels[i].vddc > dyn->max_clock_voltage_on_dc.vddc)
			ps->dc_compatible = false;
	}

	pr_debug("si adjusted state: %u displays, vblank %u us, mclk switching %s, sclk switching %s\n",
		 display_cfg->num_display, display_cfg->min_vblank_time,
		 disable_mclk_switching ? "off" : "on",
		 disable_sclk_switching ? "off" : "on");
	for (i = 0; i < ps->performance_level_count; i++)
		pr_debug("si   level %d: sclk %u mclk %u vddc %u vddci %u pcie gen%u\n", i,
			 ps->performance_levels[i].sclk / 100,
			 ps->performance_levels[i].mclk / 100,
			 ps->performance_levels[i].vddc,
			 ps->performance_levels[i].vddci,
			 ps->performance_levels[i].pcie_gen + 1);

	return 0;
}

/* ---- register helpers ---- */

static inline uint32_t si_rreg(struct pp_hwmgr *hwmgr, uint32_t reg)
{
	return cgs_read_register(hwmgr->device, reg);
}

static inline void si_wreg(struct pp_hwmgr *hwmgr, uint32_t reg, uint32_t val)
{
	cgs_write_register(hwmgr->device, reg, val);
}

/* legacy WREG32_P(reg, val, mask): reg = (reg & mask) | val */
static inline void si_wreg_p(struct pp_hwmgr *hwmgr, uint32_t reg,
			     uint32_t val, uint32_t mask)
{
	uint32_t tmp = si_rreg(hwmgr, reg);

	tmp &= mask;
	tmp |= val;
	si_wreg(hwmgr, reg, tmp);
}

static inline uint32_t si_rreg_smc(struct pp_hwmgr *hwmgr, uint32_t addr)
{
	return cgs_read_ind_register(hwmgr->device, CGS_IND_REG__SMC, addr);
}

static inline void si_wreg_smc(struct pp_hwmgr *hwmgr, uint32_t addr, uint32_t val)
{
	cgs_write_ind_register(hwmgr->device, CGS_IND_REG__SMC, addr, val);
}

static int si_send_msg(struct pp_hwmgr *hwmgr, uint16_t msg)
{
	return smum_send_msg_to_smc(hwmgr, msg, NULL);
}

static int si_send_msg_with_parameter(struct pp_hwmgr *hwmgr, uint16_t msg,
				      uint32_t parameter)
{
	return smum_send_msg_to_smc_with_parameter(hwmgr, msg, parameter, NULL);
}

static const struct si_power_state *cast_const_phw_si_power_state(
				const struct pp_hw_power_state *hw_ps)
{
	PP_ASSERT_WITH_CODE((PhwSIslands_Magic == hw_ps->magic),
			    "Invalid Powerstate Type!",
			    return NULL);

	return (const struct si_power_state *)hw_ps;
}

/* ---- DPM / thermal event source programming (legacy si_dpm.c) ---- */

static void si_set_dpm_event_sources(struct pp_hwmgr *hwmgr, uint32_t sources)
{
	struct si_hwmgr *data = hwmgr->backend;
	bool want_thermal_protection;
	enum si_dpm_event_src dpm_event_src = SI_DPM_EVENT_SRC_DIGITAL;

	switch (sources) {
	case 0:
	default:
		want_thermal_protection = false;
		break;
	case (1 << SI_DPM_AUTO_THROTTLE_SRC_THERMAL):
		want_thermal_protection = true;
		dpm_event_src = SI_DPM_EVENT_SRC_DIGITAL;
		break;
	case (1 << SI_DPM_AUTO_THROTTLE_SRC_EXTERNAL):
		want_thermal_protection = true;
		dpm_event_src = SI_DPM_EVENT_SRC_EXTERNAL;
		break;
	case ((1 << SI_DPM_AUTO_THROTTLE_SRC_EXTERNAL) |
	      (1 << SI_DPM_AUTO_THROTTLE_SRC_THERMAL)):
		want_thermal_protection = true;
		dpm_event_src = SI_DPM_EVENT_SRC_DIGIAL_OR_EXTERNAL;
		break;
	}

	if (want_thermal_protection) {
		si_wreg_p(hwmgr, mmCG_THERMAL_CTRL,
			  dpm_event_src << CG_THERMAL_CTRL__DPM_EVENT_SRC__SHIFT,
			  ~CG_THERMAL_CTRL__DPM_EVENT_SRC_MASK);
		if (data->thermal_protection)
			si_wreg_p(hwmgr, mmGENERAL_PWRMGT, 0,
				  ~GENERAL_PWRMGT__THERMAL_PROTECTION_DIS_MASK);
	} else {
		si_wreg_p(hwmgr, mmGENERAL_PWRMGT,
			  GENERAL_PWRMGT__THERMAL_PROTECTION_DIS_MASK,
			  ~GENERAL_PWRMGT__THERMAL_PROTECTION_DIS_MASK);
	}
}

static void si_enable_auto_throttle_source(struct pp_hwmgr *hwmgr,
					   enum si_dpm_auto_throttle_src source,
					   bool enable)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (enable) {
		if (!(data->active_auto_throttle_sources & (1 << source))) {
			data->active_auto_throttle_sources |= 1 << source;
			si_set_dpm_event_sources(hwmgr, data->active_auto_throttle_sources);
		}
	} else {
		if (data->active_auto_throttle_sources & (1 << source)) {
			data->active_auto_throttle_sources &= ~(1 << source);
			si_set_dpm_event_sources(hwmgr, data->active_auto_throttle_sources);
		}
	}
}

static void si_start_dpm(struct pp_hwmgr *hwmgr)
{
	si_wreg_p(hwmgr, mmGENERAL_PWRMGT, GENERAL_PWRMGT__GLOBAL_PWRMGT_EN_MASK,
		  ~GENERAL_PWRMGT__GLOBAL_PWRMGT_EN_MASK);
}

static void si_stop_dpm(struct pp_hwmgr *hwmgr)
{
	si_wreg_p(hwmgr, mmGENERAL_PWRMGT, 0, ~GENERAL_PWRMGT__GLOBAL_PWRMGT_EN_MASK);
}

static void si_enable_sclk_control(struct pp_hwmgr *hwmgr, bool enable)
{
	if (enable)
		si_wreg_p(hwmgr, mmSCLK_PWRMGT_CNTL, 0,
			  ~SCLK_PWRMGT_CNTL__SCLK_PWRMGT_OFF_MASK);
	else
		si_wreg_p(hwmgr, mmSCLK_PWRMGT_CNTL,
			  SCLK_PWRMGT_CNTL__SCLK_PWRMGT_OFF_MASK,
			  ~SCLK_PWRMGT_CNTL__SCLK_PWRMGT_OFF_MASK);
}

/* MCLK counterpart of si_enable_sclk_control(): SMC6 gates the memory DPM
 * from the firmware side (PPSMC_MSG_MCLKDPM_Enable/Disable), the SCLK half
 * of the key pair is a register bit on this ASIC.
 */
static int si_enable_mclk_control(struct pp_hwmgr *hwmgr, bool enable)
{
	return si_send_msg(hwmgr, enable ? PPSMC_MSG_MCLKDPM_Enable :
					   PPSMC_MSG_MCLKDPM_Disable);
}

/* ---- DPM level window: one funnel, no stacked arbiter switches ---- */

/* The SMC's level switch is a vblank-synchronised memory clock step, so it
 * runs for far longer than the mailbox round trip that asked for it: the
 * pin that starts one is answered in ~39 ms, but the switch it started is
 * still executing when the next level message arrives. Measured on 1002:6611
 * rev 0x87, an unpin sent 459 ms after its pin wedges the firmware - it
 * takes the message, never answers it, and never answers anything again for
 * the rest of the session (0 of 23 later messages, while the GPU keeps
 * rendering and every non-level message keeps working). The same unpin sent
 * 1.4 s later is answered in 31 us.
 *
 * So wait for the switch the driver caused to actually finish before handing
 * the firmware the next one, and let the mailbox acknowledgement stand for
 * what it is - "the message was taken", not "the level changed".
 */
#define SI_SMC_LEVEL_SETTLE_POLL_US	100
#define SI_SMC_LEVEL_SETTLE_BUDGET_US	1500000

/* Short pin-to-unpin spacing in milliseconds. Cheap insurance only: the
 * register poll above spaces switches apart - no spacing tried, from
 * 460 ms through 60 s, survives the wedge on its own.
 */
#define SI_SMC_PIN_UNPIN_WARM_MS	1500

/* Wait for the SMC to finish the level switch it is currently executing.
 *
 * TARGET_AND_CURRENT_PROFILE_INDEX carries both halves: TARGET_STATE is the
 * level the firmware was last asked for, CURRENT_STATE the one it has
 * actually reached, and they differ for the whole duration of a switch.
 * TARGET is not in smu_6_0_sh_mask.h, so the low nibble is spelled out
 * directly.
 *
 * MC_ARB_CG[CG_ARB_REQ] is read alongside it: 0x09 is where the SMC parks
 * the request when it is idle, F0..F3 is what a level switch that is still
 * running may hold. Either half on its own is not sufficient - the profile
 * index can agree while the firmware is still fragile, which is why the
 * pin-to-unpin spacing below is enforced by time as well - but together
 * they catch every visible switch, so a wait here only ever costs time when
 * the SMC is observably mid-switch.
 */
/* The SMC parks the memory controller on one of four clock/refresh sets
 * (F0..F3) when it changes DPM level; MC_ARB_CG's request field holds the
 * one it currently wants. Only si_copy_and_switch_arb_sets() programs that
 * field, and only with F0..F3, so a request outside that range is what a
 * level switch that died half-way leaves behind - every gfx ring timeout
 * dump snaps the register with request 0x9 in it, a healthy boot shows the
 * F1 set the initial F0->F1 switch leaves there.
 *
 * The response field is not a settle signal: it reads 0x4 on a healthy boot
 * and 0x4 in every hang dump, i.e. it never tracks the request.
 */
static bool si_arbiter_request_is_sane(struct pp_hwmgr *hwmgr)
{
	uint32_t req = si_rreg(hwmgr, mmMC_ARB_CG) &
		       MC_ARB_CG__CG_ARB_REQ_MASK;

	return req >= MC_CG_ARB_FREQ_F0 && req <= MC_CG_ARB_FREQ_F3;
}

/* Wait for the SMC to finish the level switch it is currently executing.
 *
 * TARGET_AND_CURRENT_PROFILE_INDEX carries both halves: TARGET_STATE is the
 * level the firmware was last asked for, CURRENT_STATE the one it has
 * actually reached, and they differ for the whole duration of a switch.
 * TARGET is not in smu_6_0_sh_mask.h, so the low nibble is spelled out
 * directly.
 *
 * MC_ARB_CG[CG_ARB_REQ] is read alongside it: F0..F3 is what a healthy
 * level switch leaves behind. When the switch is complete, target equals
 * current and the arbiter request is sane (F0..F3, not 0x09).
 */
static bool si_smc_level_is_settled(struct pp_hwmgr *hwmgr, uint32_t *idx_out)
{
	uint32_t idx = si_rreg(hwmgr, mmTARGET_AND_CURRENT_PROFILE_INDEX);
	uint32_t cur = (idx & TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX_MASK) >>
		       TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX__SHIFT;
	uint32_t req = si_rreg(hwmgr, mmMC_ARB_CG) & MC_ARB_CG__CG_ARB_REQ_MASK;

	if (idx_out)
		*idx_out = idx;

	return cur == (idx & 0xf) && (req == 0x09 || si_arbiter_request_is_sane(hwmgr));
}

/* Record the level window the SMC is left with, so the next write can tell
 * whether it changes anything.
 */
static void si_record_dpm_levels(struct pp_hwmgr *hwmgr, uint32_t enabled,
				 uint32_t forced)
{
	struct si_hwmgr *data = hwmgr->backend;

	data->dpm_enabled_levels = enabled;
	data->dpm_forced_levels = forced;
	data->dpm_levels_known = true;
}

/* The SMC forgets its level window when it is halted, resumed or handed a
 * new SW state, so the cache has to go away with it.
 */
static void si_forget_dpm_levels(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	data->dpm_levels_known = false;
}

/* The settle condition lives above with the helper; the body only reports
 * when the budget runs out.
 */
static void si_wait_for_level_settle(struct pp_hwmgr *hwmgr,
				     uint32_t budget_us)
{
	ktime_t deadline = ktime_add_us(ktime_get(), budget_us);
	uint32_t idx = 0;
	bool settled = false;

	/* A manual loop rather than read_poll_timeout: the condition needs two
	 * register reads, and the undecided first reading is worth one line -
	 * it is what the SMC reports while a switch is still running.
	 */
	for (;;) {
		settled = si_smc_level_is_settled(hwmgr, &idx);
		if (settled)
			break;
		if (ktime_compare(ktime_get(), deadline) > 0)
			break;
		usleep_range(SI_SMC_LEVEL_SETTLE_POLL_US >> 2,
			     SI_SMC_LEVEL_SETTLE_POLL_US);
	}

	if (!settled) {
		uint32_t cur = (idx & TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX_MASK) >>
				TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX__SHIFT;
		uint32_t req = si_rreg(hwmgr, mmMC_ARB_CG) & MC_ARB_CG__CG_ARB_REQ_MASK;

		/* A switch that never settles is the one case where the level
		 * window the driver just programmed is not what the SMC is
		 * running. Report it, but proceed anyway: the write itself
		 * succeeded, PowerPlay is still alive, and failing the whole
		 * write would tell userspace to retry a change that already
		 * took.
		 */
		pr_warn_ratelimited("si: SMC level switch did not settle within %u us (target %u current %u arb_req 0x%02x)\n",
				    budget_us, idx & 0xf, cur, req);
	}
}

/* Enforce a short pin-to-unpin spacing before handing the firmware the
 * unpin (SetForcedLevels(0)). This is cheap insurance only: the register
 * poll above is what spaces switches apart - no spacing tried, from
 * 460 ms through 60 s, survives the wedge on its own. Sleeps with the
 * smc mutex held, which is fine (mutex, and every other SMC user is
 * already serialized behind it).
 */
static void si_wait_pin_unpin_spacing(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	unsigned long elapsed_ms;

	if (!data->dpm_levels_known || !data->dpm_forced_levels)
		return;
	if (!data->dpm_last_pin_jiffies)
		return;

	elapsed_ms = jiffies_to_msecs(jiffies - data->dpm_last_pin_jiffies);
	if (elapsed_ms < SI_SMC_PIN_UNPIN_WARM_MS) {
		unsigned long wait_ms = SI_SMC_PIN_UNPIN_WARM_MS - elapsed_ms;

		pr_debug("si: unpin %lu ms after pin, waiting %lu ms for the SMC switch cooldown\n",
			 elapsed_ms, wait_ms);
		msleep(wait_ms);
	}
}

static int si_enable_dpm_tasks_locked(struct pp_hwmgr *hwmgr);
static int si_notify_smc_display_change(struct pp_hwmgr *hwmgr, bool has_display);
static void si_gpu_reset_work(struct work_struct *work);
static void si_schedule_gpu_reset(struct pp_hwmgr *hwmgr);

/* Set while si_recover_wedged_smc() re-uploads a wedged SMC. The enable
 * path refuses to run when the SMC reports running, but post-wedge that
 * report is made by IND reads that return zero whether the block is alive
 * or not - and the dpm_stop() just issued may or may not have landed for
 * the same reason. When set, the enable skips the running check and
 * re-uploads unconditionally: if the IND writes land, the firmware comes
 * back; if they do not, the uploads change nothing and the retry fails
 * exactly like before. Either way it cannot make a dead mailbox deader.
 */
/* Restart a SMC whose mailbox stopped answering and report whether it is
 * back. On 1002:6611 rev 0x87 the firmware wedges nondeterministically on a
 * level change out of a long idle: it answers the pin, then never answers
 * anything again - not the unpin at any spacing tried (460 ms through
 * 60 s), not Halt, not DisableULV - while the GPU keeps rendering and every
 * register stays readable. Post-wedge the SMC SRAM reads all zeros, so a
 * bare core reset cannot revive it (there is nothing left to execute);
 * only re-uploading the firmware and tables, exactly like the DPM
 * enable path does, brings the mailbox back. When that succeeds the write
 * is retried once on the fresh firmware instead of leaving PowerPlay dead
 * for the rest of the session.
 *
 * Only a running-but-deaf firmware is re-uploaded this way. A halted one is
 * mid-transaction somewhere above - resetting under it would corrupt the
 * SRAM upload in flight. A clock-gated or reset one needs the full DPM
 * bring-up, not a bounce. Both fail fast instead.
 *
 * This reuses the enable path unmodified (same values it programmed at
 * boot, so the reprogramming is idempotent, and the arbiter/MC steps in it
 * are ones the SMC performs live on every level change anyway). It runs
 * under the smc mutex the caller already holds.
 */
static bool si_recover_wedged_smc(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	int ret;

	if (!data || data->smc_halted || !si_smc_is_running(hwmgr))
		return false;

	pr_warn_ratelimited("si: SMC mailbox wedged, re-uploading firmware and tables\n");
	data->dpm_active = false;
	si_smc_dpm_stop(hwmgr);
	data->recovery_reupload = true;
	ret = si_enable_dpm_tasks_locked(hwmgr);
	data->recovery_reupload = false;
	if (ret) {
		pr_err("si: SMC re-upload failed, PowerPlay stays down\n");
		return false;
	}
	/* The enable path above ends telling a fresh-boot SMC there is no
	 * display. Mid-session there is one, and nothing will re-send
	 * HasDisplay until the configuration actually changes, so restore it
	 * here - otherwise every later memory clock switch skips its vblank
	 * synchronization. Advisory only: a failure here must not fail a
	 * recovery that otherwise landed.
	 */
	if (hwmgr->display_config && hwmgr->display_config->num_display > 0 &&
	    si_notify_smc_display_change(hwmgr, true))
		pr_warn_ratelimited("si: SMC recovered but display re-notify failed\n");
	return true;
}

/* True when the SMC SRAM/IND path no longer answers: the firmware-header
 * version reads back zero or garbage. Mirrors the validation in
 * si_process_firmware_header() (si_smumgr.c), which aborts re-uploads on
 * exactly this. si_smc_is_running() cannot be used here - post-wedge the
 * SYSCON bit test passes on all-zero IND reads, so a dead SMC reports
 * running. Quiet by design; the schedule site below logs.
 */
static bool si_smc_bus_dead(struct pp_hwmgr *hwmgr)
{
	struct si_smumgr *smu_data = hwmgr->smu_backend;
	uint32_t version = 0;

	if (!smu_data)
		return false;
	if (si_smc_read_sram_dword(hwmgr,
				   SISLANDS_SMC_FIRMWARE_HEADER_LOCATION +
				   SISLANDS_SMC_FIRMWARE_HEADER_version,
				   &version, smu_data->sram_end))
		return true;
	if (!version || (hwmgr->microcode_version_info.SMC &&
			 version != hwmgr->microcode_version_info.SMC))
		return true;
	return false;
}

/* GPU-reset recovery from a wedged SMC, opt-in via si_gpu_reset_recover.
 * Manual trigger (amdgpu_gpu_recover debugfs, same gpu_recover call below)
 * hard-hung the test box without a single persisted log line - no "GPU
 * reset begin", nothing - so this stays OFF by default: an automatic reset
 * on every wedge would turn "PowerPlay dead, box responsive" into a full
 * machine hang. Enable only over ssh with streaming dmesg and no live
 * desktop on the GPU.
 */
static bool si_gpu_reset_recover;
module_param(si_gpu_reset_recover, bool, 0644);
MODULE_PARM_DESC(si_gpu_reset_recover,
		 "Run a full GPU reset to recover a wedged SI SMC (default off: the reset path hard-hung 1002:6611 rev 0x87 without logging)");

/* GPU-reset recovery from a wedged SMC, Queued by si_schedule_gpu_reset()
 * once the SMC bounce above has proven the bus dead (header reads zero).
 * Mirrors amdgpu_debugfs_reset_work: NEED_FULL_RESET so a real ASIC reset
 * happens, SKIP_COREDUMP because the rest of the GPU is healthy and
 * rendering. Runs on the reset-domain workqueue, holding no driver locks,
 * so it can never deadlock against the pm.mutex /
 * stable_pstate_ctx_lock / si_smc_lock held by the sysfs write that
 * scheduled it. hwmgr_resume() reuses this backend (no re-kzalloc), so
 * the work struct and flags survive the reset; the wedge state is only
 * cleared after the SMC demonstrably answers again, otherwise the
 * fail-fast behaviour is kept and a reboot stays the answer.
 */
static void si_gpu_reset_work(struct work_struct *work)
{
	struct si_hwmgr *data = container_of(work, struct si_hwmgr,
					     gpu_reset_work);
	struct pp_hwmgr *hwmgr = data->hwmgr;
	struct amdgpu_device *adev;
	struct amdgpu_reset_context reset_context;
	int r;

	if (!hwmgr || !hwmgr->adev) {
		/* Backend teardown beat the work to it (fini cancels first,
		 * so this is unreachable); leave the flag for fini to see.
		 */
		return;
	}
	adev = hwmgr->adev;

	memset(&reset_context, 0, sizeof(reset_context));
	reset_context.method = AMD_RESET_METHOD_NONE;
	reset_context.reset_req_dev = adev;
	reset_context.src = AMDGPU_RESET_SRC_USER;
	set_bit(AMDGPU_NEED_FULL_RESET, &reset_context.flags);
	set_bit(AMDGPU_SKIP_COREDUMP, &reset_context.flags);

	pr_warn("si: SMC wedge confirmed, attempting GPU reset recovery (display and jobs will stall)\n");
	r = amdgpu_device_gpu_recover(adev, NULL, &reset_context);

	si_smc_lock(hwmgr);
	/* Verify with the header, not is_running: post-wedge the SYSCON bit
	 * test passes on all-zero reads, so a still-dead SMC reports
	 * running. Clearing the wedge state on that lie would turn the
	 * fail-fast back into 200 ms hangs per message.
	 */
	if (!r && !si_smc_bus_dead(hwmgr)) {
		data->smc_halted = false;
		data->dpm_levels_known = false;
		data->dpm_last_pin_jiffies = 0;
		pr_info("si: GPU reset recovered the SMC, PowerPlay is live again\n");
	} else {
		pr_err("si: GPU reset did not recover the SMC (ret=%d), reboot required\n",
		       r);
	}
	data->gpu_reset_pending = false;
	si_smc_unlock(hwmgr);
}

/* Queue the GPU-reset work after a proven-dead mailbox. Called with
 * si_smc_lock held, from the failure tail of si_program_dpm_levels():
 * queue_work() never sleeps, so the failing write still fails fast and
 * the reset happens asynchronously. Scheduled at most once per wedge;
 * the flag is cleared by the work, so a *new* wedge afterwards schedules
 * a new reset.
 */
static void si_schedule_gpu_reset(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;

	if (data->gpu_reset_pending)
		return;
	if (!si_gpu_reset_recover)
		return;
	if (!adev || !adev->reset_domain)
		return;

	data->gpu_reset_pending = true;
	pr_warn("si: SMC mailbox dead (header unreadable), scheduling GPU reset recovery\n");
	amdgpu_reset_domain_schedule(adev->reset_domain, &data->gpu_reset_work);
}

/* Program the SMC DPM level window: @enabled levels available, @forced
 * pinning the top one. This is the only place the two messages that move
 * the arbiter are sent from.
 */
static int si_program_dpm_levels(struct pp_hwmgr *hwmgr, uint32_t enabled,
				 uint32_t forced)
{
	struct si_hwmgr *data = hwmgr->backend;
	int ret = 0;
	int attempt = 0;

	si_smc_lock(hwmgr);

	/* A GPU-reset recovery is queued or running: the mailbox is unusable
	 * until it finishes. Fail fast so a level write does not burn a
	 * 200 ms timeout per message against a resetting GPU; -EAGAIN tells
	 * userspace the write is worth retrying once the reset lands.
	 */
	if (data->gpu_reset_pending) {
		si_smc_unlock(hwmgr);
		return -EAGAIN;
	}

retry:
	ret = 0;

	/* Let the switch the previous level write started finish before handing
	 * the firmware the next one. The mailbox acknowledgement is not the
	 * end of the switch - the pin that wedges this card is answered in
	 * ~39 ms, and a NoForcedLevel delivered 459 ms later, while the
	 * firmware is still running the pin's memory clock step, is never
	 * answered and never recovers. The same unpin 1.4 s later is answered
	 * in 31 us. Wait here and the unpin cannot land in that window.
	 */
	si_wait_for_level_settle(hwmgr, SI_SMC_LEVEL_SETTLE_BUDGET_US);

	if (forced) {
		/* HIGH: pin the top of the enabled window.
		 *
		 * forced is a firmware level index (1 = top of the enabled
		 * window), not the amd_dpm_forced_level enum sysfs hands us.
		 * Every caller already passes a literal 1 or 0 - see
		 * si_set_dpm_level() and si_force_dpm_level() - so this never
		 * sees AMD_DPM_FORCED_LEVEL_HIGH (0x8) on a 4-level table.
		 * Legacy si_dpm_force_performance_level() sends the same
		 * SetForcedLevels(1), and matching it does not avoid the
		 * LOW-after-HIGH wedge, so the enum was never the cause.
		 *
		 * Only reprogram the window when it actually changed: the
		 * common HIGH-from-AUTO pin already holds (4,0) and only the
		 * force is new. Windows ForceHighest sends 0x82,0 + 0x83,1 -
		 * effectively a force-only pin with no window change - and a
		 * redundant Enabled reprogram is one more MCLK-touching
		 * round trip inside the fragile window. After a
		 * halt/resume/table upload the cache is forgotten, so the
		 * window still goes out when it has to. (dool33: the
		 * force-only pin still wedges on the following unpin, so
		 * pin-path traffic is ruled out - the cold step itself is
		 * what kills the SMC power domain.)
		 */
		if ((!data->dpm_levels_known ||
		     data->dpm_enabled_levels != enabled) &&
		    si_send_msg_with_parameter(hwmgr, PPSMC_MSG_SetEnabledLevels, enabled))
			ret = -EINVAL;
		if (!ret &&
		    si_send_msg_with_parameter(hwmgr, PPSMC_MSG_SetForcedLevels, forced))
			ret = -EINVAL;
		if (!ret)
			data->dpm_last_pin_jiffies = jiffies;
	} else {
		/* Only drop the pin when one is known to be set. The messages run
		 * on the 200 ms slow budget and the SMC drops them outright if
		 * they land while it is still finishing the previous level
		 * switch, so sending them when nothing is pinned costs full
		 * timeouts per level write for no state change. A halted SMC
		 * comes back with no pin either way, so "unknown" means
		 * unpinned here.
		 *
		 * Unpin as SetForcedLevels(0) + SetEnabledLevels, matching
		 * Windows PhwSIslands Unforce (0x83,0 + 0x82,0) and legacy
		 * si_dpm_force_performance_level() LOW/AUTO. NoForcedLevel
		 * (0x41) is only for the pre-switch restrict path below, which
		 * runs while the SMC is known good before Halt; dool31 wedged
		 * exactly on the 0x41 unpin 1.5 s after a successful pin, and
		 * dool32/33 wedged identically on this 0x83,0 unpin, so the
		 * unpin message is not the variable - but 0x83,0 keeps parity
		 * with legacy LOW/AUTO and Windows Unforce.
		 */
		if (data->dpm_levels_known && data->dpm_forced_levels) {
			si_wait_pin_unpin_spacing(hwmgr);
			if (si_send_msg_with_parameter(hwmgr, PPSMC_MSG_SetForcedLevels, 0))
				ret = -EINVAL;
			if (!ret &&
			    si_send_msg_with_parameter(hwmgr, PPSMC_MSG_SetEnabledLevels, enabled))
				ret = -EINVAL;
		} else {
			if (si_send_msg_with_parameter(hwmgr, PPSMC_MSG_SetEnabledLevels, enabled))
				ret = -EINVAL;
		}
	}

	/* A level write that timed out above wedged the mailbox instead of just
	 * missing it: nothing answered afterwards in any trace. Bounce the
	 * microcontroller once and hand it the same window again on the fresh
	 * firmware. If that answers too, the write lands and the caller never
	 * sees the wedge. If the bus is dead instead (header unreadable),
	 * escalate to a GPU reset on the reset-domain workqueue: only a
	 * GPU-level reset re-powers this SMC, and the write path cannot run
	 * one synchronously from under pm.mutex. Either way the failing
	 * write still fails; the reset only decides whether the *next* write
	 * needs a reboot first. Escalation additionally requires the dead-bus
	 * signature (header unreadable): a bare timeout with live SRAM is a
	 * stuck transaction elsewhere, not for a full reset to fix.
	 */
	if (ret && !attempt++ && si_recover_wedged_smc(hwmgr))
		goto retry;
	if (ret && si_smc_bus_dead(hwmgr))
		si_schedule_gpu_reset(hwmgr);

	if (!ret)
		si_record_dpm_levels(hwmgr, enabled, forced);
	si_smc_unlock(hwmgr);

	return ret;
}

/* Program the level window for a userspace level write. A write that does
 * not change the window sends nothing at all: the message round trip
 * already waits for the SMC to take the previous one, so the only thing a
 * repeated write can do is re-start a switch that is already in the state
 * being asked for - which is exactly what a profile flapper produces (the
 * gfx ring timeouts were all triggered with the SMC mid-switch, and every
 * one of those sessions had a tool flipping power_dpm_force_performance_level
 * between settings that end in the same window).
 */
static int si_set_dpm_levels(struct pp_hwmgr *hwmgr, uint32_t enabled,
			     uint32_t forced)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (data->dpm_levels_known &&
	    data->dpm_enabled_levels == enabled &&
	    data->dpm_forced_levels == forced)
		return 0;

	return si_program_dpm_levels(hwmgr, enabled, forced);
}

static int si_restrict_performance_levels_before_switch(struct pp_hwmgr *hwmgr)
{
	/* The unpin below is a level message like any other: it must not land
	 * while the SMC is still running the previous switch, and the register
	 * poll cannot space a pin and its unpin apart - the firmware reports
	 * settled hundreds of milliseconds before it will take the unpin. See
	 * si_program_dpm_levels().
	 */
	si_wait_for_level_settle(hwmgr, SI_SMC_LEVEL_SETTLE_BUDGET_US);
	si_wait_pin_unpin_spacing(hwmgr);

	if (si_send_msg(hwmgr, PPSMC_MSG_NoForcedLevel))
		return -EINVAL;

	/* NoForcedLevel above already dropped the pin, so all that is left is
	 * the window change. This must NOT go through si_program_dpm_levels():
	 * that would send a second, redundant SetForcedLevels(0), because
	 * dpm_forced_levels is only cleared by si_record_dpm_levels() on the
	 * success path - the cache still shows the pin we just dropped, so the
	 * unpin goes out again.
	 *
	 * On 0x6611 rev 0x87 that duplicate is what wedges the SMC: the first
	 * one times out and so does every level message after it, while the
	 * firmware stays up and the rest of PowerPlay keeps working. Legacy
	 * si_dpm.c sends exactly these two messages and no third.
	 */
	if (si_send_msg_with_parameter(hwmgr, PPSMC_MSG_SetEnabledLevels, 1))
		return -EINVAL;

	si_record_dpm_levels(hwmgr, 1, 0);

	/* Wait for the SMC to finish its vblank-synchronised MCLK/arbiter step
	 * down to level 0 before si_smc_halt() freezes the microcontroller.
	 *
	 * A halted SMC still answers FlushDataCache and Resume, but a Halt that
	 * lands mid-switch is answered by a firmware that never leaves the
	 * switch it was in, so every later message times out and PowerPlay is
	 * dead for the rest of the session. The step down from a level the
	 * unwind left the SMC on takes hundreds of milliseconds - far past the
	 * 40 ms this used to allow - so poll the profile index and the arbiter
	 * request the SMC owns until both agree it is done, rather than
	 * assuming a couple of display frames. Writing F0 into MC_ARB_CG from
	 * under a running SMC fights the firmware for the register and desyncs
	 * the memory controller - do not.
	 */
	si_wait_for_level_settle(hwmgr, SI_SMC_LEVEL_SETTLE_BUDGET_US);

	return 0;
}

static int si_set_sw_state(struct pp_hwmgr *hwmgr)
{
	return si_send_msg(hwmgr, PPSMC_MSG_SwitchToSwState) ? -EINVAL : 0;
}

static int si_reset_to_default(struct pp_hwmgr *hwmgr)
{
	return si_switch_to_initial_state(hwmgr);
}

int si_switch_to_initial_state(struct pp_hwmgr *hwmgr)
{
	int ret;

	si_smc_lock(hwmgr);
	ret = si_send_msg(hwmgr, PPSMC_MSG_SwitchToInitialState);
	if (ret)
		ret = si_send_msg(hwmgr, PPSMC_MSG_ResetToDefaults);
	si_smc_unlock(hwmgr);
	return ret;
}

static int si_disable_ulv(struct pp_hwmgr *hwmgr)
{
	return si_send_msg(hwmgr, PPSMC_MSG_DisableULV) ? -EINVAL : 0;
}

static int si_notify_smc_display_change(struct pp_hwmgr *hwmgr, bool has_display)
{
	struct si_hwmgr *data = hwmgr->backend;
	PPSMC_Msg msg = has_display ? PPSMC_MSG_HasDisplay : PPSMC_MSG_NoDisplay;

	if (!data || !data->dpm_active || !si_smc_is_running(hwmgr))
		return 0;

	return si_send_msg(hwmgr, msg) ? -EINVAL : 0;
}

static void si_read_clock_registers(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	data->clock_registers.cg_spll_func_cntl = si_rreg(hwmgr, mmCG_SPLL_FUNC_CNTL);
	data->clock_registers.cg_spll_func_cntl_2 = si_rreg(hwmgr, mmCG_SPLL_FUNC_CNTL_2);
	data->clock_registers.cg_spll_func_cntl_3 = si_rreg(hwmgr, mmCG_SPLL_FUNC_CNTL_3);
	data->clock_registers.cg_spll_func_cntl_4 = si_rreg(hwmgr, mmCG_SPLL_FUNC_CNTL_4);
	data->clock_registers.cg_spll_spread_spectrum = si_rreg(hwmgr, mmCG_SPLL_SPREAD_SPECTRUM);
	data->clock_registers.cg_spll_spread_spectrum_2 = si_rreg(hwmgr, mmCG_SPLL_SPREAD_SPECTRUM_2);
	data->clock_registers.dll_cntl = si_rreg(hwmgr, mmDLL_CNTL);
	data->clock_registers.mclk_pwrmgt_cntl = si_rreg(hwmgr, mmMCLK_PWRMGT_CNTL);
	data->clock_registers.mpll_ad_func_cntl = si_rreg(hwmgr, mmMPLL_AD_FUNC_CNTL);
	data->clock_registers.mpll_dq_func_cntl = si_rreg(hwmgr, mmMPLL_DQ_FUNC_CNTL);
	data->clock_registers.mpll_func_cntl = si_rreg(hwmgr, mmMPLL_FUNC_CNTL);
	data->clock_registers.mpll_func_cntl_1 = si_rreg(hwmgr, mmMPLL_FUNC_CNTL_1);
	data->clock_registers.mpll_func_cntl_2 = si_rreg(hwmgr, mmMPLL_FUNC_CNTL_2);
	data->clock_registers.mpll_ss1 = si_rreg(hwmgr, mmMPLL_SS1);
	data->clock_registers.mpll_ss2 = si_rreg(hwmgr, mmMPLL_SS2);
}

static void si_enable_thermal_protection(struct pp_hwmgr *hwmgr, bool enable)
{
	if (enable)
		si_wreg_p(hwmgr, mmGENERAL_PWRMGT, 0,
			  ~GENERAL_PWRMGT__THERMAL_PROTECTION_DIS_MASK);
	else
		si_wreg_p(hwmgr, mmGENERAL_PWRMGT,
			  GENERAL_PWRMGT__THERMAL_PROTECTION_DIS_MASK,
			  ~GENERAL_PWRMGT__THERMAL_PROTECTION_DIS_MASK);
}

static void si_enable_acpi_power_management(struct pp_hwmgr *hwmgr)
{
	si_wreg_p(hwmgr, mmGENERAL_PWRMGT, GENERAL_PWRMGT__STATIC_PM_EN_MASK,
		  ~GENERAL_PWRMGT__STATIC_PM_EN_MASK);
}

static void si_program_ds_registers(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t tmp;

	if (!data->sclk_deep_sleep)
		return;

	/* DEEP_SLEEP_CLK_SEL field should be 0x10 on tahiti A0 */
	if (hwmgr->chip_id == CHIP_TAHITI && adev->rev_id == 0x0)
		tmp = 0x10;
	else
		tmp = 0x1;

	si_wreg_p(hwmgr, mmMISC_CLK_CNTL,
		  tmp << MISC_CLK_CNTL__DEEP_SLEEP_CLK_SEL__SHIFT,
		  ~MISC_CLK_CNTL__DEEP_SLEEP_CLK_SEL_MASK);
	si_wreg_p(hwmgr, mmCG_SPLL_AUTOSCALE_CNTL,
		  1 << CG_SPLL_AUTOSCALE_CNTL__AUTOSCALE_ON_SS_CLEAR__SHIFT,
		  ~(1 << CG_SPLL_AUTOSCALE_CNTL__AUTOSCALE_ON_SS_CLEAR__SHIFT));
}

/* legacy si_program_display_gap(), wired to display_config_changed */
static int si_program_display_gap(struct pp_hwmgr *hwmgr)
{
	const struct amd_pp_display_configuration *cfg = hwmgr->display_config;
	uint32_t tmp, pipe;

	tmp = si_rreg(hwmgr, mmCG_DISPLAY_GAP_CNTL) &
		~(CG_DISPLAY_GAP_CNTL__DISP1_GAP_MASK | CG_DISPLAY_GAP_CNTL__DISP2_GAP_MASK);
	if (cfg->num_display > 0)
		tmp |= R600_PM_DISPLAY_GAP_VBLANK_OR_WM << CG_DISPLAY_GAP_CNTL__DISP1_GAP__SHIFT;
	else
		tmp |= R600_PM_DISPLAY_GAP_IGNORE << CG_DISPLAY_GAP_CNTL__DISP1_GAP__SHIFT;

	if (cfg->num_display > 1)
		tmp |= R600_PM_DISPLAY_GAP_VBLANK_OR_WM << CG_DISPLAY_GAP_CNTL__DISP2_GAP__SHIFT;
	else
		tmp |= R600_PM_DISPLAY_GAP_IGNORE << CG_DISPLAY_GAP_CNTL__DISP2_GAP__SHIFT;

	si_wreg(hwmgr, mmCG_DISPLAY_GAP_CNTL, tmp);

	tmp = si_rreg(hwmgr, SI_DCCG_DISP_SLOW_SELECT_REG);
	pipe = (tmp & SI_DCCG_DISP1_SLOW_SELECT_MASK) >> SI_DCCG_DISP1_SLOW_SELECT_SHIFT;

	if (cfg->num_display > 0 && pipe != cfg->crtc_index) {
		pipe = cfg->crtc_index;

		tmp &= ~SI_DCCG_DISP1_SLOW_SELECT_MASK;
		tmp |= pipe << SI_DCCG_DISP1_SLOW_SELECT_SHIFT;
		si_wreg(hwmgr, SI_DCCG_DISP_SLOW_SELECT_REG, tmp);
	}

	/* Setting this to false forces the performance state to low if the crtcs are disabled.
	 * This can be a problem on PowerXpress systems or if you want to use the card
	 * for offscreen rendering or compute if there are no crtcs enabled.
	 */
	return si_notify_smc_display_change(hwmgr, cfg->num_display > 0);
}

static void si_enable_spread_spectrum(struct pp_hwmgr *hwmgr, bool enable)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (enable) {
		if (data->sclk_ss)
			si_wreg_p(hwmgr, mmGENERAL_PWRMGT,
				  GENERAL_PWRMGT__DYN_SPREAD_SPECTRUM_EN_MASK,
				  ~GENERAL_PWRMGT__DYN_SPREAD_SPECTRUM_EN_MASK);
	} else {
		si_wreg_p(hwmgr, mmCG_SPLL_SPREAD_SPECTRUM, 0,
			  ~CG_SPLL_SPREAD_SPECTRUM__SSEN_MASK);
		si_wreg_p(hwmgr, mmGENERAL_PWRMGT, 0,
			  ~GENERAL_PWRMGT__DYN_SPREAD_SPECTRUM_EN_MASK);
	}
}

/* legacy r600_calculate_u_and_p() */
static void si_calculate_u_and_p(uint32_t i, uint32_t r_c, uint32_t p_b,
				 uint32_t *p, uint32_t *u)
{
	uint32_t b_c = 0;
	uint32_t i_c;
	uint32_t tmp;

	i_c = (i * r_c) / 100;
	tmp = i_c >> p_b;

	while (tmp) {
		b_c++;
		tmp >>= 1;
	}

	*u = (b_c + 1) / 2;
	*p = i_c / (1 << (2 * (*u)));
}

static void si_setup_bsp(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t xclk = amdgpu_asic_get_xclk((struct amdgpu_device *)hwmgr->adev);

	si_calculate_u_and_p(data->asi, xclk, 16, &data->bsp, &data->bsu);

	si_calculate_u_and_p(data->pasi, xclk, 16, &data->pbsp, &data->pbsu);

	data->dsp = (data->bsp << CG_BSP__BSP__SHIFT) | (data->bsu << CG_BSP__BSU__SHIFT);
	data->psp = (data->pbsp << CG_BSP__BSP__SHIFT) | (data->pbsu << CG_BSP__BSU__SHIFT);

	si_wreg(hwmgr, mmCG_BSP, data->dsp);
}

static void si_program_git(struct pp_hwmgr *hwmgr)
{
	si_wreg_p(hwmgr, mmCG_GIT, R600_GICST_DFLT << CG_GIT__CG_GICST__SHIFT,
		  ~CG_GIT__CG_GICST_MASK);
}

static const uint32_t si_r600_utc[R600_PM_NUMBER_OF_TC] = {
	R600_UTC_DFLT_00,
	R600_UTC_DFLT_01,
	R600_UTC_DFLT_02,
	R600_UTC_DFLT_03,
	R600_UTC_DFLT_04,
	R600_UTC_DFLT_05,
	R600_UTC_DFLT_06,
	R600_UTC_DFLT_07,
	R600_UTC_DFLT_08,
	R600_UTC_DFLT_09,
	R600_UTC_DFLT_10,
	R600_UTC_DFLT_11,
	R600_UTC_DFLT_12,
	R600_UTC_DFLT_13,
	R600_UTC_DFLT_14,
};

static const uint32_t si_r600_dtc[R600_PM_NUMBER_OF_TC] = {
	R600_DTC_DFLT_00,
	R600_DTC_DFLT_01,
	R600_DTC_DFLT_02,
	R600_DTC_DFLT_03,
	R600_DTC_DFLT_04,
	R600_DTC_DFLT_05,
	R600_DTC_DFLT_06,
	R600_DTC_DFLT_07,
	R600_DTC_DFLT_08,
	R600_DTC_DFLT_09,
	R600_DTC_DFLT_10,
	R600_DTC_DFLT_11,
	R600_DTC_DFLT_12,
	R600_DTC_DFLT_13,
	R600_DTC_DFLT_14,
};

static void si_program_tp(struct pp_hwmgr *hwmgr)
{
	int i;
	enum r600_td td = R600_TD_DFLT;

	for (i = 0; i < R600_PM_NUMBER_OF_TC; i++)
		si_wreg(hwmgr, mmCG_FFCT_0 + i,
			(si_r600_utc[i] << CG_FFCT_0__UTC_0__SHIFT |
			 si_r600_dtc[i] << CG_FFCT_0__DTC_0__SHIFT));

	if (td == R600_TD_AUTO)
		si_wreg_p(hwmgr, mmSCLK_PWRMGT_CNTL, 0,
			  ~SCLK_PWRMGT_CNTL__FIR_FORCE_TREND_SEL_MASK);
	else
		si_wreg_p(hwmgr, mmSCLK_PWRMGT_CNTL,
			  SCLK_PWRMGT_CNTL__FIR_FORCE_TREND_SEL_MASK,
			  ~SCLK_PWRMGT_CNTL__FIR_FORCE_TREND_SEL_MASK);

	if (td == R600_TD_UP)
		si_wreg_p(hwmgr, mmSCLK_PWRMGT_CNTL, 0,
			  ~SCLK_PWRMGT_CNTL__FIR_TREND_MODE_MASK);

	if (td == R600_TD_DOWN)
		si_wreg_p(hwmgr, mmSCLK_PWRMGT_CNTL,
			  SCLK_PWRMGT_CNTL__FIR_TREND_MODE_MASK,
			  ~SCLK_PWRMGT_CNTL__FIR_TREND_MODE_MASK);
}

static void si_program_tpp(struct pp_hwmgr *hwmgr)
{
	si_wreg(hwmgr, mmCG_TPC, R600_TPC_DFLT);
}

static void si_program_sstp(struct pp_hwmgr *hwmgr)
{
	si_wreg(hwmgr, mmCG_SSP, (R600_SSTU_DFLT << CG_SSP__SSTU__SHIFT |
				  R600_SST_DFLT << CG_SSP__SST__SHIFT));
}

static void si_enable_display_gap(struct pp_hwmgr *hwmgr)
{
	uint32_t tmp = si_rreg(hwmgr, mmCG_DISPLAY_GAP_CNTL);

	tmp &= ~(CG_DISPLAY_GAP_CNTL__DISP1_GAP_MASK | CG_DISPLAY_GAP_CNTL__DISP2_GAP_MASK);
	tmp |= (R600_PM_DISPLAY_GAP_IGNORE << CG_DISPLAY_GAP_CNTL__DISP1_GAP__SHIFT |
		R600_PM_DISPLAY_GAP_IGNORE << CG_DISPLAY_GAP_CNTL__DISP2_GAP__SHIFT);

	tmp &= ~(CG_DISPLAY_GAP_CNTL__DISP1_GAP_MCHG_MASK | CG_DISPLAY_GAP_CNTL__DISP2_GAP_MCHG_MASK);
	tmp |= (R600_PM_DISPLAY_GAP_VBLANK << CG_DISPLAY_GAP_CNTL__DISP1_GAP_MCHG__SHIFT |
		R600_PM_DISPLAY_GAP_IGNORE << CG_DISPLAY_GAP_CNTL__DISP2_GAP_MCHG__SHIFT);
	si_wreg(hwmgr, mmCG_DISPLAY_GAP_CNTL, tmp);
}

static void si_program_vc(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	si_wreg(hwmgr, mmCG_FTV, data->vrc);
}

static void si_clear_vc(struct pp_hwmgr *hwmgr)
{
	si_wreg(hwmgr, mmCG_FTV, 0);
}

static void si_enable_voltage_control(struct pp_hwmgr *hwmgr, bool enable)
{
	if (enable)
		si_wreg_p(hwmgr, mmGENERAL_PWRMGT, GENERAL_PWRMGT__VOLT_PWRMGT_EN_MASK,
			  ~GENERAL_PWRMGT__VOLT_PWRMGT_EN_MASK);
	else
		si_wreg_p(hwmgr, mmGENERAL_PWRMGT, 0,
			  ~GENERAL_PWRMGT__VOLT_PWRMGT_EN_MASK);
}

/* ---- voltage tables (legacy si_construct_voltage_tables) ---- */

static void si_trim_voltage_table_to_fit_state_table(uint32_t max_voltage_steps,
						     struct atom_voltage_table *voltage_table)
{
	unsigned int i, diff;

	if (voltage_table->count <= max_voltage_steps)
		return;

	diff = voltage_table->count - max_voltage_steps;

	for (i = 0; i < max_voltage_steps; i++)
		voltage_table->entries[i] = voltage_table->entries[i + diff];

	voltage_table->count = max_voltage_steps;
}

static int si_get_svi2_voltage_table(const struct phm_clock_voltage_dependency_table *voltage_dependency_table,
				     struct atom_voltage_table *voltage_table)
{
	uint32_t i;

	if (voltage_dependency_table == NULL)
		return -EINVAL;

	voltage_table->mask_low = 0;
	voltage_table->phase_delay = 0;

	voltage_table->count = voltage_dependency_table->count;
	for (i = 0; i < voltage_table->count; i++) {
		voltage_table->entries[i].value = voltage_dependency_table->entries[i].v;
		voltage_table->entries[i].smio_low = 0;
	}

	return 0;
}

static int si_construct_voltage_tables(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	int ret;

	if (data->voltage_control) {
		ret = amdgpu_atombios_get_voltage_table(adev, VOLTAGE_TYPE_VDDC,
							VOLTAGE_OBJ_GPIO_LUT, &data->vddc_voltage_table);
		if (ret)
			return ret;

		if (data->vddc_voltage_table.count > SISLANDS_MAX_NO_VREG_STEPS)
			si_trim_voltage_table_to_fit_state_table(SISLANDS_MAX_NO_VREG_STEPS,
								 &data->vddc_voltage_table);
	} else if (data->voltage_control_svi2) {
		ret = si_get_svi2_voltage_table(hwmgr->dyn_state.vddc_dependency_on_mclk,
						&data->vddc_voltage_table);
		if (ret)
			return ret;
	} else {
		return -EINVAL;
	}

	if (data->vddci_control) {
		ret = amdgpu_atombios_get_voltage_table(adev, VOLTAGE_TYPE_VDDCI,
							VOLTAGE_OBJ_GPIO_LUT, &data->vddci_voltage_table);
		if (ret)
			return ret;

		if (data->vddci_voltage_table.count > SISLANDS_MAX_NO_VREG_STEPS)
			si_trim_voltage_table_to_fit_state_table(SISLANDS_MAX_NO_VREG_STEPS,
								 &data->vddci_voltage_table);
	}
	if (data->vddci_control_svi2) {
		ret = si_get_svi2_voltage_table(hwmgr->dyn_state.vddci_dependency_on_mclk,
						&data->vddci_voltage_table);
		if (ret)
			return ret;
	}

	if (data->mvdd_control) {
		ret = amdgpu_atombios_get_voltage_table(adev, VOLTAGE_TYPE_MVDDC,
							VOLTAGE_OBJ_GPIO_LUT, &data->mvdd_voltage_table);

		if (ret) {
			data->mvdd_control = false;
			return ret;
		}

		if (data->mvdd_voltage_table.count == 0) {
			data->mvdd_control = false;
			return -EINVAL;
		}

		if (data->mvdd_voltage_table.count > SISLANDS_MAX_NO_VREG_STEPS)
			si_trim_voltage_table_to_fit_state_table(SISLANDS_MAX_NO_VREG_STEPS,
								 &data->mvdd_voltage_table);
	}

	if (data->vddc_phase_shed_control) {
		ret = amdgpu_atombios_get_voltage_table(adev, VOLTAGE_TYPE_VDDC,
							VOLTAGE_OBJ_PHASE_LUT, &data->vddc_phase_shed_table);
		if (ret)
			data->vddc_phase_shed_control = false;

		if ((data->vddc_phase_shed_table.count == 0) ||
		    (data->vddc_phase_shed_table.count > SISLANDS_MAX_NO_VREG_STEPS))
			data->vddc_phase_shed_control = false;
	}

	return 0;
}

/* ---- power containment / CAC control messages ---- */

static bool si_should_disable_uvd_powertune(struct pp_hwmgr *hwmgr,
					    const struct si_power_state *ps)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (data->dyn_powertune_data.disable_uvd_powertune &&
	    ps->vclk && ps->dclk)
		return true;

	return false;
}

static int si_enable_power_containment(struct pp_hwmgr *hwmgr,
				       const struct si_power_state *new_state,
				       bool enable)
{
	struct si_hwmgr *data = hwmgr->backend;
	int ret = 0;

	if (data->enable_power_containment) {
		if (enable) {
			if (!si_should_disable_uvd_powertune(hwmgr, new_state)) {
				if (si_send_msg(hwmgr, PPSMC_TDPClampingActive))
					ret = -EINVAL;
			}
		} else {
			if (si_send_msg(hwmgr, PPSMC_TDPClampingInactive))
				ret = -EINVAL;
		}
	}

	return ret;
}

static int si_program_cac_config_registers(struct pp_hwmgr *hwmgr,
					   const struct si_cac_config_reg *cac_config_regs)
{
	const struct si_cac_config_reg *config_regs = cac_config_regs;
	uint32_t data = 0, offset;

	if (!config_regs)
		return -EINVAL;

	while (config_regs->offset != 0xFFFFFFFF) {
		switch (config_regs->type) {
		case SI_CACCONFIG_CGIND:
			offset = SI_SMC_CG_IND_START + config_regs->offset;
			if (offset < SI_SMC_CG_IND_END)
				data = si_rreg_smc(hwmgr, offset);
			break;
		default:
			data = si_rreg(hwmgr, config_regs->offset);
			break;
		}

		data &= ~config_regs->mask;
		data |= ((config_regs->value << config_regs->shift) & config_regs->mask);

		switch (config_regs->type) {
		case SI_CACCONFIG_CGIND:
			offset = SI_SMC_CG_IND_START + config_regs->offset;
			if (offset < SI_SMC_CG_IND_END)
				si_wreg_smc(hwmgr, offset, data);
			break;
		default:
			si_wreg(hwmgr, config_regs->offset, data);
			break;
		}
		config_regs++;
	}
	return 0;
}

static int si_initialize_hardware_cac_manager(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	int ret;

	if ((data->enable_cac == false) ||
	    (data->cac_configuration_required == false))
		return 0;

	ret = si_program_cac_config_registers(hwmgr, data->lcac_config);
	if (ret)
		return ret;
	ret = si_program_cac_config_registers(hwmgr, data->cac_override);
	if (ret)
		return ret;
	ret = si_program_cac_config_registers(hwmgr, data->cac_weights);
	if (ret)
		return ret;

	return 0;
}

static int si_enable_smc_cac(struct pp_hwmgr *hwmgr,
			     const struct si_power_state *new_state,
			     bool enable)
{
	struct si_hwmgr *data = hwmgr->backend;
	int ret = 0;

	if (data->enable_cac) {
		if (enable) {
			if (!si_should_disable_uvd_powertune(hwmgr, new_state)) {
				if (data->support_cac_long_term_average) {
					if (si_send_msg(hwmgr, PPSMC_CACLongTermAvgEnable))
						data->support_cac_long_term_average = false;
				}

				if (si_send_msg(hwmgr, PPSMC_MSG_EnableCac)) {
					ret = -EINVAL;
					data->cac_enabled = false;
				} else {
					data->cac_enabled = true;
				}

				if (data->enable_dte) {
					if (si_send_msg(hwmgr, PPSMC_MSG_EnableDTE))
						ret = -EINVAL;
				}
			}
		} else if (data->cac_enabled) {
			if (data->enable_dte)
				si_send_msg(hwmgr, PPSMC_MSG_DisableDTE);

			si_send_msg(hwmgr, PPSMC_MSG_DisableCac);

			data->cac_enabled = false;

			if (data->support_cac_long_term_average)
				si_send_msg(hwmgr, PPSMC_CACLongTermAvgDisable);
		}
	}
	return ret;
}

/* ---- PCIe link speed (legacy si_request_link_speed_change_*) ---- */

static enum si_pcie_gen si_get_maximum_link_speed(const struct si_power_state *state)
{
	int i;
	uint16_t pcie_speed, max_speed = 0;

	for (i = 0; i < state->performance_level_count; i++) {
		pcie_speed = state->performance_levels[i].pcie_gen;
		if (max_speed < pcie_speed)
			max_speed = pcie_speed;
	}
	return max_speed;
}

static void si_request_link_speed_change_before_state_change(struct pp_hwmgr *hwmgr,
							     const struct si_power_state *new_state,
							     const struct si_power_state *current_state)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	enum si_pcie_gen target_link_speed = si_get_maximum_link_speed(new_state);
	enum si_pcie_gen current_link_speed;

	if (data->force_pcie_gen == SI_PCIE_GEN_INVALID)
		current_link_speed = si_get_maximum_link_speed(current_state);
	else
		current_link_speed = data->force_pcie_gen;

	data->force_pcie_gen = SI_PCIE_GEN_INVALID;
	data->pspp_notify_required = false;
	if (target_link_speed > current_link_speed) {
		switch (target_link_speed) {
#if defined(CONFIG_ACPI)
		case SI_PCIE_GEN3:
			if (amdgpu_acpi_pcie_performance_request(adev, PCIE_PERF_REQ_GEN3, false) == 0)
				break;
			data->force_pcie_gen = SI_PCIE_GEN2;
			if (current_link_speed == SI_PCIE_GEN2)
				break;
			fallthrough;
		case SI_PCIE_GEN2:
			if (amdgpu_acpi_pcie_performance_request(adev, PCIE_PERF_REQ_GEN2, false) == 0)
				break;
			fallthrough;
#endif
		default:
			data->force_pcie_gen = si_get_current_pcie_speed(hwmgr);
			break;
		}
	} else {
		if (target_link_speed < current_link_speed)
			data->pspp_notify_required = true;
	}
}

static void si_notify_link_speed_change_after_state_change(struct pp_hwmgr *hwmgr,
							   const struct si_power_state *new_state,
							   const struct si_power_state *current_state)
{
	struct si_hwmgr *data = hwmgr->backend;
	enum si_pcie_gen target_link_speed = si_get_maximum_link_speed(new_state);
	uint8_t request;

	if (data->pspp_notify_required) {
		if (target_link_speed == SI_PCIE_GEN3)
			request = PCIE_PERF_REQ_GEN3;
		else if (target_link_speed == SI_PCIE_GEN2)
			request = PCIE_PERF_REQ_GEN2;
		else
			request = PCIE_PERF_REQ_GEN1;

		if ((request == PCIE_PERF_REQ_GEN1) &&
		    (si_get_current_pcie_speed(hwmgr) > 0))
			return;

#if defined(CONFIG_ACPI)
		amdgpu_acpi_pcie_performance_request(hwmgr->adev, request, false);
#endif
	}
}

/* legacy si_set_pcie_lane_width_in_smc(): the lane width comes from
 * the pp_power_state caps (ATOM_PPLIB_PCIE_LINK_WIDTH), so compare the
 * hwmgr request/current states rather than the hardware states.
 */
static void si_set_pcie_lane_width_in_smc(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t lane_width;
	uint32_t new_lane_width, current_lane_width;

	if (!hwmgr->request_ps || !hwmgr->current_ps)
		return;

	new_lane_width = hwmgr->request_ps->pcie.lanes;
	current_lane_width = hwmgr->current_ps->pcie.lanes;

	if (new_lane_width != current_lane_width) {
		amdgpu_set_pcie_lanes(adev, new_lane_width);
		lane_width = amdgpu_get_pcie_lanes(adev);
		si_smc_write_soft_register(hwmgr, SI_SMC_SOFT_REGISTER_non_ulv_pcie_link_width,
					   lane_width);
	}
}

/* ---- UVD / VCE clocks around a state switch ---- */

static void si_set_uvd_clock_before_set_eng_clock(struct pp_hwmgr *hwmgr,
						  const struct si_power_state *new_state,
						  const struct si_power_state *current_state)
{
	if ((new_state->vclk == current_state->vclk) &&
	    (new_state->dclk == current_state->dclk))
		return;

	if (new_state->performance_levels[new_state->performance_level_count - 1].sclk >=
	    current_state->performance_levels[current_state->performance_level_count - 1].sclk)
		return;

	amdgpu_asic_set_uvd_clocks((struct amdgpu_device *)hwmgr->adev,
				   new_state->vclk, new_state->dclk);
}

static void si_set_uvd_clock_after_set_eng_clock(struct pp_hwmgr *hwmgr,
						 const struct si_power_state *new_state,
						 const struct si_power_state *current_state)
{
	if ((new_state->vclk == current_state->vclk) &&
	    (new_state->dclk == current_state->dclk))
		return;

	if (new_state->performance_levels[new_state->performance_level_count - 1].sclk <
	    current_state->performance_levels[current_state->performance_level_count - 1].sclk)
		return;

	amdgpu_asic_set_uvd_clocks((struct amdgpu_device *)hwmgr->adev,
				   new_state->vclk, new_state->dclk);
}

/* legacy si_set_vce_clock(): evclk/ecclk come from the VCE state
 * picked in si_apply_state_adjust_rules().
 */
static void si_set_vce_clock(struct pp_hwmgr *hwmgr,
			     const struct si_power_state *new_rps,
			     const struct si_power_state *old_rps)
{
	struct amdgpu_device *adev = hwmgr->adev;

	if ((old_rps->evclk != new_rps->evclk) ||
	    (old_rps->ecclk != new_rps->ecclk)) {
		/* Turn the clocks on when encoding, off otherwise */
		dev_dbg(adev->dev, "set VCE clocks: %u, %u\n",
			new_rps->evclk, new_rps->ecclk);

		if (new_rps->evclk || new_rps->ecclk) {
			amdgpu_asic_set_vce_clocks(adev, new_rps->evclk,
						   new_rps->ecclk);
			amdgpu_device_ip_set_clockgating_state(
				adev, AMD_IP_BLOCK_TYPE_VCE, AMD_CG_STATE_UNGATE);
			amdgpu_device_ip_set_powergating_state(
				adev, AMD_IP_BLOCK_TYPE_VCE, AMD_PG_STATE_UNGATE);
		} else {
			amdgpu_device_ip_set_powergating_state(
				adev, AMD_IP_BLOCK_TYPE_VCE, AMD_PG_STATE_GATE);
			amdgpu_device_ip_set_clockgating_state(
				adev, AMD_IP_BLOCK_TYPE_VCE, AMD_CG_STATE_GATE);
			amdgpu_asic_set_vce_clocks(adev, 0, 0);
		}
	}
}

/* ---- ULV ---- */

static bool si_is_state_ulv_compatible(struct pp_hwmgr *hwmgr,
				       const struct si_power_state *state)
{
	const struct si_hwmgr *data = hwmgr->backend;
	const struct si_ulv_param *ulv = &data->ulv;
	const struct amd_pp_display_configuration *cfg = hwmgr->display_config;
	const struct phm_clock_voltage_dependency_table *dep =
		hwmgr->dyn_state.vddc_dependency_on_display_clock;
	uint32_t i;

	if (state->performance_levels[0].mclk != ulv->pl.mclk)
		return false;

	if (cfg) {
		if ((cfg->min_core_set_clock && cfg->min_core_set_clock > ulv->pl.sclk) ||
		    (cfg->min_mem_set_clock && cfg->min_mem_set_clock > ulv->pl.mclk))
			return false;

		if (dep) {
			for (i = 0; i < dep->count; i++) {
				if (cfg->display_clk <= dep->entries[i].clk) {
					if (ulv->pl.vddc < dep->entries[i].v)
						return false;
				}
			}
		}
	}

	if ((state->vclk != 0) || (state->dclk != 0))
		return false;

	return true;
}

static int si_set_power_state_conditionally_enable_ulv(struct pp_hwmgr *hwmgr,
						       const struct si_power_state *new_state)
{
	const struct si_hwmgr *data = hwmgr->backend;
	const struct si_ulv_param *ulv = &data->ulv;

	if (ulv->supported) {
		if (si_is_state_ulv_compatible(hwmgr, new_state))
			return si_send_msg(hwmgr, PPSMC_MSG_EnableULV) ? -EINVAL : 0;
	}
	return 0;
}

/* ---- asic setup / DPM enable / disable (legacy si_dpm_setup_asic,
 *      si_dpm_enable, si_dpm_disable) ---- */

/* The pp_power_state a hardware state belongs to: the SI state lives
 * behind the .hardware member of the pp_power_state (see
 * si_get_pp_table_entry()).
 */
static const struct pp_power_state *si_pp_state_of(const struct pp_hw_power_state *hw_ps)
{
	if (!hw_ps)
		return NULL;

	return (const struct pp_power_state *)
		((const uint8_t *)hw_ps - offsetof(struct pp_power_state, hardware));
}

/* legacy amdgpu_dpm_pick_power_state(POWER_STATE_TYPE_INTERNAL_THERMAL):
 * the VBIOS state classified ATOM_PPLIB_CLASSIFICATION_THERMAL. When the
 * VBIOS has none, the legacy falls back to the ACPI state
 * (legacy_dpm.c: THERMAL -> ACPI).
 */
static void si_find_thermal_state(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	struct pp_power_state *state;
	const struct si_power_state *si_state;
	unsigned int i;

	if (!data)
		return;

	data->thermal_state_index = -1;

	if (!hwmgr->ps || !hwmgr->ps_size || !hwmgr->num_ps)
		return;

	/* A state without performance levels cannot be run, the state
	 * switch would fail with it.
	 */
	state = hwmgr->ps;
	for (i = 0; i < hwmgr->num_ps; i++) {
		si_state = cast_const_phw_si_power_state(&state->hardware);
		if (si_state && si_state->performance_level_count &&
		    (state->classification.flags & PP_StateClassificationFlag_Thermal)) {
			data->thermal_state_index = i;
			break;
		}
		state = (struct pp_power_state *)((unsigned long)state +
						  hwmgr->ps_size);
	}

	if (data->thermal_state_index < 0) {
		state = hwmgr->ps;
		for (i = 0; i < hwmgr->num_ps; i++) {
			si_state = cast_const_phw_si_power_state(&state->hardware);
			if (si_state && si_state->performance_level_count &&
			    (state->classification.flags & PP_StateClassificationFlag_ACPI)) {
				data->thermal_state_index = i;
				break;
			}
			state = (struct pp_power_state *)((unsigned long)state +
							  hwmgr->ps_size);
		}
	}

	if (data->thermal_state_index < 0) {
		dev_warn(adev->dev, "si: no thermal state in the VBIOS, the driver level thermal downclock is not available\n");
		return;
	}

	state = (struct pp_power_state *)((unsigned long)hwmgr->ps +
					 (size_t)data->thermal_state_index * hwmgr->ps_size);
	dev_info(adev->dev, "si: thermal state %u (class 0x%x, ui label %u)\n",
		 data->thermal_state_index, state->classification.flags,
		 state->classification.ui_label);
}

/* legacy POWER_STATE_TYPE_INTERNAL_THERMAL: while the die is too hot the
 * VBIOS thermal state is run instead of the user state.
 *
 * Only the hardware part of the request state is replaced, its id stays
 * the id of the user state, so that si_reseed_request_state() keeps
 * re-seeding from the right table entry and the user state comes back
 * unchanged when the die cooled down again.
 */
static void si_apply_thermal_state(struct pp_hwmgr *hwmgr,
				   struct pp_power_state *request)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct pp_power_state *thermal;

	if (!data->pristine_ps)
		return;

	thermal = (const struct pp_power_state *)
		((const uint8_t *)data->pristine_ps +
		 (size_t)data->thermal_state_index * hwmgr->ps_size);

	memcpy((uint8_t *)request + offsetof(struct pp_power_state, hardware),
	       (const uint8_t *)thermal + offsetof(struct pp_power_state, hardware),
	       hwmgr->ps_size - offsetof(struct pp_power_state, hardware));
}

static int si_setup_asic_task(struct pp_hwmgr *hwmgr)
{
	si_read_clock_registers(hwmgr);
	si_enable_acpi_power_management(hwmgr);
	si_find_thermal_state(hwmgr);

	/* legacy si_dpm_init tail: make sure the DC limits are valid. The
	 * VBIOS limit table and a battery classified state may have filled
	 * them in already, only when nothing did the AC limits are used.
	 * This has to run after the state table was parsed, the states are
	 * where the battery limits come from.
	 */
	if ((hwmgr->dyn_state.max_clock_voltage_on_dc.sclk == 0) ||
	    (hwmgr->dyn_state.max_clock_voltage_on_dc.mclk == 0))
		hwmgr->dyn_state.max_clock_voltage_on_dc =
			hwmgr->dyn_state.max_clock_voltage_on_ac;

	return 0;
}

/* ---- debugfs: SMC SRAM tables as the firmware sees them ----
 *
 * /sys/kernel/debug/amdgpu_si/smc_tables dumps every table region this
 * backend uploads (state table with initial/ACPI/ULV/driver states and
 * the DPM2 parameters, soft registers, MC/ARB tables, CAC/DTE config,
 * SPLL table, PAPM, fan table) as dwords, read back from SMC SRAM. The
 * same file exists in the legacy si_dpm build, so the two can be diffed.
 */
static int si_smc_tables_show(struct seq_file *m, void *unused)
{
	struct pp_hwmgr *hwmgr = m->private;
	struct si_smumgr *smu_data = hwmgr->smu_backend;
	const struct {
		const char *name;
		uint32_t start;
		uint32_t size;
	} regions[] = {
		{ "soft_regs",   smu_data->soft_regs_start,     SI_SMC_SOFT_REGISTER_svi_rework_gpio_id_svc + 4 },
		{ "state_table", smu_data->state_table_start,   sizeof(SISLANDS_SMC_STATETABLE) },
		{ "mc_reg_table", smu_data->mc_reg_table_start, sizeof(SMC_SIslands_MCRegisters) },
		{ "arb_table",   smu_data->arb_table_start,     sizeof(SMC_SIslands_MCArbDramTimingRegisters) },
		{ "cac_table",   smu_data->cac_table_start,     sizeof(PP_SIslands_CacConfig) },
		{ "dte_table",   smu_data->dte_table_start,     sizeof(Smc_SIslands_DTE_Configuration) },
		{ "spll_table",  smu_data->spll_table_start,    sizeof(SMC_SISLANDS_SPLL_DIV_TABLE) },
		{ "papm_cfg",    smu_data->papm_cfg_table_start, sizeof(PP_SIslands_PAPMParameters) },
		{ "fan_table",   smu_data->fan_table_start,     sizeof(PP_SIslands_FanTable) },
	};
	unsigned int r, off;
	uint32_t val;

	seq_printf(m, "backend: powerplay si_hwmgr\n");
	for (r = 0; r < ARRAY_SIZE(regions); r++) {
		seq_printf(m, "\n[%s] start 0x%x size %u\n", regions[r].name,
			   regions[r].start, regions[r].size);
		if (!regions[r].start)
			continue;
		for (off = 0; off < regions[r].size; off += 4) {
			if ((off & 31) == 0)
				seq_printf(m, "%s+%04x:", regions[r].name, off);
			if (si_smc_read_sram_dword(hwmgr, regions[r].start + off,
						   &val, smu_data->sram_end))
				seq_puts(m, " ????????");
			else
				seq_printf(m, " %08x", val);
			if ((off & 31) == 28 || off + 4 >= regions[r].size)
				seq_putc(m, '\n');
		}
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(si_smc_tables);

/* /sys/kernel/debug/amdgpu_si/live_state prints, on demand, the same power
 * management registers and SMC program counter samples that are captured
 * at a GPU hang (see si_dump_state()). Read it at idle, under load and
 * while stepping through the levels for a healthy baseline to compare a
 * hang snapshot against.
 */
static void si_capture_state(struct pp_hwmgr *hwmgr, struct si_state_snapshot *s);
static void si_print_snapshot(struct pp_hwmgr *hwmgr, struct drm_printer *p,
			      const struct si_state_snapshot *s, const char *tag);
static int si_apply_level_mask(struct pp_hwmgr *hwmgr, uint32_t mask,
			       uint32_t levels);
static int si_restore_dpm_level_window(struct pp_hwmgr *hwmgr);
static uint32_t si_get_current_profile_index(struct pp_hwmgr *hwmgr);
static uint32_t si_get_current_sclk(struct pp_hwmgr *hwmgr);
static uint32_t si_measure_gpu_busy(struct pp_hwmgr *hwmgr);
static uint32_t si_get_gpu_busy(struct pp_hwmgr *hwmgr);
static void si_busy_start(struct pp_hwmgr *hwmgr);

static int si_live_state_show(struct seq_file *m, void *unused)
{
	struct pp_hwmgr *hwmgr = m->private;
	struct si_state_snapshot snap;
	struct drm_printer p = drm_seq_file_printer(m);

	si_capture_state(hwmgr, &snap);
	si_print_snapshot(hwmgr, &p, &snap, "live");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(si_live_state);

/* ---- debugfs: raw SMC SRAM sweep for activity/power correlation ----
 *
 * /sys/kernel/debug/amdgpu_si/sram_scan dumps every SRAM dword from 0 to
 * sram_end. Capture it at idle and under load and diff the two: any word
 * tracking GPU activity (Windows reads ActivityCounter/ClockCounter pairs
 * for its percent; SI firmware keeps CAC long-term-average accumulators
 * and PAPM estimates in SRAM) shows up as a diff. The header records
 * jiffies, the SMC level index, the GUI duty sample and the power
 * estimate so captures are self-describing. Read-only; same mechanism
 * as smc_tables, just the full range.
 */
static int si_sram_scan_show(struct seq_file *m, void *unused)
{
	struct pp_hwmgr *hwmgr = m->private;
	struct si_smumgr *smu_data = hwmgr->smu_backend;
	uint32_t addr, val;

	seq_printf(m, "backend: powerplay si_hwmgr sram_scan jiffies %lu level %u busy %u\n",
		   jiffies, si_get_current_profile_index(hwmgr),
		   si_get_gpu_busy(hwmgr));
	for (addr = 0; addr < smu_data->sram_end; addr += 4) {
		if ((addr & 31) == 0)
			seq_printf(m, "%05x:", addr);
		if (si_smc_read_sram_dword(hwmgr, addr, &val, smu_data->sram_end))
			seq_puts(m, " ????????");
		else
			seq_printf(m, " %08x", val);
		if ((addr & 31) == 28)
			seq_putc(m, '\n');
	}
	seq_putc(m, '\n');
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(si_sram_scan);

/* GRBM_STATUS offset (gfx_6_0_d.h mmGRBM_STATUS) and GFX engine busy mask
 * (gfx_6_0_sh_mask.h), kept local so this file does not pull in a second
 * big register header.
 * Real 3D/compute engine busy mask tracks active rendering and shader execution:
 *   CB_BUSY  (bit 30 = 0x40000000u) Color Block / ROPs
 *   DB_BUSY  (bit 26 = 0x04000000u) Depth / Stencil Block
 *   SC_BUSY  (bit 24 = 0x01000000u) Scan Converter / Rasterizer
 *   SPI_BUSY (bit 22 = 0x00400000u) Shader Pipe Interpolator (CU wave dispatch)
 *   SX_BUSY  (bit 20 = 0x00100000u) Shader Export
 *   TA_BUSY  (bit 14 = 0x00004000u) Texture Addresser (CU samplers)
 * Excludes front-end command & geometry state blocks (IA, VGT, PA, WD)
 * which toggle on periodic fence checks, ring synchronizations, and context
 * switches once a 3D context has been bound, as well as GUI_ACTIVE (bit 31),
 * CP_BUSY (bit 29), CP_COHERENCY_BUSY (bit 28), BCI_BUSY (bit 23), and FIFO
 * pending bits.
 */
#define SI_GRBM_STATUS_REG		0x2004
#define SI_GRBM_STATUS_GUI_ACTIVE	0x80000000
#define SI_GRBM_STATUS_GFX_BUSY_MASK	0x45504000u

/* ---- debugfs: CG power-block register sweep ----
 *
 * Dumps MMIO dwords 0x1e0-0x210 (power management block: GENERAL_PWRMGT,
 * SCLK_PWRMGT_CNTL, TARGET_AND_CURRENT_PROFILE_INDEX at 0x1e6, CG_BSP at
 * 0x1ff, CG_AT/CG_GIT at 0x200/0x201, plus undocumented 0x1e3-0x1e5) and
 * evaluates the Windows SI activity formula live: EDI = CG_BSP[15:0],
 * ECX = reg 0x1e5[15:0] when its bit 4 is set, pct = ECX*200/EDI (see
 * Windows PhwSIslands activity path). Capture at idle and under load and
 * compare against the sclk/level/busy reference in the header: the
 * formula is portable iff pct tracks it.
 */
static int si_cg_regs_show(struct seq_file *m, void *unused)
{
	struct pp_hwmgr *hwmgr = m->private;
	struct si_hwmgr *data = hwmgr->backend;

	seq_printf(m, "backend: powerplay si_hwmgr cg_regs sclk %u level %u busy %u\n",
		   si_get_current_sclk(hwmgr), si_get_current_profile_index(hwmgr),
		   si_get_gpu_busy(hwmgr));
	seq_printf(m, "vrc: 0x%08x\n", data->vrc);
	seq_printf(m, "cg_mult_thermal_status: 0x%08x (temp %d mC)\n",
		   si_rreg(hwmgr, mmCG_MULT_THERMAL_STATUS), si_dpm_get_temp(hwmgr));
	seq_printf(m, "cg_thermal_status: 0x%08x  cg_thermal_int: 0x%08x  cg_thermal_ctrl: 0x%08x\n",
		   si_rreg(hwmgr, mmCG_THERMAL_STATUS),
		   si_rreg(hwmgr, mmCG_THERMAL_INT),
		   si_rreg(hwmgr, mmCG_THERMAL_CTRL));
	seq_printf(m, "misc_clk_cntl: 0x%08x  cg_spll_autoscale_cntl: 0x%08x  general_pwrmgt: 0x%08x\n",
		   si_rreg(hwmgr, mmMISC_CLK_CNTL),
		   si_rreg(hwmgr, mmCG_SPLL_AUTOSCALE_CNTL),
		   si_rreg(hwmgr, mmGENERAL_PWRMGT));
	seq_printf(m, "state: dpm_level=%d thermal_active=%d thermal_state_idx=%d sclk_ds=%d dpm_running=%d manual_mask=0x%x\n",
		   hwmgr->dpm_level, data->thermal_active, data->thermal_state_index,
		   data->sclk_deep_sleep, smum_is_dpm_running(hwmgr), data->manual_level_mask);
	seq_printf(m, "00780 (mmGENERAL_PWRMGT): %08x\n", si_rreg(hwmgr, mmGENERAL_PWRMGT));
	seq_printf(m, "00784 (mmCG_TPC): %08x\n", si_rreg(hwmgr, mmCG_TPC));
	seq_printf(m, "00788 (mmSCLK_PWRMGT_CNTL): %08x\n", si_rreg(hwmgr, mmSCLK_PWRMGT_CNTL));
	seq_printf(m, "00798 (mmTARGET_AND_CURRENT_PROFILE_INDEX): %08x\n", si_rreg(hwmgr, mmTARGET_AND_CURRENT_PROFILE_INDEX));
	seq_printf(m, "007bc (mmCG_FTV): %08x\n", si_rreg(hwmgr, mmCG_FTV));
	seq_printf(m, "007c0 (mmCG_FFCT_0): %08x\n", si_rreg(hwmgr, mmCG_FFCT_0));
	seq_printf(m, "007fc (mmCG_BSP): %08x\n", si_rreg(hwmgr, mmCG_BSP));
	seq_printf(m, "00800 (mmCG_AT): %08x\n", si_rreg(hwmgr, mmCG_AT));
	seq_printf(m, "00804 (mmCG_GIT): %08x\n", si_rreg(hwmgr, mmCG_GIT));
	seq_printf(m, "0080c (mmCG_SSP): %08x\n", si_rreg(hwmgr, mmCG_SSP));
	seq_printf(m, "00828 (mmCG_DISPLAY_GAP_CNTL): %08x\n", si_rreg(hwmgr, mmCG_DISPLAY_GAP_CNTL));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(si_cg_regs);

/* legacy si_dpm_print_power_state(): dump one power state.
 *
 * The legacy backend dumped the states of the VBIOS table into the
 * kernel log at init (amdgpu_pm_print_power_states()) and around every
 * state switch. PowerPlay has no such dump, so the states are written
 * to the debugfs file below and this hook prints the one state the
 * framework asks for.
 */
static void si_print_power_state(struct pp_hwmgr *hwmgr, const void *ps)
{
	struct amdgpu_device *adev = hwmgr->adev;
	const struct pp_power_state *state = ps;
	const struct si_power_state *si_ps;
	const struct si_performance_level *pl;
	unsigned int i;

	if (!state)
		return;

	si_ps = cast_const_phw_si_power_state(&state->hardware);
	if (!si_ps)
		return;

	drm_dbg(adev_to_drm(adev), "\tuvd    vclk: %d dclk: %d\n",
		si_ps->vclk, si_ps->dclk);
	drm_dbg(adev_to_drm(adev), "\tvce    evclk: %d ecclk: %d\n",
		si_ps->evclk, si_ps->ecclk);
	for (i = 0; i < si_ps->performance_level_count; i++) {
		pl = &si_ps->performance_levels[i];
		drm_dbg(adev_to_drm(adev),
			"\t\tpower level %u    sclk: %u mclk: %u vddc: %u vddci: %u pcie gen: %u\n",
			i, pl->sclk, pl->mclk, pl->vddc, pl->vddci,
			pl->pcie_gen + 1);
	}
}

/* legacy si_dpm_debugfs_print_current_performance_level(): the level
 * the GPU runs on right now.
 */
static void si_debugfs_print_current_performance_level(struct pp_hwmgr *hwmgr,
							struct seq_file *m)
{
	const struct si_power_state *ps;
	const struct si_performance_level *pl;
	uint32_t current_index;

	if (!hwmgr->current_ps)
		return;

	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps)
		return;

	current_index = si_get_current_profile_index(hwmgr);
	if (current_index >= ps->performance_level_count) {
		seq_printf(m, "invalid dpm profile %u\n", current_index);
		return;
	}

	pl = &ps->performance_levels[current_index];
	seq_printf(m, "uvd    vclk: %d dclk: %d\n", ps->vclk, ps->dclk);
	seq_printf(m, "vce    evclk: %d ecclk: %d\n", ps->evclk, ps->ecclk);
	seq_printf(m, "power level %u    sclk: %u mclk: %u vddc: %u vddci: %u pcie gen: %u\n",
		   current_index, pl->sclk, pl->mclk, pl->vddc, pl->vddci,
		   pl->pcie_gen + 1);
}

/* The VBIOS state table, the equivalent of the state dump the legacy
 * backend wrote into the kernel log at init.
 */
static int si_power_states_show(struct seq_file *m, void *unused)
{
	struct pp_hwmgr *hwmgr = m->private;
	const struct pp_power_state *state;
	const struct si_power_state *ps;
	unsigned int i, j, states;

	if (!hwmgr->ps || !hwmgr->ps_size)
		return 0;

	states = hwmgr->num_ps;
	state = hwmgr->ps;
	for (i = 0; i < states; i++) {
		ps = cast_const_phw_si_power_state(&state->hardware);
		if (ps) {
			seq_printf(m, "state %u (ui label %u, class 0x%x, %u levels):\n",
				   state->id, state->classification.ui_label,
				   state->classification.flags,
				   ps->performance_level_count);
			for (j = 0; j < ps->performance_level_count; j++)
				seq_printf(m,
					"\tpower level %u    sclk: %u mclk: %u vddc: %u vddci: %u pcie gen: %u\n",
					j, ps->performance_levels[j].sclk,
					ps->performance_levels[j].mclk,
					ps->performance_levels[j].vddc,
					ps->performance_levels[j].vddci,
					ps->performance_levels[j].pcie_gen + 1);
		}
		state = (const struct pp_power_state *)((unsigned long)state +
						       hwmgr->ps_size);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(si_power_states);

static int si_cac_override_show(struct seq_file *m, void *unused)
{
	struct pp_hwmgr *hwmgr = m->private;
	struct si_hwmgr *data = hwmgr->backend;

	if (!data)
		return -EINVAL;

	seq_printf(m, "cac_enabled: %u\n", data->cac_enabled ? 1 : 0);
	seq_printf(m, "enable_cac: %u\n", data->enable_cac ? 1 : 0);
	seq_printf(m, "cac_configuration_required: %u\n", data->cac_configuration_required ? 1 : 0);
	seq_printf(m, "support_cac_long_term_average: %u\n", data->support_cac_long_term_average ? 1 : 0);
	seq_printf(m, "enable_dte: %u\n", data->enable_dte ? 1 : 0);
	seq_printf(m, "enable_sq_ramping: %u\n", data->enable_sq_ramping ? 1 : 0);
	return 0;
}

static ssize_t si_cac_override_write(struct file *file, const char __user *user_buf,
				     size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct pp_hwmgr *hwmgr = m->private;
	struct si_hwmgr *data = hwmgr->backend;
	char buf[32];
	int val, ret;

	if (!data)
		return -EINVAL;
	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, user_buf, count))
		return -EFAULT;
	buf[count] = '\0';
	if (kstrtoint(strstrip(buf), 0, &val))
		return -EINVAL;

	si_smc_lock(hwmgr);
	/* Live CAC override sequence (amdkmdag FUN_1419ade74):
	 * Halt CAC, reprogram registers, and re-enable CAC.
	 */
	si_enable_smc_cac(hwmgr, NULL, false);
	if (val) {
		data->enable_cac = true;
		data->cac_configuration_required = true;
		ret = si_initialize_hardware_cac_manager(hwmgr);
		if (!ret)
			si_enable_smc_cac(hwmgr, NULL, true);
	} else {
		data->enable_cac = false;
	}
	si_smc_unlock(hwmgr);

	return count;
}

static int si_cac_override_open(struct inode *inode, struct file *file)
{
	return single_open(file, si_cac_override_show, inode->i_private);
}

static const struct file_operations si_cac_override_fops = {
	.owner = THIS_MODULE,
	.open = si_cac_override_open,
	.read = seq_read,
	.write = si_cac_override_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void si_smc_debugfs_create(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct dentry *dir;

	if (data->smc_debugfs_dir)
		return;
	dir = debugfs_create_dir("amdgpu_si", NULL);
	data->smc_debugfs_dir = dir;
	debugfs_create_file("smc_tables", 0444, dir, hwmgr,
			    &si_smc_tables_fops);
	debugfs_create_file("live_state", 0444, dir, hwmgr,
			    &si_live_state_fops);
	debugfs_create_file("sram_scan", 0444, dir, hwmgr,
			    &si_sram_scan_fops);
	debugfs_create_file("cg_regs", 0444, dir, hwmgr,
			    &si_cg_regs_fops);
	debugfs_create_file("power_states", 0444, dir, hwmgr,
			    &si_power_states_fops);
	debugfs_create_file("cac_override", 0644, dir, hwmgr,
			    &si_cac_override_fops);
}

static void si_smc_debugfs_remove(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (!data)
		return;
	debugfs_remove_recursive(data->smc_debugfs_dir);
	data->smc_debugfs_dir = NULL;
}

/* Brings the SMC up and fills every table it resumes on, so it is one
 * transaction against the mailbox and SRAM like the state switch is.
 */
static int si_enable_dpm_tasks_locked(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *boot_state;
	int ret;

	if (!hwmgr->boot_ps)
		return -EINVAL;
	boot_state = cast_const_phw_si_power_state(&hwmgr->boot_ps->hardware);
	if (!boot_state)
		return -EINVAL;

	if (!data->recovery_reupload && si_smc_is_running(hwmgr))
		return -EINVAL;
	if (data->voltage_control || data->voltage_control_svi2)
		si_enable_voltage_control(hwmgr, true);
	if (data->mvdd_control)
		data->mvdd_split_frequency = 30000; /* legacy si_get_mvdd_configuration */
	if (data->voltage_control || data->voltage_control_svi2) {
		ret = si_construct_voltage_tables(hwmgr);
		if (ret) {
			pr_err("si_construct_voltage_tables failed\n");
			return ret;
		}
	}
	if (data->dynamic_ac_timing) {
		ret = smum_initialize_mc_reg_table(hwmgr);
		if (ret)
			data->dynamic_ac_timing = false;
	}
	if (data->dynamic_ss)
		si_enable_spread_spectrum(hwmgr, true);
	if (data->thermal_protection)
		si_enable_thermal_protection(hwmgr, true);
	si_setup_bsp(hwmgr);
	si_program_git(hwmgr);
	si_program_tp(hwmgr);
	si_program_tpp(hwmgr);
	si_program_sstp(hwmgr);
	si_enable_display_gap(hwmgr);
	si_program_vc(hwmgr);
	ret = si_smc_upload_firmware(hwmgr);
	if (ret) {
		pr_err("si_smc_upload_firmware failed\n");
		return ret;
	}
	ret = smum_process_firmware_header(hwmgr);
	if (ret) {
		pr_err("si_process_firmware_header failed\n");
		return ret;
	}
	ret = si_smc_initial_switch_from_arb_f0_to_f1(hwmgr);
	if (ret) {
		pr_err("si_initial_switch_from_arb_f0_to_f1 failed\n");
		return ret;
	}
	ret = smum_init_smc_table(hwmgr);
	if (ret) {
		pr_err("si_init_smc_table failed\n");
		return ret;
	}
	ret = si_smc_init_spll_table(hwmgr);
	if (ret) {
		pr_err("si_init_smc_spll_table failed\n");
		return ret;
	}
	ret = si_smc_init_arb_table_index(hwmgr);
	if (ret) {
		pr_err("si_init_arb_table_index failed\n");
		return ret;
	}
	if (data->dynamic_ac_timing) {
		ret = si_smc_populate_mc_reg_table(hwmgr, boot_state);
		if (ret) {
			pr_err("si_populate_mc_reg_table failed\n");
			return ret;
		}
	}
	ret = si_smc_initialize_smc_cac_tables(hwmgr);
	if (ret) {
		pr_err("si_initialize_smc_cac_tables failed\n");
		return ret;
	}
	ret = si_initialize_hardware_cac_manager(hwmgr);
	if (ret) {
		pr_err("si_initialize_hardware_cac_manager failed\n");
		return ret;
	}
	ret = si_smc_initialize_smc_dte_tables(hwmgr);
	if (ret) {
		pr_err("si_initialize_smc_dte_tables failed\n");
		return ret;
	}
	ret = si_smc_populate_smc_tdp_limits(hwmgr);
	if (ret) {
		pr_err("si_populate_smc_tdp_limits failed\n");
		return ret;
	}
	ret = si_smc_populate_smc_tdp_limits_2(hwmgr);
	if (ret) {
		pr_err("si_populate_smc_tdp_limits_2 failed\n");
		return ret;
	}
	si_smc_program_response_times(hwmgr);
	si_program_ds_registers(hwmgr);
	si_smc_dpm_start(hwmgr);
	data->dpm_active = true;
	ret = si_notify_smc_display_change(hwmgr, false);
	if (ret) {
		data->dpm_active = false;
		pr_err("si_notify_smc_display_change failed\n");
		return ret;
	}
	si_enable_sclk_control(hwmgr, true);
	si_start_dpm(hwmgr);

	si_enable_auto_throttle_source(hwmgr, SI_DPM_AUTO_THROTTLE_SRC_THERMAL, true);

	/* legacy si_thermal_start_thermal_controller() runs from
	 * phm_start_thermal_controller() right after this returns;
	 * legacy ni_update_current_ps(boot_ps) is hwmgr->current_ps,
	 * already the boot state from psm_init_power_state_table().
	 */

	si_smc_debugfs_create(hwmgr);

	dev_info(((struct amdgpu_device *)hwmgr->adev)->dev,
		 "powerplay: SI DPM enabled (%u states, %s)\n", hwmgr->num_ps,
		 data->enable_power_containment ? "power containment on" : "power containment off");

	return 0;
}

static int si_enable_dpm_tasks(struct pp_hwmgr *hwmgr)
{
	int ret;

	si_smc_lock(hwmgr);
	ret = si_enable_dpm_tasks_locked(hwmgr);
	si_smc_unlock(hwmgr);

	return ret;
}

/* thermal controller stop, shared by disable and the hwmgr hook */
static int si_thermal_stop_thermal_controller(struct pp_hwmgr *hwmgr);

static int si_disable_dpm_tasks_locked(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *boot_state;

	data->dpm_active = false;
	si_busy_stop(hwmgr);

	if (!hwmgr->boot_ps)
		return -EINVAL;
	boot_state = cast_const_phw_si_power_state(&hwmgr->boot_ps->hardware);
	if (!boot_state)
		return -EINVAL;
	if (!si_smc_is_running(hwmgr))
		return 0;
	si_thermal_stop_thermal_controller(hwmgr);
	si_disable_ulv(hwmgr);
	si_clear_vc(hwmgr);
	if (data->thermal_protection)
		si_enable_thermal_protection(hwmgr, false);
	si_enable_power_containment(hwmgr, boot_state, false);
	si_enable_smc_cac(hwmgr, boot_state, false);
	si_enable_spread_spectrum(hwmgr, false);
	si_enable_auto_throttle_source(hwmgr, SI_DPM_AUTO_THROTTLE_SRC_THERMAL, false);
	si_stop_dpm(hwmgr);
	si_reset_to_default(hwmgr);
	smum_stop_smc(hwmgr);
	si_smc_force_switch_to_arb_f0(hwmgr);

	/* legacy ni_update_current_ps(boot_ps): the framework switches
	 * back to the boot state (psm_set_boot_states) before calling us.
	 */
	memcpy(hwmgr->current_ps, hwmgr->boot_ps, hwmgr->ps_size);

	return 0;
}

static int si_disable_dpm_tasks(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	int ret;

	/* The thermal state belongs to the running DPM: drop it, so that
	 * the next enable starts from the user state again. The work is
	 * cancelled before the SMC lock is taken, it needs the lock itself
	 * for the state switch it triggers.
	 */
	cancel_work_sync(&data->thermal_work);
	data->thermal_active = false;

	si_smc_lock(hwmgr);
	ret = si_disable_dpm_tasks_locked(hwmgr);
	si_smc_unlock(hwmgr);

	return ret;
}

/* ---- power state switch (legacy si_dpm_set_power_state) ---- */

/* The restrict() below leaves the SMC confined to level 0, so this has to
 * put its window back: the state-switch caller gets a second chance from
 * the framework's following force, but a standalone call (power1_cap
 * writes via si_set_power_limit) has no such follower, and a sysfs
 * re-force of the current level cannot restore it either because the
 * amdgpu wrapper early-returns when current == requested. The dedup cache
 * makes the redundant re-send free when a force does follow.
 *
 * @levels is the size of the state table the SMC now holds: the new
 * state's count when this runs as the tail of a state switch, 0 to ask
 * hwmgr->current_ps when it runs on its own.
 */
static int si_power_control_set_level_locked(struct pp_hwmgr *hwmgr,
					     uint32_t levels)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *ps = NULL;
	int ret;

	/* Power containment has the SMC throttle against the TDPLimit we are
	 * about to rewrite while it is still running the old one, and it keeps
	 * running across the halt below. Drop it for the duration so the SRAM
	 * limits we upload are the ones in force when the SMC comes back.
	 */
	if (hwmgr->current_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);

	ret = si_restrict_performance_levels_before_switch(hwmgr);
	if (ret)
		return ret;
	if (ps) {
		ret = si_enable_power_containment(hwmgr, ps, false);
		if (ret)
			return ret;
	}
	ret = si_smc_halt(hwmgr);
	if (ret) {
		pr_err("si_halt_smc failed\n");
		goto resume_and_fail;
	}
	/* the halted SMC is going to come back on the tables we load below,
	 * not on the level window it was using
	 */
	si_forget_dpm_levels(hwmgr);
	ret = si_smc_populate_smc_tdp_limits(hwmgr);
	if (ret)
		goto resume_and_fail;
	ret = si_smc_populate_smc_tdp_limits_2(hwmgr);
	if (ret)
		goto resume_and_fail;
	ret = si_smc_resume(hwmgr);
	if (ret)
		return ret;
	ret = si_set_sw_state(hwmgr);
	if (ret)
		return ret;
	if (hwmgr->dpm_level == AMD_DPM_FORCED_LEVEL_MANUAL)
		ret = si_apply_level_mask(hwmgr, data->manual_level_mask,
					  levels);
	else
		ret = si_apply_level_mask(hwmgr, 0, levels);
	if (ret)
		return ret;

	if (ps)
		ret = si_enable_power_containment(hwmgr, ps, true);

	return ret;

resume_and_fail:
	si_smc_resume_after_failure(hwmgr);
	return ret;
}

/* Standalone entry (power1_cap). Runs the same halt/upload/resume
 * transaction as the state switch, so it takes the lock the same way.
 */
static int si_power_control_set_level(struct pp_hwmgr *hwmgr)
{
	int ret;

	si_smc_lock(hwmgr);
	ret = si_power_control_set_level_locked(hwmgr, 0);
	si_smc_unlock(hwmgr);

	return ret;
}

/* Display parameters last programmed into the SMC by
 * si_smc_upload_smc_data(); compared by
 * si_check_smc_update_required_for_display_configuration().
 */
static void si_snapshot_display_config(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct amd_pp_display_configuration *cfg = hwmgr->display_config;

	data->display_num_display = cfg->num_display;
	data->display_crtc_index = cfg->crtc_index;
	data->display_line_time_in_us = cfg->line_time_in_us;
}

#ifndef mmMC_PMG_AUTO_CFG
#define mmMC_PMG_AUTO_CFG		0xa35
#endif

#ifndef mmGMCON_MISC
#define mmGMCON_MISC			0xd43
#endif

static void si_disable_mc_stutter_for_switch(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t val;

	data->mc_stutter_saved_mask = 0;
	if (adev->asic_type != CHIP_VERDE &&
	    adev->asic_type != CHIP_OLAND &&
	    adev->asic_type != CHIP_HAINAN)
		return;

	val = RREG32(mmMC_PMG_AUTO_CFG);
	if (val & 0x200) {
		data->mc_stutter_saved_mask = 1;
		if (adev->rev_id > 0x27 || adev->asic_type == CHIP_OLAND || adev->asic_type == CHIP_HAINAN) {
			val = RREG32(mmGMCON_MISC);
			WREG32(mmGMCON_MISC, val | 0x800000);
		}
		val = RREG32(mmMC_PMG_AUTO_CFG);
		WREG32(mmMC_PMG_AUTO_CFG, val & ~0x200U);
	}
}

static void si_restore_mc_stutter_after_switch(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t val;

	if (data->mc_stutter_saved_mask == 0)
		return;

	val = RREG32(mmMC_PMG_AUTO_CFG);
	WREG32(mmMC_PMG_AUTO_CFG, val | 0x200);

	if (adev->rev_id > 0x27 || adev->asic_type == CHIP_OLAND || adev->asic_type == CHIP_HAINAN) {
		val = RREG32(mmGMCON_MISC);
		WREG32(mmGMCON_MISC, val & ~0x800000U);
	}
	data->mc_stutter_saved_mask = 0;
}

static int si_set_power_state_tasks_locked(struct pp_hwmgr *hwmgr,
					   const void *input)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	const struct phm_set_power_state_input *states =
		(const struct phm_set_power_state_input *)input;
	const struct si_power_state *new_state =
		cast_const_phw_si_power_state(states->pnew_state);
	const struct si_power_state *old_state =
		cast_const_phw_si_power_state(states->pcurrent_state);
	int ret;

	if (!adev->pm.dpm_enabled || !data || !data->dpm_active ||
	    !si_smc_is_running(hwmgr))
		return 0;

	if (!new_state || !old_state)
		return -EINVAL;
	if (new_state->performance_level_count == 0 ||
	    old_state->performance_level_count == 0)
		return -EINVAL;

	pr_debug("si state switch: top sclk %u->%u mclk %u->%u, %u->%u levels\n",
		 old_state->performance_levels[old_state->performance_level_count - 1].sclk / 100,
		 new_state->performance_levels[new_state->performance_level_count - 1].sclk / 100,
		 old_state->performance_levels[old_state->performance_level_count - 1].mclk / 100,
		 new_state->performance_levels[new_state->performance_level_count - 1].mclk / 100,
		 old_state->performance_level_count, new_state->performance_level_count);

	/* legacy amdgpu_dpm_change_power_state_locked(): in the debug mode
	 * the states around the switch are dumped.
	 */
	if (amdgpu_dpm == 1) {
		drm_dbg(adev_to_drm(adev), "switching from power state\n");
		si_print_power_state(hwmgr, si_pp_state_of(states->pcurrent_state));
		drm_dbg(adev_to_drm(adev), "switching to power state\n");
		si_print_power_state(hwmgr, si_pp_state_of(states->pnew_state));
	}

	si_disable_mc_stutter_for_switch(hwmgr);

	/* Snapshot before anything can fail. The snapshot answers "has the
	 * SMC already been handed this display configuration", and the
	 * switch below bails out on its very first message, so taking it
	 * after the uploads left it permanently stale: every later PM event
	 * read "update required", re-entered this function, and stalled a
	 * further two message timeouts each time.
	 */
	si_snapshot_display_config(hwmgr);

	ret = si_disable_ulv(hwmgr);
	if (ret) {
		pr_err("si_disable_ulv failed\n");
		return ret;
	}
	ret = si_restrict_performance_levels_before_switch(hwmgr);
	if (ret) {
		pr_err("si_restrict_performance_levels_before_switch failed\n");
		return ret;
	}
	if (data->pcie_performance_request)
		si_request_link_speed_change_before_state_change(hwmgr, new_state, old_state);
	si_set_uvd_clock_before_set_eng_clock(hwmgr, new_state, old_state);
	ret = si_enable_power_containment(hwmgr, new_state, false);
	if (ret) {
		pr_err("si_enable_power_containment failed\n");
		return ret;
	}
	ret = si_enable_smc_cac(hwmgr, new_state, false);
	if (ret) {
		pr_err("si_enable_smc_cac failed\n");
		return ret;
	}
	ret = si_smc_halt(hwmgr);
	if (ret) {
		pr_err("si_halt_smc failed\n");
		goto resume_and_fail;
	}
	si_forget_dpm_levels(hwmgr);
	/* Past this point the firmware is down: every exit has to bring it
	 * back, or the SMC stays deaf to every later message for good.
	 */
	ret = si_smc_upload_sw_state(hwmgr, new_state);
	if (ret) {
		pr_err("si_upload_sw_state failed\n");
		goto resume_and_fail;
	}
	ret = si_smc_upload_smc_data(hwmgr);
	if (ret) {
		pr_err("si_upload_smc_data failed\n");
		goto resume_and_fail;
	}
	ret = si_smc_upload_ulv_state(hwmgr);
	if (ret) {
		pr_err("si_upload_ulv_state failed\n");
		goto resume_and_fail;
	}
	if (data->dynamic_ac_timing) {
		ret = si_smc_upload_mc_reg_table(hwmgr, new_state);
		if (ret) {
			pr_err("si_upload_mc_reg_table failed\n");
			goto resume_and_fail;
		}
	}
	ret = si_smc_program_memory_timing_parameters(hwmgr, new_state);
	if (ret) {
		pr_err("si_program_memory_timing_parameters failed\n");
		goto resume_and_fail;
	}
	si_set_pcie_lane_width_in_smc(hwmgr);
	ret = si_smc_populate_smc_tdp_limits(hwmgr);
	if (ret) {
		pr_err("si_populate_smc_tdp_limits failed\n");
		goto resume_and_fail;
	}
	ret = si_smc_populate_smc_tdp_limits_2(hwmgr);
	if (ret) {
		pr_err("si_populate_smc_tdp_limits_2 failed\n");
		goto resume_and_fail;
	}

	ret = si_smc_resume(hwmgr);
	if (ret) {
		pr_err("si_resume_smc failed\n");
		return ret;
	}
	ret = si_set_sw_state(hwmgr);
	if (ret) {
		pr_err("si_set_sw_state failed\n");
		return ret;
	}
	si_set_uvd_clock_after_set_eng_clock(hwmgr, new_state, old_state);
	si_set_vce_clock(hwmgr, new_state, old_state);
	if (data->pcie_performance_request)
		si_notify_link_speed_change_after_state_change(hwmgr, new_state, old_state);
	ret = si_set_power_state_conditionally_enable_ulv(hwmgr, new_state);
	if (ret) {
		pr_err("si_set_power_state_conditionally_enable_ulv failed\n");
		return ret;
	}
	ret = si_enable_smc_cac(hwmgr, new_state, true);
	if (ret) {
		pr_err("si_enable_smc_cac failed\n");
		return ret;
	}
	ret = si_enable_power_containment(hwmgr, new_state, true);
	if (ret) {
		pr_err("si_enable_power_containment failed\n");
		return ret;
	}

	ret = si_apply_level_mask(hwmgr,
				  (hwmgr->dpm_level == AMD_DPM_FORCED_LEVEL_MANUAL) ?
				  data->manual_level_mask : 0,
				  new_state->performance_level_count);
	if (ret) {
		pr_err("si_apply_level_mask failed\n");
		si_restore_mc_stutter_after_switch(hwmgr);
		return ret;
	}

	si_restore_mc_stutter_after_switch(hwmgr);
	return 0;

resume_and_fail:
	si_smc_resume_after_failure(hwmgr);
	si_restore_mc_stutter_after_switch(hwmgr);
	return ret;
}

/* power_state_set entry point. The whole switch is one SMC transaction:
 * messages, the level window, the halt and the SRAM uploads have to be
 * seen by the firmware in order, or it resumes on a half-written state
 * table and stops answering. The lock is reentrant, so the nested calls
 * (si_power_control_set_level and friends) can take it again.
 */
static int si_set_power_state_tasks(struct pp_hwmgr *hwmgr, const void *input)
{
	int ret;

	si_smc_lock(hwmgr);
	ret = si_set_power_state_tasks_locked(hwmgr, input);
	si_smc_unlock(hwmgr);

	return ret;
}

static int si_check_states_equal(struct pp_hwmgr *hwmgr,
				 const struct pp_hw_power_state *pstate1,
				 const struct pp_hw_power_state *pstate2,
				 bool *equal)
{
	const struct si_power_state *ps1 = cast_const_phw_si_power_state(pstate1);
	const struct si_power_state *ps2 = cast_const_phw_si_power_state(pstate2);
	int i;

	if (ps1 == NULL || ps2 == NULL || equal == NULL)
		return -EINVAL;

	if (ps1->performance_level_count != ps2->performance_level_count) {
		*equal = false;
		return 0;
	}

	for (i = 0; i < ps1->performance_level_count; i++) {
		const struct si_performance_level *l1 = &ps1->performance_levels[i];
		const struct si_performance_level *l2 = &ps2->performance_levels[i];

		if (!((l1->mclk == l2->mclk) &&
		      (l1->sclk == l2->sclk) &&
		      (l1->pcie_gen == l2->pcie_gen) &&
		      (l1->vddc == l2->vddc) &&
		      (l1->vddci == l2->vddci))) {
			*equal = false;
			return 0;
		}
	}

	/* If all performance levels are the same try to use the UVD clocks to break the tie.*/
	*equal = ((ps1->vclk == ps2->vclk) && (ps1->dclk == ps2->dclk));
	*equal &= ((ps1->evclk == ps2->evclk) && (ps1->ecclk == ps2->ecclk));

	return 0;
}

/* si_upload_smc_data() programs the crtc index / MCLK change window
 * into the SMC as part of the state switch, so a display change needs
 * a switch even when the adjusted state comes out identical.
 */
static bool si_check_smc_update_required_for_display_configuration(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct amd_pp_display_configuration *cfg = hwmgr->display_config;

	return data->display_num_display != cfg->num_display ||
	       data->display_crtc_index != cfg->crtc_index ||
	       data->display_line_time_in_us != cfg->line_time_in_us;
}

/* ---- thermal / fan (legacy si_thermal_* / si_fan_ctrl_*) ---- */

static int si_thermal_enable_alert(struct pp_hwmgr *hwmgr, bool enable)
{
	uint32_t thermal_int = si_rreg(hwmgr, mmCG_THERMAL_INT);

	if (enable) {
		thermal_int &= ~(CG_THERMAL_INT__THERM_INT_MASK_HIGH_MASK |
				 CG_THERMAL_INT__THERM_INT_MASK_LOW_MASK);
		si_wreg(hwmgr, mmCG_THERMAL_INT, thermal_int);
		if (si_send_msg(hwmgr, PPSMC_MSG_EnableThermalInterrupt)) {
			pr_debug("Could not enable thermal interrupts.\n");
			return -EINVAL;
		}
	} else {
		thermal_int |= CG_THERMAL_INT__THERM_INT_MASK_HIGH_MASK |
			       CG_THERMAL_INT__THERM_INT_MASK_LOW_MASK;
		si_wreg(hwmgr, mmCG_THERMAL_INT, thermal_int);
	}

	return 0;
}

static int si_thermal_set_temperature_range(struct pp_hwmgr *hwmgr,
					    int min_temp, int max_temp)
{
	int low_temp = 0 * 1000;
	int high_temp = 255 * 1000;

	if (low_temp < min_temp)
		low_temp = min_temp;
	if (high_temp > max_temp)
		high_temp = max_temp;
	if (high_temp < low_temp) {
		pr_err("invalid thermal range: %d - %d\n", low_temp, high_temp);
		return -EINVAL;
	}

	si_wreg_p(hwmgr, mmCG_THERMAL_INT,
		  (high_temp / 1000) << CG_THERMAL_INT__DIG_THERM_INTH__SHIFT,
		  ~CG_THERMAL_INT__DIG_THERM_INTH_MASK);
	si_wreg_p(hwmgr, mmCG_THERMAL_INT,
		  (low_temp / 1000) << CG_THERMAL_INT__DIG_THERM_INTL__SHIFT,
		  ~CG_THERMAL_INT__DIG_THERM_INTL_MASK);
	si_wreg_p(hwmgr, mmCG_THERMAL_CTRL,
		  (high_temp / 1000) << CG_THERMAL_CTRL__DIG_THERM_DPM__SHIFT,
		  ~CG_THERMAL_CTRL__DIG_THERM_DPM_MASK);

	return 0;
}

static void si_fan_ctrl_set_static_mode(struct pp_hwmgr *hwmgr, uint32_t mode)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t tmp;

	if (data->fan_ctrl_is_in_default_mode) {
		tmp = (si_rreg(hwmgr, mmCG_FDO_CTRL2) & CG_FDO_CTRL2__FDO_PWM_MODE_MASK) >>
			CG_FDO_CTRL2__FDO_PWM_MODE__SHIFT;
		data->fan_ctrl_default_mode = tmp;
		tmp = (si_rreg(hwmgr, mmCG_FDO_CTRL2) & CG_FDO_CTRL2__TMIN_MASK) >>
			CG_FDO_CTRL2__TMIN__SHIFT;
		data->t_min = tmp;
		data->fan_ctrl_is_in_default_mode = false;
	}

	tmp = si_rreg(hwmgr, mmCG_FDO_CTRL2) & ~CG_FDO_CTRL2__TMIN_MASK;
	tmp |= 0 << CG_FDO_CTRL2__TMIN__SHIFT;
	si_wreg(hwmgr, mmCG_FDO_CTRL2, tmp);

	tmp = si_rreg(hwmgr, mmCG_FDO_CTRL2) & ~CG_FDO_CTRL2__FDO_PWM_MODE_MASK;
	tmp |= mode << CG_FDO_CTRL2__FDO_PWM_MODE__SHIFT;
	si_wreg(hwmgr, mmCG_FDO_CTRL2, tmp);
}

static int si_fan_ctrl_start_smc_fan_control(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (si_send_msg(hwmgr, PPSMC_StartFanControl))
		return -EINVAL;

	data->fan_is_controlled_by_smc = true;
	return 0;
}

static int si_fan_ctrl_stop_smc_fan_control(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (si_send_msg(hwmgr, PPSMC_StopFanControl))
		return -EINVAL;

	data->fan_is_controlled_by_smc = false;
	return 0;
}

static bool si_ucode_fan_control(struct pp_hwmgr *hwmgr)
{
	return phm_cap_enabled(hwmgr->platform_descriptor.platformCaps,
			       PHM_PlatformCaps_MicrocodeFanControl);
}

static int si_fan_ctrl_get_fan_speed_pwm(struct pp_hwmgr *hwmgr, uint32_t *speed)
{
	uint32_t duty, duty100;
	uint64_t tmp64;

	if (!speed)
		return -EINVAL;

	if (hwmgr->thermal_controller.fanInfo.bNoFan)
		return -ENOENT;

	duty100 = (si_rreg(hwmgr, mmCG_FDO_CTRL1) & CG_FDO_CTRL1__FMAX_DUTY100_MASK) >>
		CG_FDO_CTRL1__FMAX_DUTY100__SHIFT;
	duty = (si_rreg(hwmgr, mmCG_THERMAL_STATUS) & CG_THERMAL_STATUS__FDO_PWM_DUTY_MASK) >>
		CG_THERMAL_STATUS__FDO_PWM_DUTY__SHIFT;

	if (duty100 == 0)
		return -EINVAL;

	tmp64 = (uint64_t)duty * 255;
	do_div(tmp64, duty100);
	*speed = min_t(uint32_t, tmp64, 255);

	return 0;
}

static int si_fan_ctrl_set_fan_speed_pwm(struct pp_hwmgr *hwmgr, uint32_t speed)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t tmp;
	uint32_t duty, duty100;
	uint64_t tmp64;

	if (hwmgr->thermal_controller.fanInfo.bNoFan)
		return -ENOENT;

	if (data->fan_is_controlled_by_smc)
		return -EINVAL;

	if (speed > 255)
		return -EINVAL;

	duty100 = (si_rreg(hwmgr, mmCG_FDO_CTRL1) & CG_FDO_CTRL1__FMAX_DUTY100_MASK) >>
		CG_FDO_CTRL1__FMAX_DUTY100__SHIFT;

	if (duty100 == 0)
		return -EINVAL;

	tmp64 = (uint64_t)speed * duty100;
	do_div(tmp64, 255);
	duty = (uint32_t)tmp64;

	tmp = si_rreg(hwmgr, mmCG_FDO_CTRL0) & ~CG_FDO_CTRL0__FDO_STATIC_DUTY_MASK;
	tmp |= duty << CG_FDO_CTRL0__FDO_STATIC_DUTY__SHIFT;
	si_wreg(hwmgr, mmCG_FDO_CTRL0, tmp);

	return 0;
}

static void si_fan_ctrl_set_default_mode(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t tmp;

	if (!data->fan_ctrl_is_in_default_mode) {
		tmp = si_rreg(hwmgr, mmCG_FDO_CTRL2) & ~CG_FDO_CTRL2__FDO_PWM_MODE_MASK;
		tmp |= data->fan_ctrl_default_mode << CG_FDO_CTRL2__FDO_PWM_MODE__SHIFT;
		si_wreg(hwmgr, mmCG_FDO_CTRL2, tmp);

		tmp = si_rreg(hwmgr, mmCG_FDO_CTRL2) & ~CG_FDO_CTRL2__TMIN_MASK;
		tmp |= data->t_min << CG_FDO_CTRL2__TMIN__SHIFT;
		si_wreg(hwmgr, mmCG_FDO_CTRL2, tmp);
		data->fan_ctrl_is_in_default_mode = true;
	}
}

static void si_thermal_start_smc_fan_control(struct pp_hwmgr *hwmgr)
{
	if (si_ucode_fan_control(hwmgr)) {
		si_fan_ctrl_start_smc_fan_control(hwmgr);
		si_fan_ctrl_set_static_mode(hwmgr, SI_FDO_PWM_MODE_STATIC);
	}
}

/* The hwmon pwm1_enable ABI (AMD_FAN_CTRL_NONE/MANUAL/AUTO) and the
 * CG_FDO_CTRL2.FDO_PWM_MODE encoding (SI_FDO_PWM_MODE_*) are different
 * things. Treating every non-zero mode as "manual" made
 * AMD_FAN_CTRL_AUTO stop the SMC fan control and program an invalid FDO
 * mode, freezing the fan instead of handing it back to the curve.
 */
static void si_set_fan_control_mode(struct pp_hwmgr *hwmgr, uint32_t mode)
{
	if (mode == U32_MAX)
		return;

	switch (mode) {
	case AMD_FAN_CTRL_NONE:
		/* no fan speed control: stop driving the fan */
		if (si_ucode_fan_control(hwmgr))
			si_fan_ctrl_stop_smc_fan_control(hwmgr);
		break;
	case AMD_FAN_CTRL_MANUAL:
		/* manual: the driver programs the duty, so the SMC must not */
		if (si_ucode_fan_control(hwmgr))
			si_fan_ctrl_stop_smc_fan_control(hwmgr);
		si_fan_ctrl_set_static_mode(hwmgr, SI_FDO_PWM_MODE_STATIC);
		break;
	case AMD_FAN_CTRL_AUTO:
		/* automatic: hand the fan back to the SMC, or to the VBIOS
		 * default curve when the SMC does not do fan control
		 */
		if (si_ucode_fan_control(hwmgr))
			si_thermal_start_smc_fan_control(hwmgr);
		else
			si_fan_ctrl_set_default_mode(hwmgr);
		break;
	}
}

static int si_fan_ctrl_reset_fan_speed_to_default(struct pp_hwmgr *hwmgr)
{
	if (hwmgr->thermal_controller.fanInfo.bNoFan)
		return 0;

	/* back to SMC fan control, or the VBIOS default PWM mode without it */
	si_set_fan_control_mode(hwmgr, AMD_FAN_CTRL_AUTO);
	return 0;
}

static uint32_t si_get_fan_control_mode(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t tmp;

	if (data->fan_is_controlled_by_smc)
		return AMD_FAN_CTRL_AUTO;

	tmp = si_rreg(hwmgr, mmCG_FDO_CTRL2) & CG_FDO_CTRL2__FDO_PWM_MODE_MASK;
	tmp >>= CG_FDO_CTRL2__FDO_PWM_MODE__SHIFT;

	switch (tmp) {
	case SI_FDO_PWM_MODE_STATIC:
	case SI_FDO_PWM_MODE_STATIC_RPM:
		return AMD_FAN_CTRL_MANUAL;
	default:
		return AMD_FAN_CTRL_AUTO;
	}
}

static int si_fan_ctrl_get_fan_speed_rpm(struct pp_hwmgr *hwmgr, uint32_t *speed)
{
	uint32_t tach_period;
	uint32_t xclk = amdgpu_asic_get_xclk((struct amdgpu_device *)hwmgr->adev);

	if (!speed)
		return -EINVAL;

	/* Tachometer readout is only validated on Oland; keep the
	 * historical -EOPNOTSUPP behavior on other SI ASICs.
	 */
	if (hwmgr->chip_id != CHIP_OLAND)
		return -EOPNOTSUPP;

	if (hwmgr->thermal_controller.fanInfo.bNoFan)
		return -ENOENT;

	if (hwmgr->thermal_controller.fanInfo.ucTachometerPulsesPerRevolution == 0)
		return -ENOENT;

	tach_period = (si_rreg(hwmgr, mmCG_TACH_STATUS) & CG_TACH_STATUS__TACH_PERIOD_MASK) >>
		CG_TACH_STATUS__TACH_PERIOD__SHIFT;
	if (tach_period == 0)
		return -ENOENT;

	*speed = (uint32_t)div64_u64(60ULL * xclk * 10000ULL, tach_period);

	return 0;
}

static int si_fan_ctrl_set_fan_speed_rpm(struct pp_hwmgr *hwmgr, uint32_t speed)
{
	uint32_t tach_period, tmp;
	uint32_t xclk = amdgpu_asic_get_xclk((struct amdgpu_device *)hwmgr->adev);

	if (hwmgr->chip_id != CHIP_OLAND)
		return -EOPNOTSUPP;

	if (hwmgr->thermal_controller.fanInfo.bNoFan)
		return -ENOENT;

	if (hwmgr->thermal_controller.fanInfo.ucTachometerPulsesPerRevolution == 0)
		return -ENOENT;

	if ((speed < hwmgr->thermal_controller.fanInfo.ulMinRPM) ||
	    (speed > hwmgr->thermal_controller.fanInfo.ulMaxRPM) ||
	    speed == 0)
		return -EINVAL;

	if (si_ucode_fan_control(hwmgr))
		si_fan_ctrl_stop_smc_fan_control(hwmgr);

	tach_period = (uint32_t)div64_u64(60ULL * xclk * 10000ULL, 8ULL * speed);
	tmp = si_rreg(hwmgr, mmCG_TACH_CTRL) & ~CG_TACH_CTRL__TARGET_PERIOD_MASK;
	tmp |= tach_period << CG_TACH_CTRL__TARGET_PERIOD__SHIFT;
	si_wreg(hwmgr, mmCG_TACH_CTRL, tmp);

	si_fan_ctrl_set_static_mode(hwmgr, SI_FDO_PWM_MODE_STATIC_RPM);

	return 0;
}

static int si_fan_ctrl_get_fan_speed_info(struct pp_hwmgr *hwmgr,
					  struct phm_fan_speed_info *fan_speed_info)
{
	if (hwmgr->thermal_controller.fanInfo.bNoFan)
		return -ENOENT;

	fan_speed_info->supports_percent_read = true;
	fan_speed_info->supports_percent_write = true;
	fan_speed_info->min_percent = 0;
	fan_speed_info->max_percent = 100;

	if (hwmgr->chip_id == CHIP_OLAND &&
	    hwmgr->thermal_controller.fanInfo.ucTachometerPulsesPerRevolution) {
		fan_speed_info->supports_rpm_read = true;
		fan_speed_info->supports_rpm_write = true;
		fan_speed_info->min_rpm = hwmgr->thermal_controller.fanInfo.ulMinRPM;
		fan_speed_info->max_rpm = hwmgr->thermal_controller.fanInfo.ulMaxRPM;
	} else {
		fan_speed_info->min_rpm = 0;
		fan_speed_info->max_rpm = 0;
	}

	return 0;
}

static void si_thermal_initialize(struct pp_hwmgr *hwmgr)
{
	uint32_t tmp;

	if (hwmgr->thermal_controller.fanInfo.ucTachometerPulsesPerRevolution) {
		tmp = si_rreg(hwmgr, mmCG_TACH_CTRL) & ~CG_TACH_CTRL__EDGE_PER_REV_MASK;
		tmp |= (hwmgr->thermal_controller.fanInfo.ucTachometerPulsesPerRevolution - 1) <<
			CG_TACH_CTRL__EDGE_PER_REV__SHIFT;
		si_wreg(hwmgr, mmCG_TACH_CTRL, tmp);
	}

	tmp = si_rreg(hwmgr, mmCG_FDO_CTRL2) & ~CG_FDO_CTRL2__TACH_PWM_RESP_RATE_MASK;
	tmp |= 0x28 << CG_FDO_CTRL2__TACH_PWM_RESP_RATE__SHIFT;
	si_wreg(hwmgr, mmCG_FDO_CTRL2, tmp);
}

/* legacy si_thermal_start_thermal_controller() + late_init's
 * si_set_temperature_range(), driven from phm_start_thermal_controller.
 */
static int si_start_thermal_controller(struct pp_hwmgr *hwmgr,
				       struct PP_TemperatureRange *range)
{
	int ret;

	if (range == NULL)
		return -EINVAL;

	si_thermal_initialize(hwmgr);
	ret = si_thermal_set_temperature_range(hwmgr, range->min, range->max);
	if (ret)
		return ret;
	ret = si_thermal_enable_alert(hwmgr, true);
	if (ret)
		return ret;
	if (si_ucode_fan_control(hwmgr)) {
		/* halt -> upload the fan table -> resume, same transaction
		 * shape as the state switch and the same lock
		 */
		si_smc_lock(hwmgr);
		ret = si_smc_halt(hwmgr);
		if (!ret) {
			ret = smum_thermal_setup_fan_table(hwmgr);
			if (ret)
				si_smc_resume_after_failure(hwmgr);
		}
		if (!ret)
			ret = si_smc_resume(hwmgr);
		si_smc_unlock(hwmgr);
		if (ret)
			return ret;
		si_thermal_start_smc_fan_control(hwmgr);
	}

	return 0;
}

static int si_thermal_stop_thermal_controller(struct pp_hwmgr *hwmgr)
{
	if (!hwmgr->thermal_controller.fanInfo.bNoFan) {
		si_fan_ctrl_set_default_mode(hwmgr);
		si_fan_ctrl_stop_smc_fan_control(hwmgr);
	}
	return 0;
}

static int si_thermal_disable_alert(struct pp_hwmgr *hwmgr)
{
	return si_thermal_enable_alert(hwmgr, false);
}

static int si_uninitialize_thermal_controller(struct pp_hwmgr *hwmgr)
{
	si_thermal_stop_thermal_controller(hwmgr);
	si_thermal_enable_alert(hwmgr, false);
	return 0;
}

/* ---- driver level thermal downclock (legacy si_dpm_process_interrupt()
 * -> amdgpu_dpm_thermal_work_handler())
 *
 * The legacy backend watched the CG_TSS thermal interrupt: when the die
 * crossed the high trip point (DIG_THERM_INTH, 120 C) the GPU was moved
 * into the VBIOS state classified ATOM_PPLIB_CLASSIFICATION_THERMAL, and
 * when it cooled below the low trip point (DIG_THERM_INTL, 90 C) the user
 * state was restored. The DPM level was pinned to the lowest one of that
 * state while it was in use.
 *
 * PowerPlay has no state table of its own, so the thermal state is taken
 * from the VBIOS state table (hwmgr->ps) and put in place by
 * si_apply_state_adjust_rules(), which replaces the hardware part of the
 * request state with it. That keeps the thermal state in effect across
 * the clock recomputes that follow it (every display configuration
 * change re-seeds the request state), and leaves the state alone again
 * as soon as the die is cool.
 */

static void si_thermal_work_handler(struct work_struct *work)
{
	struct si_hwmgr *data = container_of(work, struct si_hwmgr, thermal_work);
	struct pp_hwmgr *hwmgr = data->hwmgr;
	struct amdgpu_device *adev = hwmgr->adev;
	const struct amd_pm_funcs *pp_funcs = adev->powerplay.pp_funcs;
	bool thermal;
	uint32_t temp, size = sizeof(temp);
	int ret;

	mutex_lock(&adev->pm.mutex);

	if (!adev->pm.dpm_enabled) {
		mutex_unlock(&adev->pm.mutex);
		return;
	}

	/* The SMC is powered down while the GPU is suspended, there is
	 * nothing to switch then.
	 */
	if (!data->dpm_active || !si_smc_is_running(hwmgr)) {
		mutex_unlock(&adev->pm.mutex);
		return;
	}

	/* legacy amdgpu_dpm_thermal_work_handler(): the state starts out as
	 * the thermal one and only falls back to the user state when the
	 * die is below the low trip point (or when the sensor cannot be
	 * read and the interrupt says the die is cooling down again).
	 */
	ret = hwmgr->hwmgr_func->read_sensor(hwmgr,
					     AMDGPU_PP_SENSOR_GPU_TEMP,
					     &temp, &size);
	if (!ret)
		thermal = temp >= SI_TEMP_RANGE_MIN;
	else
		thermal = !data->thermal_high_to_low;

	if (thermal == data->thermal_active) {
		mutex_unlock(&adev->pm.mutex);
		return;
	}

	data->thermal_active = thermal;

	dev_info(adev->dev, "si: %s the thermal state\n",
		 thermal ? "entering" : "leaving");

	/* Re-apply the states with the new thermal state in place. */
	if (pp_funcs->pm_compute_clocks)
		pp_funcs->pm_compute_clocks(adev->powerplay.pp_handle);

	mutex_unlock(&adev->pm.mutex);
}

/* legacy si_dpm_set_interrupt_state(): mask the CG_TSS thermal
 * interrupts while the source is disabled.
 */
static int si_irq_set(struct amdgpu_device *adev,
		      struct amdgpu_irq_src *source,
		      unsigned int type,
		      enum amdgpu_interrupt_state state)
{
	struct pp_hwmgr *hwmgr = adev->powerplay.pp_handle;
	uint32_t thermal_int;

	switch (type) {
	case AMDGPU_THERMAL_IRQ_LOW_TO_HIGH:
		thermal_int = si_rreg(hwmgr, mmCG_THERMAL_INT);
		if (state == AMDGPU_IRQ_STATE_DISABLE)
			thermal_int |= CG_THERMAL_INT__THERM_INT_MASK_HIGH_MASK;
		else
			thermal_int &= ~CG_THERMAL_INT__THERM_INT_MASK_HIGH_MASK;
		si_wreg(hwmgr, mmCG_THERMAL_INT, thermal_int);
		break;
	case AMDGPU_THERMAL_IRQ_HIGH_TO_LOW:
		thermal_int = si_rreg(hwmgr, mmCG_THERMAL_INT);
		if (state == AMDGPU_IRQ_STATE_DISABLE)
			thermal_int |= CG_THERMAL_INT__THERM_INT_MASK_LOW_MASK;
		else
			thermal_int &= ~CG_THERMAL_INT__THERM_INT_MASK_LOW_MASK;
		si_wreg(hwmgr, mmCG_THERMAL_INT, thermal_int);
		break;
	default:
		break;
	}

	return 0;
}

#ifndef VISLANDS30_IV_SRCID_CG_TSS_THERMAL_CTF
#define VISLANDS30_IV_SRCID_CG_TSS_THERMAL_CTF 232
#endif

/* legacy si_dpm_process_interrupt(): the CG_TSS thermal interrupts drive
 * the driver level thermal state.
 *
 * phm_irq_process() cannot be used here: it reports the high->low
 * interrupt as an emergency, but with the legacy trip points in place
 * that interrupt is the normal "the die cooled down again" event, and it
 * would fire at every DPM enable while the GPU sits below 90 C. The
 * software CTF backstop of phm_irq_process() is kept here.
 */
static int si_irq_process(struct amdgpu_device *adev,
			  struct amdgpu_irq_src *source,
			  struct amdgpu_iv_entry *entry)
{
	struct pp_hwmgr *hwmgr = adev->powerplay.pp_handle;
	struct si_hwmgr *data = hwmgr->backend;

	if (!entry || !data)
		return -EINVAL;

	switch (entry->src_id) {
	case VISLANDS30_IV_SRCID_CG_TSS_THERMAL_LOW_TO_HIGH:
		data->thermal_high_to_low = false;
		/* Keep the software CTF as the last resort, but give the
		 * thermal state below time to cool the die down first: the
		 * CTF handler re-reads the temperature and only powers the
		 * machine off when the die is still at the emergency level
		 * after the delay. The generic 50 ms of
		 * AMDGPU_SWCTF_EXTRA_DELAY is shorter than the thermal
		 * response of the die, it would power the machine off right
		 * after the downclock was applied.
		 */
		schedule_delayed_work(&hwmgr->swctf_delayed_work,
				      msecs_to_jiffies(SI_SWCTF_DELAY));
		schedule_work(&data->thermal_work);
		break;
	case VISLANDS30_IV_SRCID_CG_TSS_THERMAL_HIGH_TO_LOW:
		data->thermal_high_to_low = true;
		schedule_work(&data->thermal_work);
		break;
	case VISLANDS30_IV_SRCID_CG_TSS_THERMAL_CTF:
	case VISLANDS30_IV_SRCID_GPIO_19:
		dev_emerg(adev->dev, "ERROR: GPU Critical Temperature Fault (CTF) detected (src_id=%u)!\n",
			  entry->src_id);
		/* Immediate emergency CTF work: re-read temperature and orderly_poweroff */
		schedule_delayed_work(&hwmgr->swctf_delayed_work, 0);
		break;
	default:
		break;
	}

	return 0;
}

static int si_set_max_fan_pwm_output(struct pp_hwmgr *hwmgr,
				     uint16_t us_max_fan_pwm)
{
	return si_fan_ctrl_set_fan_speed_pwm(hwmgr,
					     min_t(uint32_t, us_max_fan_pwm, 255));
}

static int si_set_max_fan_rpm_output(struct pp_hwmgr *hwmgr,
				     uint16_t us_max_fan_rpm)
{
	hwmgr->thermal_controller.fanInfo.ulMaxRPM = us_max_fan_rpm;
	return si_fan_ctrl_set_fan_speed_rpm(hwmgr, us_max_fan_rpm);
}

static int si_get_thermal_temperature_range(struct pp_hwmgr *hwmgr,
					    struct PP_TemperatureRange *thermal_data)
{
	/* Legacy R600_TEMP_RANGE_MIN (90 C) was the low trip point of the
	 * legacy thermal work item: the GPU drops back to the user state
	 * once the die cooled below it. The same trip point is programmed
	 * here, si_irq_process() handles the interrupt that goes with it
	 * (the legacy phm_irq_process() reported it as an emergency, which
	 * it is not: it is the normal "the die is cool again" event).
	 *
	 * SI has a single CTF_TEMP sensor; report its trips under the
	 * hotspot/mem names too so temp2/3 hwmon wires to the real
	 * thresholds instead of unwired/stub values.
	 */
	thermal_data->min = SI_TEMP_RANGE_MIN;
	thermal_data->max = SI_TEMP_RANGE_MAX;
	thermal_data->edge_emergency_max = SI_TEMP_RANGE_MAX;
	thermal_data->hotspot_min = 0;
	thermal_data->hotspot_crit_max = SI_TEMP_RANGE_MAX;
	thermal_data->hotspot_emergency_max = SI_TEMP_RANGE_MAX;
	thermal_data->mem_min = 0;
	thermal_data->mem_crit_max = SI_TEMP_RANGE_MAX;
	thermal_data->mem_emergency_max = SI_TEMP_RANGE_MAX;
	thermal_data->sw_ctf_threshold = SI_TEMP_RANGE_MAX;
	return 0;
}

/* ---- sensors / sysfs ---- */

static int si_dpm_get_temp(struct pp_hwmgr *hwmgr)
{
	uint32_t temp;
	int actual_temp = 0;

	temp = (si_rreg(hwmgr, mmCG_MULT_THERMAL_STATUS) & CG_MULT_THERMAL_STATUS__CTF_TEMP_MASK) >>
		CG_MULT_THERMAL_STATUS__CTF_TEMP__SHIFT;

	if (temp & 0x200)
		actual_temp = 255;
	else
		actual_temp = temp & 0x1ff;

	actual_temp = (actual_temp * 1000);

	/* CTF_TEMP counts whole degrees Celsius (bit 9 set means the
	 * reading is out of range, the 255 sentinel is the top of the
	 * 9 bit range). The same scale is used by the thermal trip
	 * registers programmed below (DIG_THERM_INTH/INTL/DPM are in
	 * degrees) and by the fan curve anchors, so the value must not
	 * be rescaled.
	 */
	return actual_temp;
}

static uint32_t si_get_current_profile_index(struct pp_hwmgr *hwmgr)
{
	return (si_rreg(hwmgr, mmTARGET_AND_CURRENT_PROFILE_INDEX) &
		TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX_MASK) >>
		TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX__SHIFT;
}

/* The SCLK the SPLL is producing right now, in 10 kHz: the inverse of
 * si_smc_calculate_sclk_params(). The SMC owns these registers while
 * DPM runs, so this also shows PowerTune pulling the clock below the
 * level's nominal value, which the level table cannot.
 */
static uint32_t si_get_current_sclk(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t cntl = si_rreg(hwmgr, mmCG_SPLL_FUNC_CNTL);
	uint32_t cntl3 = si_rreg(hwmgr, mmCG_SPLL_FUNC_CNTL_3);
	uint32_t ref_div = ((cntl & CG_SPLL_FUNC_CNTL__SPLL_REF_DIV_MASK) >>
			    CG_SPLL_FUNC_CNTL__SPLL_REF_DIV__SHIFT) + 1;
	uint32_t post_div = (cntl & CG_SPLL_FUNC_CNTL__SPLL_PDIV_A_MASK) >>
			    CG_SPLL_FUNC_CNTL__SPLL_PDIV_A__SHIFT;
	uint32_t fbdiv = (cntl3 & CG_SPLL_FUNC_CNTL_3__SPLL_FB_DIV_MASK) >>
			 CG_SPLL_FUNC_CNTL_3__SPLL_FB_DIV__SHIFT;
	uint32_t div = 16384u * ref_div * post_div;
	uint64_t tmp;

	if (!post_div || !fbdiv || !adev->clock.spll.reference_freq)
		return 0;

	/* round to nearest: the fbdiv the SMC programs was itself truncated
	 * when derived from the level's clock, so plain division lands one
	 * 10 kHz step under it (1000 MHz reads back as 999.99)
	 */
	tmp = (uint64_t)fbdiv * adev->clock.spll.reference_freq + div / 2;
	do_div(tmp, div);
	return (uint32_t)tmp;
}

/* Background GFX & memory load sampler.
 *
 * No usable hardware load counter exists on this Oland (GRBM perf
 * counters read back programmed SELECTs but never tick in any
 * GRBM_GFX_INDEX mode, and the SMC keeps no ActivityCounter pair in
 * SRAM), so the real 3D/compute pipeline busy mask (SI_GRBM_STATUS_GFX_BUSY_MASK)
 * and VMC busy mask (SI_SRBM_STATUS_MC_BUSY_MASK) are sampled by a 1ms
 * hrtimer into an EWMA (~256ms time constant, 8.8 fixed point). Sensor
 * reads then return instantly instead of stalling in a sampling loop,
 * concurrent readers agree, and rapid polling stays smooth instead of aliasing.
 * Started/stopped with DPM (si_enable/disable_dpm_tasks); the timer is
 * the single writer, readers use lockless READ_ONCE/WRITE_ONCE.
 */
#define SI_BUSY_POLL_MS		1
#define SI_BUSY_EWMA_SHIFT	8
#define SI_BUSY_EWMA_SCALE	65536U
#define SI_BUSY_EWMA_TARGET	(SI_BUSY_EWMA_SCALE * 100U)

/* SRBM_STATUS (0x0394) non-display memory controller busy bits (oss_1_0_sh_mask.h):
 * VMC_BUSY (bit 8 = 0x0100) tracks active Virtual Memory Controller requests from
 * the shader/DMA engines. Excludes MCB_BUSY (bit 9) display scanout fetches
 * and MCC_BUSY (bit 11) internal arbitration pulses that stay high on idle Oland.
 */
#define SI_SRBM_STATUS_REG		0x0394
#define SI_SRBM_STATUS_MC_BUSY_MASK	0x00000100u

static inline uint32_t si_ewma_step(uint32_t ewma, uint32_t sample)
{
	uint32_t diff;

	if (sample == ewma)
		return ewma;
	if (sample > ewma) {
		diff = (sample - ewma) >> SI_BUSY_EWMA_SHIFT;
		return ewma + (diff ? diff : 1);
	}
	diff = (ewma - sample) >> SI_BUSY_EWMA_SHIFT;
	return ewma - (diff ? diff : 1);
}

/* Scale an active GRBM tick by the current DPM level's throughput relative
 * to the top level. Only called when GRBM_STATUS is actively rendering;
 * idle ticks always pass sample = 0 regardless of clock speed.
 */
static uint32_t si_busy_level_target(struct pp_hwmgr *hwmgr)
{
	const struct si_power_state *ps;
	uint32_t pl_index, top;
	uint64_t cur_sclk, top_sclk, cur_mclk, top_mclk, num, den;

	if (!hwmgr->current_ps)
		return SI_BUSY_EWMA_TARGET;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps || !ps->performance_level_count)
		return SI_BUSY_EWMA_TARGET;

	top = ps->performance_level_count - 1;
	pl_index = si_get_current_profile_index(hwmgr);
	if (pl_index >= top)
		return SI_BUSY_EWMA_TARGET;

	cur_sclk = ps->performance_levels[pl_index].sclk;
	top_sclk = ps->performance_levels[top].sclk;
	cur_mclk = ps->performance_levels[pl_index].mclk;
	top_mclk = ps->performance_levels[top].mclk;
	if (!cur_sclk || !top_sclk || !cur_mclk || !top_mclk)
		return SI_BUSY_EWMA_TARGET;

	/* Weight by harmonic/geometric SCLK & MCLK ratio so memory-bound
	 * desktop blits at Level 0 (300 MHz SCLK / 150 MHz MCLK) report the
	 * same ~3-4% capacity load as at the top level (1000 / 1300 MHz).
	 */
	num = cur_sclk * cur_mclk * SI_BUSY_EWMA_TARGET;
	den = top_sclk * top_mclk;
	return (uint32_t) max_t(uint64_t, SI_BUSY_EWMA_SCALE, div64_u64(num, den));
}

static enum hrtimer_restart si_busy_tick(struct hrtimer *t)
{
	struct si_hwmgr *data = container_of(t, struct si_hwmgr, busy_timer);
	struct amdgpu_device *adev = data->hwmgr->adev;
	uint32_t sample, mem_sample;
	uint32_t ewma, mem_ewma;
	uint32_t grbm, srbm;

	/* Suspend/shutdown/reboot/reset may power down or reset the ASIC
	 * without running the DPM disable hook, so a tick that kept rearming
	 * would MMIO a powered-down or resetting GPU in hardirq context.
	 * Also auto-stop when no telemetry consumer has queried load recently.
	 */
	if (!READ_ONCE(data->busy_running) ||
	    READ_ONCE(adev->shutdown) ||
	    amdgpu_in_reset(adev) ||
	    time_after(jiffies, READ_ONCE(data->busy_last_read_jiffies) + 5 * HZ)) {
		WRITE_ONCE(data->busy_running, false);
		return HRTIMER_NORESTART;
	}

	/* During runtime suspend or while runtime resume is in progress,
	 * adev->in_runpm or adev->in_suspend is set. Do not MMIO registers,
	 * but do not kill busy_running either: during runtime resume,
	 * si_busy_start() is called before in_runpm is cleared at the end
	 * of amdgpu_pmops_runtime_resume. Defer the tick so it resumes once
	 * the GPU is awake.
	 */
	if (READ_ONCE(adev->in_suspend) || READ_ONCE(adev->in_runpm)) {
		hrtimer_forward_now(t, ms_to_ktime(5));
		return HRTIMER_RESTART;
	}

	/* When GFX is clock-gated (CGCG / deep sleep) or asleep, PCIe MMIO reads
	 * return 0xffffffff (~0U). Treat clock-gated state or GUI_ACTIVE==0 as idle;
	 * only sample busy when GUI_ACTIVE is high AND a real shader/raster/ROP block
	 * in SI_GRBM_STATUS_GFX_BUSY_MASK is active.
	 */
	grbm = si_rreg(data->hwmgr, SI_GRBM_STATUS_REG);
	if (grbm != 0xffffffff &&
	    (grbm & SI_GRBM_STATUS_GUI_ACTIVE) &&
	    (grbm & SI_GRBM_STATUS_GFX_BUSY_MASK))
		sample = si_busy_level_target(data->hwmgr);
	else
		sample = 0;
	ewma = si_ewma_step(READ_ONCE(data->busy_ewma), sample);
	WRITE_ONCE(data->busy_ewma, ewma);

	srbm = si_rreg(data->hwmgr, SI_SRBM_STATUS_REG);
	mem_sample = (srbm != 0xffffffff &&
		      (srbm & SI_SRBM_STATUS_MC_BUSY_MASK)) ?
		     SI_BUSY_EWMA_TARGET : 0;
	mem_ewma = si_ewma_step(READ_ONCE(data->mem_busy_ewma), mem_sample);
	WRITE_ONCE(data->mem_busy_ewma, mem_ewma);

	hrtimer_forward_now(t, ms_to_ktime(SI_BUSY_POLL_MS));
	return HRTIMER_RESTART;
}

static void si_busy_start(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	mutex_lock(&data->busy_lock);
	WRITE_ONCE(data->busy_last_read_jiffies, jiffies);
	if (READ_ONCE(data->busy_running)) {
		mutex_unlock(&data->busy_lock);
		return;
	}
	/* si_busy_tick() clears busy_running before returning NORESTART, so
	 * a tick that stopped on suspend/reset/idle can leave the timer active
	 * while the flag is already clear. Cancel (and thus synchronize
	 * against a running callback) before restarting, never re-init the
	 * timer: it is set up once in the backend init and must not be
	 * re-initialized while active.
	 */
	hrtimer_cancel(&data->busy_timer);
	WRITE_ONCE(data->busy_ewma, 0);
	WRITE_ONCE(data->mem_busy_ewma, 0);
	WRITE_ONCE(data->busy_last_read_jiffies, jiffies);
	WRITE_ONCE(data->busy_running, true);
	hrtimer_start(&data->busy_timer, ms_to_ktime(SI_BUSY_POLL_MS),
		      HRTIMER_MODE_REL);
	mutex_unlock(&data->busy_lock);
}

static void si_busy_stop(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;

	/* Must not skip the cancel just because the tick already cleared
	 * busy_running: the callback may still be running on another CPU,
	 * and the caller is about to free the backend it walks.
	 */
	mutex_lock(&data->busy_lock);
	WRITE_ONCE(data->busy_running, false);
	hrtimer_cancel(&data->busy_timer);
	mutex_unlock(&data->busy_lock);
}

static uint32_t si_ewma_gpu_busy(struct pp_hwmgr *hwmgr, bool *ok)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t pct;

	*ok = false;
	if (!data)
		return 0;

	if (READ_ONCE(adev->in_suspend) || READ_ONCE(adev->in_runpm)) {
		*ok = true;
		return 0;
	}

	WRITE_ONCE(data->busy_last_read_jiffies, jiffies);
	if (!READ_ONCE(data->busy_running)) {
		if (smum_is_dpm_running(hwmgr) &&
		    !READ_ONCE(adev->shutdown) &&
		    !amdgpu_in_reset(adev))
			si_busy_start(hwmgr);
		/* Let the caller fall back to synchronous sampling on the first cold read. */
		return 0;
	}

	pct = DIV_ROUND_CLOSEST(READ_ONCE(data->busy_ewma), SI_BUSY_EWMA_SCALE);
	if (pct > 100)
		pct = 100;
	*ok = true;
	return pct;
}

static uint32_t si_ewma_mem_busy(struct pp_hwmgr *hwmgr, bool *ok)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t pct;

	*ok = false;
	if (!data)
		return 0;

	if (READ_ONCE(adev->in_suspend) || READ_ONCE(adev->in_runpm)) {
		*ok = true;
		return 0;
	}

	WRITE_ONCE(data->busy_last_read_jiffies, jiffies);
	if (!READ_ONCE(data->busy_running)) {
		if (smum_is_dpm_running(hwmgr) &&
		    !READ_ONCE(adev->shutdown) &&
		    !amdgpu_in_reset(adev)) {
			si_busy_start(hwmgr);
			*ok = true;
		}
		return 0;
	}

	pct = DIV_ROUND_CLOSEST(READ_ONCE(data->mem_busy_ewma), SI_BUSY_EWMA_SCALE);
	if (pct > 100)
		pct = 100;
	*ok = true;
	return pct;
}

/* GPU load %: 1 kHz background GRBM GFX engine EWMA first,
 * and direct GRBM GFX engine duty sampling as last resort
 * (e.g. before DPM is enabled).
 */
static uint32_t si_get_gpu_busy(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	bool ok;
	uint32_t busy;

	if (READ_ONCE(adev->in_suspend) || READ_ONCE(adev->in_runpm))
		return 0;

	busy = si_ewma_gpu_busy(hwmgr, &ok);
	if (ok)
		return busy;
	return si_measure_gpu_busy(hwmgr);
}

/* GFX busy % from GRBM GFX engine duty: 16 point samples ~50us apart
 * (~800us window). Same signal the background EWMA tracks; last resort
 * for when neither it nor the SMC firmware ActivityCounter/ClockCounter
 * pair is available (see si_get_gpu_busy). udelay keeps it safe under
 * the PM mutex, only on load/power reads.
 */
#define SI_BUSY_NR_SAMPLES	16
static uint32_t si_measure_gpu_busy(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	int i, busy = 0;

	if (READ_ONCE(adev->in_suspend) || READ_ONCE(adev->in_runpm))
		return 0;

	for (i = 0; i < SI_BUSY_NR_SAMPLES; i++) {
		uint32_t grbm = si_rreg(hwmgr, SI_GRBM_STATUS_REG);

		if (grbm != 0xffffffff &&
		    (grbm & SI_GRBM_STATUS_GUI_ACTIVE) &&
		    (grbm & SI_GRBM_STATUS_GFX_BUSY_MASK))
			busy++;
		if (i < SI_BUSY_NR_SAMPLES - 1)
			udelay(50);
	}
	return (uint32_t)(busy * 100 / SI_BUSY_NR_SAMPLES);
}

/* Estimated board power for Oland sysfs (power1_average/input).
 * SMC6 has no power telemetry (no GetCurrPkgPwr/PmStatusLog like smu7),
 * so derive from real state: VBIOS TDPLimit scaled by the current
 * performance level's DVFS point relative to the table max
 * (sclk * vddc^2, plus mclk weighting) and by the measured GFX duty
 * (@busy percent, 0-100): P = TDP * (leakage + dynamic * busy).
 * Uses live clocks/voltages, measured activity and the board TDP, not a
 * stub constant. Returns milliwatts like smu7_get_gpu_power
 * (PP_PWR_Q24_8_TO_MW) so amdgpu_hwmon_get_power's query*1000
 * microwatt conversion applies unmodified.
 */
static uint32_t si_estimate_gpu_power(struct pp_hwmgr *hwmgr, uint32_t busy)
{
	const struct si_power_state *ps;
	uint32_t pl_index, i;
	uint32_t sclk_now, mclk_now, vddc_now;
	uint32_t sclk_max = 1, mclk_max = 1, vddc_max = 1;
	uint32_t tdp;
	uint64_t num, den, power;

	if (busy > 100)
		busy = 100;
	if (!hwmgr->current_ps)
		return 0;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps || !ps->performance_level_count)
		return 0;
	pl_index = si_get_current_profile_index(hwmgr);
	if (pl_index >= ps->performance_level_count)
		pl_index = ps->performance_level_count - 1;

	sclk_now = ps->performance_levels[pl_index].sclk;
	mclk_now = ps->performance_levels[pl_index].mclk;
	vddc_now = ps->performance_levels[pl_index].vddc;
	if (!sclk_now || !vddc_now)
		return 0;

	for (i = 0; i < ps->performance_level_count; i++) {
		if (ps->performance_levels[i].sclk > sclk_max)
			sclk_max = ps->performance_levels[i].sclk;
		if (ps->performance_levels[i].mclk > mclk_max)
			mclk_max = ps->performance_levels[i].mclk;
		if (ps->performance_levels[i].vddc > vddc_max)
			vddc_max = ps->performance_levels[i].vddc;
	}

	/* Scale to the enforced limit, not the VBIOS default: with OD TDP
	 * the SMC holds up to power_limit (default + TDPAdjustment, max
	 * 28W on Oland), so the estimate's ceiling must be the cap.
	 */
	tdp = hwmgr->power_limit;
	if (!tdp)
		tdp = hwmgr->platform_descriptor.TDPLimit;
	if (!tdp)
		tdp = hwmgr->default_power_limit;
	if (!tdp)
		return 0;

	/* dynamic ratio 0..100 =
	 * (sclk/sclk_max * vddc^2/vddc_max^2 * 0.8 + mclk/mclk_max * 0.2).
	 * All integer, 64-bit to hold sclk(1e5) * vddc^2(~1e6) = ~1e11.
	 */
	num = (uint64_t)sclk_now * vddc_now * vddc_now * 80 +
	      (uint64_t)mclk_now * (uint64_t)vddc_max * vddc_max * 20 *
	      sclk_max / (mclk_max ? mclk_max : 1);
	den = (uint64_t)100 * sclk_max * (uint64_t)vddc_max * vddc_max;
	if (!den)
		return 0;
	power = (uint64_t)tdp * (25 + 75 * num * busy / (den * 100)) / 100;
	if (!power)
		power = 1;

	return (uint32_t)(power * 1000);
}

/* Firmware power estimate (PP_SIslands_PAPMStatus.EstimatedDGPU_P).
 *
 * Experimentally located, not documented: on 0x6611 rev 0x87 the SRAM word
 * at SI_PAPM_STATUS_P_ADDR tracks load (idle ~320K, sustained busy=100
 * ~696K) in the 40-byte firmware-private gap after the arb table, exactly
 * where DPM2Status (24B) + PAPMStatus fit. Returns milliwatts like
 * smu7_get_gpu_power, or 0 when missing/insane so the caller falls
 * back to the DVFS-duty model. Other VBIOS/SMC builds may lay the tables
 * out differently; the sanity bound keeps a wrong address from ever
 * surfacing as a wild reading.
 */
#define SI_PAPM_STATUS_P_ADDR	0x1d7ac
/* Calibrated where PowerTune holds sustained load: busy=100 at the 28W
 * enforced limit reads ~696384, i.e. ~24871 LSB per Watt.
 */
#define SI_PAPM_STATUS_P_PER_WATT	24871
static uint32_t si_firmware_gpu_power(struct pp_hwmgr *hwmgr)
{
	struct si_smumgr *smu_data = hwmgr->smu_backend;
	uint32_t raw, watts, cap;

	if (!smu_data || !smu_data->sram_end)
		return 0;
	if (si_smc_read_sram_dword(hwmgr, SI_PAPM_STATUS_P_ADDR, &raw,
				   smu_data->sram_end))
		return 0;
	if (!raw)
		return 0;
	watts = raw / SI_PAPM_STATUS_P_PER_WATT;
	cap = hwmgr->power_limit ? hwmgr->power_limit * 2 : 100;
	if (!watts || watts > cap)
		return 0;
	return watts * 1000;
}

/* Long-term average power: software EWMA over the instantaneous estimate.
 * SI has no averaging window in hardware, so AVG and INPUT share the
 * estimator but AVG is time-filtered here (time constant ~8s) while
 * INPUT reports the current sample. State lives in the backend, updated
 * only on reads, no background work.
 */
static uint32_t si_average_gpu_power(struct pp_hwmgr *hwmgr, uint32_t inst)
{
	struct si_hwmgr *data = hwmgr->backend;
	unsigned long now = jiffies, dt;
	unsigned long n;

	if (!data->power_lta || !data->power_lta_jiffies ||
	    time_after(now, data->power_lta_jiffies + 30 * HZ)) {
		data->power_lta = inst;
		data->power_lta_jiffies = now;
		return inst;
	}
	dt = now - data->power_lta_jiffies;
	data->power_lta_jiffies = now;
	/* N: half-second steps, 2..16 (~1s..8s window) */
	n = dt / (HZ / 2);
	if (n < 2)
		n = 2;
	else if (n > 16)
		n = 16;
	data->power_lta = (uint32_t)((data->power_lta * (n - 1) + inst) / n);
	return data->power_lta;
}

static uint64_t si_get_enabled_smc_features_mask(struct pp_hwmgr *hwmgr);

static int si_read_sensor(struct pp_hwmgr *hwmgr, int idx,
			  void *value, int *size)
{
	const struct si_power_state *ps;
	uint32_t pl_index, sclk;

	/* size must be at least 4 bytes for all sensors */
	if (*size < 4)
		return -EINVAL;

	switch (idx) {
	case AMDGPU_PP_SENSOR_GFX_SCLK:
	case AMDGPU_PP_SENSOR_GFX_MCLK:
		if (!hwmgr->current_ps)
			return -EINVAL;
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
		if (!ps)
			return -EINVAL;
		pl_index = si_get_current_profile_index(hwmgr);
		if (pl_index >= ps->performance_level_count)
			return -EINVAL;
		if (idx == AMDGPU_PP_SENSOR_GFX_SCLK) {
			sclk = si_get_current_sclk(hwmgr);
			*((uint32_t *)value) = sclk ? sclk :
				ps->performance_levels[pl_index].sclk;
		} else {
			*((uint32_t *)value) = ps->performance_levels[pl_index].mclk;
		}
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_GPU_TEMP:
		/* Note: AMDGPU_PP_SENSOR_EDGE_TEMP is an alias of AMDGPU_PP_SENSOR_GPU_TEMP */
		*((uint32_t *)value) = si_dpm_get_temp(hwmgr);
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_HOTSPOT_TEMP:
	case AMDGPU_PP_SENSOR_MEM_TEMP:
		/* SI has a single CTF_TEMP sensor; the die temperature it
		 * reports is the only real temperature available, so expose
		 * it under the hotspot/mem names for hwmon compatibility
		 * rather than leaving temp2/3 unwired.
		 */
		*((uint32_t *)value) = si_dpm_get_temp(hwmgr);
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_GPU_LOAD:
		*((uint32_t *)value) = si_get_gpu_busy(hwmgr);
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_MEM_LOAD: {
		bool ok = false;

		*((uint32_t *)value) = si_ewma_mem_busy(hwmgr, &ok);
		*size = 4;
		return 0;
	}
	case AMDGPU_PP_SENSOR_UVD_POWER:
		*((uint32_t *)value) =
			((struct amdgpu_device *)hwmgr->adev)->pm.dpm.uvd_active ? 1 : 0;
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_VCE_POWER:
		*((uint32_t *)value) =
			((struct amdgpu_device *)hwmgr->adev)->pm.dpm.vce_active ? 1 : 0;
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_UVD_VCLK:
	case AMDGPU_PP_SENSOR_UVD_DCLK:
		if (!hwmgr->current_ps)
			return -EINVAL;
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
		if (!ps)
			return -EINVAL;
		*((uint32_t *)value) = (idx == AMDGPU_PP_SENSOR_UVD_VCLK) ?
			ps->vclk : ps->dclk;
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_VCE_ECCLK:
		if (!hwmgr->current_ps)
			return -EINVAL;
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
		if (!ps)
			return -EINVAL;
		*((uint32_t *)value) = ps->ecclk;
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_GPU_AVG_POWER:
	case AMDGPU_PP_SENSOR_GPU_INPUT_POWER: {
		uint32_t busy = si_get_gpu_busy(hwmgr);
		uint32_t inst = si_firmware_gpu_power(hwmgr);

		/* Firmware word missing or insane (layout varies by VBIOS):
		 * fall back to the DVFS-duty model instead of stubbing.
		 */
		if (!inst)
			inst = si_estimate_gpu_power(hwmgr, busy);
		if (!inst)
			return -EINVAL;
		/* AVG is the software long-term average, INPUT the
		 * current sample; SI hardware distinguishes neither.
		 */
		*((uint32_t *)value) = (idx == AMDGPU_PP_SENSOR_GPU_AVG_POWER) ?
			si_average_gpu_power(hwmgr, inst) : inst;
		*size = 4;
		return 0;
	}
	case AMDGPU_PP_SENSOR_VDDGFX:
		if (!hwmgr->current_ps)
			return -EINVAL;
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
		if (!ps)
			return -EINVAL;
		pl_index = si_get_current_profile_index(hwmgr);
		if (pl_index >= ps->performance_level_count)
			return -EINVAL;
		*((uint32_t *)value) = ps->performance_levels[pl_index].vddc;
		*size = 4;
		return 0;
	case AMDGPU_PP_SENSOR_ENABLED_SMC_FEATURES_MASK:
		*((uint64_t *)value) = si_get_enabled_smc_features_mask(hwmgr);
		*size = 8;
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

/* pp_dpm_sclk / pp_dpm_mclk / pp_dpm_pcie and the pp_od_clk_voltage
 * OD_* sections. SI has no per-domain DPM tables: a performance level
 * of the running state bundles sclk, mclk and pcie gen, so all three
 * files list the same levels with the SMC's current index marked.
 * amdgpu_pm reads these through emit_clock_levels only.
 */
static int si_emit_clock_levels(struct pp_hwmgr *hwmgr,
				enum pp_clock_type type, char *buf, int *offset)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *ps;
	uint32_t now;
	int i, size = *offset;

	if (!hwmgr->current_ps)
		return -EINVAL;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps)
		return -EINVAL;

	now = si_get_current_profile_index(hwmgr);

	switch (type) {
	case PP_SCLK:
		for (i = 0; i < ps->performance_level_count; i++)
			size += sysfs_emit_at(buf, size, "%d: %uMhz %s\n", i,
					      ps->performance_levels[i].sclk / 100,
					      (i == now) ? "*" : "");
		break;
	case PP_MCLK:
		for (i = 0; i < ps->performance_level_count; i++)
			size += sysfs_emit_at(buf, size, "%d: %uMhz %s\n", i,
					      ps->performance_levels[i].mclk / 100,
					      (i == now) ? "*" : "");
		break;
	case PP_PCIE:
		for (i = 0; i < ps->performance_level_count; i++)
			size += sysfs_emit_at(buf, size, "%d: gen%u %s\n", i,
					      ps->performance_levels[i].pcie_gen + 1,
					      (i == now) ? "*" : "");
		break;
	case OD_SCLK:
		if (hwmgr->od_enabled) {
			size += sysfs_emit_at(buf, size, "%s:\n", "OD_SCLK");
			for (i = 0; i < ps->performance_level_count; i++)
				size += sysfs_emit_at(buf, size, "%d: %10uMHz %10umV\n", i,
						      ps->performance_levels[i].sclk / 100,
						      ps->performance_levels[i].vddc);
		}
		break;
	case OD_MCLK:
		if (hwmgr->od_enabled) {
			size += sysfs_emit_at(buf, size, "%s:\n", "OD_MCLK");
			for (i = 0; i < ps->performance_level_count; i++)
				size += sysfs_emit_at(buf, size, "%d: %10uMHz %10umV\n", i,
						      ps->performance_levels[i].mclk / 100,
						      ps->performance_levels[i].vddci);
		}
		break;
	case OD_RANGE:
		if (hwmgr->od_enabled && ps->performance_level_count) {
			size += sysfs_emit_at(buf, size, "%s:\n", "OD_RANGE");
			size += sysfs_emit_at(buf, size, "SCLK: %7uMHz %10uMHz\n",
					      ps->performance_levels[0].sclk / 100,
					      SI_OLAND_OD_SCLK_MAX / 100);
			size += sysfs_emit_at(buf, size, "MCLK: %7uMHz %10uMHz\n",
					      ps->performance_levels[0].mclk / 100,
					      SI_OLAND_OD_MCLK_MAX / 100);
			size += sysfs_emit_at(buf, size, "VDDC: %7umV %11umV\n",
					      data->min_vddc_in_table ?
					      data->min_vddc_in_table :
					      ps->performance_levels[0].vddc,
					      data->max_vddc ? data->max_vddc :
					      data->max_vddc_in_table);
		}
		break;
	default:
		break;
	}

	*offset = size;
	return 0;
}

static int si_print_clock_levels(struct pp_hwmgr *hwmgr,
				 enum pp_clock_type type, char *buf)
{
	int size = 0;
	int ret;

	ret = si_emit_clock_levels(hwmgr, type, buf, &size);
	return ret ? ret : size;
}

/* pp_od_clk_voltage writes. Oland OD, as inherited from legacy si_dpm,
 * is a single override of the top performance level's clock (stored in
 * od_sclk/od_mclk and applied by si_apply_state_adjust_rules), so only
 * the top level accepts an edit and voltage is always derived from the
 * dependency tables: "s <top> <MHz>" / "m <top> <MHz>", with an optional
 * trailing mV (echoed value for mclk, an actual top-level VDDC override for
 * sclk). "r" drops all overrides;
 * "c" needs nothing here, amdgpu_pm follows it with a READJUST task.
 */
static int si_odn_edit_dpm_table(struct pp_hwmgr *hwmgr,
				 enum PP_OD_DPM_TABLE_COMMAND type,
				 long *input, uint32_t size)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *ps;
	uint32_t top, clk;

	if (!hwmgr->od_enabled || !si_oland_is_overdrive_supported(hwmgr))
		return -EOPNOTSUPP;

	switch (type) {
	case PP_OD_RESTORE_DEFAULT_TABLE:
		data->od_sclk = 0;
		data->od_mclk = 0;
		data->od_vddc = 0;
		memset(data->od_sclk_levels, 0, sizeof(data->od_sclk_levels));
		memset(data->od_mclk_levels, 0, sizeof(data->od_mclk_levels));
		memset(data->od_vddc_levels, 0, sizeof(data->od_vddc_levels));
		data->od_levels_mask = 0;
		return 0;
	case PP_OD_COMMIT_DPM_TABLE:
		return 0;
	case PP_OD_EDIT_SCLK_VDDC_TABLE:
	case PP_OD_EDIT_MCLK_VDDC_TABLE:
		break;
	default:
		return -EINVAL;
	}

	if (!input || (size != 2 && size != 3))
		return -EINVAL;
	if (!hwmgr->current_ps)
		return -EINVAL;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps || !ps->performance_level_count)
		return -EINVAL;
	top = ps->performance_level_count - 1;

	if (input[0] < 0 || input[0] >= ps->performance_level_count) {
		pr_info("SI OD level %ld out of range (0..%u)\n", input[0], top);
		return -EINVAL;
	}
	uint32_t level_idx = (uint32_t)input[0];
	if (input[1] <= 0 || input[1] > SI_OLAND_OD_MCLK_MAX / 100)
		return -EINVAL;
	clk = (uint32_t)input[1] * 100;

	if (type == PP_OD_EDIT_SCLK_VDDC_TABLE) {
		if (size == 3) {
			uint16_t min_vddc = data->min_vddc_in_table ?
				data->min_vddc_in_table :
				ps->performance_levels[0].vddc;
			uint16_t max_vddc = data->max_vddc ?
				data->max_vddc : data->max_vddc_in_table;

			if (input[2] < min_vddc || input[2] > max_vddc)
				return -EINVAL;
			data->od_vddc_levels[level_idx] = (uint16_t)input[2];
			if (level_idx == top)
				data->od_vddc = (uint16_t)input[2];
		}
		if (clk < ps->performance_levels[0].sclk ||
		    clk > SI_OLAND_OD_SCLK_MAX)
			return -EINVAL;
		data->od_sclk_levels[level_idx] = clk;
		data->od_levels_mask |= (1U << level_idx);
		if (level_idx == top)
			data->od_sclk = clk;
	} else {
		if (size == 3 && input[2] != ps->performance_levels[level_idx].vddci)
			return -EINVAL;
		if (clk < ps->performance_levels[0].mclk)
			return -EINVAL;
		data->od_mclk_levels[level_idx] = clk;
		data->od_levels_mask |= (1U << level_idx);
		if (level_idx == top)
			data->od_mclk = clk;
	}
	pr_debug("si OD edit %s level %u -> %u MHz (od_sclk %u od_mclk %u)\n",
		 type == PP_OD_EDIT_SCLK_VDDC_TABLE ? "sclk" : "mclk",
		 level_idx, clk / 100, data->od_sclk / 100, data->od_mclk / 100);

	return 0;
}

/* Levels of the state hwmgr->current_ps describes.
 *
 * This is the running state only between switches: power_state_management()
 * copies request_ps into current_ps *after* power_state_set returns, so
 * everything a switch itself sends the SMC sees the old count while the
 * firmware has already been handed the new state table. Callers inside a
 * switch must pass the new state's count explicitly.
 */
static uint32_t si_current_level_count(struct pp_hwmgr *hwmgr)
{
	const struct si_power_state *ps;

	if (!hwmgr->current_ps)
		return 0;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps)
		return 0;

	return ps->performance_level_count;
}

/* SMC6 exposes the running state's levels through two knobs:
 * SetEnabledLevels(n) enables the n lowest levels, and SetForcedLevels(1)
 * pins the SMC to the highest level (0 releases it). The firmware
 * rejects the pin (PPSMC_Result_Failed, seen on Oland) unless every
 * level is enabled, so it is only usable for "top level only" - the
 * legacy 'high' sequence. A pp_dpm_* mask is rounded to what that can
 * express: its highest bit sets the ceiling, a raised floor or holes
 * cannot be enforced, and a single mid level is a ceiling the SMC
 * climbs to under load and may drop below at idle.
 *
 * @levels is the number of levels the SMC's state table actually has.
 * 0 means "ask hwmgr->current_ps", which is right for a standalone
 * userspace force but wrong inside a state switch: there the table has
 * just been replaced, so sizing the window from the old current_ps asks
 * the firmware for levels that no longer exist - the 4 -> 1 switch at
 * suspend sent "enable 4" over a one entry table, and the SMC never
 * answered another message afterwards.
 */
static int si_apply_level_mask(struct pp_hwmgr *hwmgr, uint32_t mask,
			       uint32_t levels)
{
	uint32_t all, top;
	bool pin_top;

	if (!levels)
		levels = si_current_level_count(hwmgr);
	if (!levels)
		return -EINVAL;
	all = GENMASK(levels - 1, 0);

	mask &= all;
	if (!mask)
		mask = all;
	top = fls(mask);	/* number of enabled levels */
	pin_top = is_power_of_2(mask) && (top > 1);

	pr_debug("si level mask 0x%x of %u levels: enable %u, %s\n",
		 mask, levels, top, pin_top ? "pinned to top" : "auto below ceiling");

	return si_set_dpm_levels(hwmgr, top, pin_top ? 1 : 0);
}

/* Re-apply the level window hwmgr->dpm_level asks for. A halt/upload/resume
 * transaction (si_restrict_performance_levels_before_switch) parks the SMC on
 * level 0 and the cached window goes away with it, so whatever runs after such
 * a transaction has to put the user's chosen mode back or the card silently
 * stays at the bottom until the next force.
 */
static int si_restore_dpm_level_window(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *ps;
	uint32_t levels;

	if (!hwmgr->current_ps)
		return -EINVAL;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps || !ps->performance_level_count)
		return -EINVAL;
	levels = ps->performance_level_count;

	switch (hwmgr->dpm_level) {
	case AMD_DPM_FORCED_LEVEL_HIGH:
		return si_set_dpm_levels(hwmgr, levels, 1);
	case AMD_DPM_FORCED_LEVEL_LOW:
		return si_set_dpm_levels(hwmgr, 1, 0);
	case AMD_DPM_FORCED_LEVEL_AUTO:
		return si_set_dpm_levels(hwmgr, levels, 0);
	case AMD_DPM_FORCED_LEVEL_MANUAL:
		return si_apply_level_mask(hwmgr, data->manual_level_mask, levels);
	case AMD_DPM_FORCED_LEVEL_PROFILE_PEAK:
		return si_apply_level_mask(hwmgr, BIT(levels - 1), levels);
	case AMD_DPM_FORCED_LEVEL_PROFILE_MIN_SCLK:
	case AMD_DPM_FORCED_LEVEL_PROFILE_MIN_MCLK:
		return si_apply_level_mask(hwmgr, BIT(0), levels);
	case AMD_DPM_FORCED_LEVEL_PROFILE_STANDARD:
		return si_apply_level_mask(hwmgr,
					   BIT(levels > 1 ? levels - 2 : 0),
					   levels);
	default:
		return 0;
	}
}

static int si_force_clock_level(struct pp_hwmgr *hwmgr,
				enum pp_clock_type type, uint32_t mask)
{
	struct si_hwmgr *data = hwmgr->backend;
	int ret;

	switch (type) {
	case PP_SCLK:
	case PP_MCLK:
	case PP_PCIE:
		break;
	default:
		return -EINVAL;
	}

	/* one level mask drives all three domains, last write wins */
	ret = si_apply_level_mask(hwmgr, mask, 0);
	if (!ret)
		data->manual_level_mask = mask;
	return ret;
}

/* legacy si_dpm_force_performance_level() for high/low/auto; the
 * profiling levels are mapped onto the bundled SI levels the way smu7
 * picks them (peak = top, min_* = bottom, standard = one below top).
 */
static int si_force_dpm_level(struct pp_hwmgr *hwmgr,
			      enum amd_dpm_forced_level level)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *ps;
	uint32_t levels;
	int ret = 0;

	if (!hwmgr->current_ps)
		return -EINVAL;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps || !ps->performance_level_count)
		return -EINVAL;
	levels = ps->performance_level_count;

	/* legacy amdgpu_dpm_change_power_state_locked(): while the thermal
	 * state is in use the lowest performance level of that state is
	 * pinned, the user's own level is only used again once the die
	 * cooled down.
	 */
	if (data->thermal_active && level != AMD_DPM_FORCED_LEVEL_LOW)
		level = AMD_DPM_FORCED_LEVEL_LOW;

	pr_debug("si force dpm level %d (was %d), %u levels\n",
		 level, hwmgr->dpm_level, levels);

	switch (level) {
	case AMD_DPM_FORCED_LEVEL_HIGH:
		ret = si_set_dpm_levels(hwmgr, levels, 1);
		break;
	case AMD_DPM_FORCED_LEVEL_LOW:
		ret = si_set_dpm_levels(hwmgr, 1, 0);
		break;
	case AMD_DPM_FORCED_LEVEL_AUTO:
		ret = si_set_dpm_levels(hwmgr, levels, 0);
		break;
	case AMD_DPM_FORCED_LEVEL_MANUAL:
		/* Entering manual mode starts from the level the SMC is
		 * actually on: all levels would drop it to 0, and on a board
		 * that reads 0 ms later (a pp_dpm_sclk write) that is a
		 * vblank-synchronised arbiter switch from wherever it was.
		 * low -> bottom, high -> top, anything else -> all levels.
		 * A re-force while already manual is the READJUST after a
		 * state switch, which left the SMC restricted to level 0
		 * (si_restrict_performance_levels_before_switch): put the
		 * pp_dpm_* mask back.
		 */
		if (hwmgr->dpm_level != AMD_DPM_FORCED_LEVEL_MANUAL) {
			if (hwmgr->dpm_level == AMD_DPM_FORCED_LEVEL_LOW)
				data->manual_level_mask = BIT(0);
			else if (hwmgr->dpm_level == AMD_DPM_FORCED_LEVEL_HIGH)
				data->manual_level_mask = BIT(levels - 1);
			else
				data->manual_level_mask = 0;
		}
		ret = si_apply_level_mask(hwmgr, data->manual_level_mask, 0);
		break;
	case AMD_DPM_FORCED_LEVEL_PROFILE_PEAK:
		ret = si_apply_level_mask(hwmgr, BIT(levels - 1), 0);
		break;
	case AMD_DPM_FORCED_LEVEL_PROFILE_MIN_SCLK:
	case AMD_DPM_FORCED_LEVEL_PROFILE_MIN_MCLK:
		ret = si_apply_level_mask(hwmgr, BIT(0), 0);
		break;
	case AMD_DPM_FORCED_LEVEL_PROFILE_STANDARD:
		ret = si_apply_level_mask(hwmgr, BIT(levels > 1 ? levels - 2 : 0), 0);
		break;
	case AMD_DPM_FORCED_LEVEL_PROFILE_EXIT:
	default:
		break;
	}
	if (ret)
		return ret;

	/* smu7 parity: peak profiling runs the fan flat out */
	if (level == AMD_DPM_FORCED_LEVEL_PROFILE_PEAK &&
	    hwmgr->dpm_level != AMD_DPM_FORCED_LEVEL_PROFILE_PEAK) {
		si_set_fan_control_mode(hwmgr, AMD_FAN_CTRL_MANUAL);
		si_fan_ctrl_set_fan_speed_pwm(hwmgr, 255);
	} else if (level != AMD_DPM_FORCED_LEVEL_PROFILE_PEAK &&
		   hwmgr->dpm_level == AMD_DPM_FORCED_LEVEL_PROFILE_PEAK) {
		si_fan_ctrl_reset_fan_speed_to_default(hwmgr);
	}

	return 0;
}

/* pp_set_power_limit() hands us Watts (limit 0 was already mapped to
 * hwmgr->default_power_limit and the +TDPODLimit% ceiling enforced).
 * Legacy Oland OD TDP is a percent delta over the VBIOS TDP, applied
 * to the SMC immediately by si_power_control_set_level(), which also
 * restores the DPM level window afterwards.
 */
static int si_set_power_limit(struct pp_hwmgr *hwmgr, uint32_t n)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t tdp = hwmgr->platform_descriptor.TDPLimit;
	uint32_t max_od = min_t(uint32_t, SI_OLAND_OD_TDP_MAX, data->tdp_od_limit);
	uint32_t max_limit = DIV_ROUND_CLOSEST(tdp * (100 + max_od), 100);
	uint32_t prev_od_tdp;
	uint32_t adjust;
	int ret;

	if (!si_oland_is_overdrive_supported(hwmgr))
		return -EOPNOTSUPP;
	if (!tdp)
		return -EINVAL;
	/* Units: everything here is Watts. amdgpu_dpm_set_power_limit()
	 * passes Watts (the hwmon cap attribute divides microWatts by
	 * 1000000 on the way in and the show path multiplies back by
	 * 1000000), and platform_descriptor.TDPLimit is copied verbatim
	 * from the VBIOS pptable in processpptables.c - this card reads
	 * 24W, not 24000mW. The milliWatts conversion that briefly lived
	 * here made every write from 1..999 land below tdp and reject the
	 * card's own power1_cap_max.
	 */
	if (n < tdp || n > max_limit)
		return -EINVAL;
	/* Round to nearest percent so the applied gain matches the
	 * requested limit (floor division would keep up to ~1W of
	 * requested headroom unapplied), then clamp to max_od for
	 * rounded top-watt writes (e.g. 28W on a 23W VBIOS or 29W on 24W).
	 */
	adjust = min_t(uint32_t, DIV_ROUND_CLOSEST((n - tdp) * 100, tdp),
		       max_od);
	hwmgr->platform_descriptor.TDPAdjustment = adjust;

	/* Commit od_tdp only once the SMC transaction below has actually
	 * landed. si_power_control_set_level() walks the level window, and a
	 * timeout anywhere in that walk fails the write - but the TDP values
	 * were already latched, so a rejected cap left the driver and every
	 * later si_smc_populate_smc_tdp_limits() applying a ceiling the user
	 * never got back (observed as SMC SRAM stuck at TDPLimit=32000 on a
	 * run whose power1_cap write returned -EINVAL, and it survived every
	 * later run). Roll it back on failure so hwmon and the firmware agree.
	 */
	prev_od_tdp = data->od_tdp;
	data->od_tdp = adjust;

	if (data->enable_power_containment) {
		/* legacy si_dpm_set_power_limit(): with the SMC down there is
		 * nothing to tell about the new limit, the value stays in the
		 * driver and is applied when the SMC comes back.
		 */
		if (!si_smc_is_running(hwmgr))
			return 0;

		ret = si_power_control_set_level(hwmgr);
		if (ret) {
			data->od_tdp = prev_od_tdp;
			hwmgr->platform_descriptor.TDPAdjustment = prev_od_tdp;
			return ret;
		}
	}

	return 0;
}

/* legacy si_notify_hw_of_powersource()
 *
 * Check if the platform already manages the AC/DC switch via dedicated
 * GPIO. Otherwise the SMC notices DC by itself, but needs to be told
 * about AC. Then recompute the clocks, the AC/DC state has its own
 * clock and voltage limits.
 */
static void si_notify_ac_dc(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	const struct amd_pm_funcs *pp_funcs = adev->powerplay.pp_funcs;

	if (!data || !data->dpm_active)
		return;

	if (adev->pm.ac_power &&
	    phm_cap_enabled(hwmgr->platform_descriptor.platformCaps,
			    PHM_PlatformCaps_AutomaticDCTransition)) {
		if (si_send_msg(hwmgr, PPSMC_MSG_RunningOnAC))
			pr_warn("si: the SMC did not accept the AC notification\n");
	}

	if (pp_funcs->pm_compute_clocks)
		pp_funcs->pm_compute_clocks(adev->powerplay.pp_handle);
}

static void si_powergate_uvd(struct pp_hwmgr *hwmgr, bool bgate)
{
	/* SI UVD has no SMC power gating (legacy si_dpm_powergate_uvd is
	 * #if 0); the UVD state is picked via adev->pm.dpm.uvd_active in
	 * si_reseed_request_state().
	 */
}

static void si_powergate_vce(struct pp_hwmgr *hwmgr, bool bgate)
{
	/* Likewise: VCE clocks follow the state (si_set_vce_clock). */
}

static const struct amdgpu_irq_src_funcs si_irq_funcs = {
	.set = si_irq_set,
	.process = si_irq_process,
};

/* Legacy si_dpm_sw_init() owned IH src 230/231 (CG_TSS thermal
 * low->high / high->low, same ids as CI/VI); nothing else registers
 * them once the PowerPlay block replaces si_dpm, so an over-temperature
 * event would be dropped. si_irq_process() runs the driver level
 * thermal state the legacy backend used and arms the SW CTF check the
 * way smu7 does. SI has no GPIO_19 hardware CTF interrupt.
 */

static int si_get_power_profile_mode(struct pp_hwmgr *hwmgr, char *buf)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint32_t i, size = 0;

	if (!buf)
		return -EINVAL;

	phm_get_sysfs_buf(&buf, &size);

	size += sysfs_emit_at(buf, size, "%3s %14s %10s %10s %10s\n",
			      "NUM", "MODE_NAME", "ACTIVITY", "UP_HYST", "DOWN_HYST");

	for (i = 0; i < ARRAY_SIZE(data->profile); i++) {
		/* the SMC-side profiles other ASICs expose have no meaning here */
		if (i > PP_SMC_POWER_PROFILE_CUSTOM)
			break;
		size += sysfs_emit_at(buf, size, "%3u %14s %s %8u%% %10u %10u\n",
				      i, amdgpu_pp_profile_name[i],
				      i == hwmgr->power_profile_mode ? "*" : " ",
				      data->profile[i].activity,
				      data->profile[i].up_hyst,
				      data->profile[i].down_hyst);
	}

	return size;
}

static int si_set_power_profile_mode(struct pp_hwmgr *hwmgr, long *input, uint32_t size)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *ps;
	uint32_t mode;
	int ret;

	if (!input)
		return -EINVAL;

	mode = input[size];
	if (mode > PP_SMC_POWER_PROFILE_CUSTOM)
		return -EINVAL;

	if (mode == PP_SMC_POWER_PROFILE_CUSTOM) {
		if (size != 3 && size != 0)
			return -EINVAL;
		if (size == 3) {
			if (input[0] < 10 || input[0] > 300 ||
			    input[1] < 1 || input[1] > 100 ||
			    input[2] < 1 || input[2] > 100)
				return -EINVAL;
			data->profile[mode].activity = input[0];
			data->profile[mode].up_hyst = input[1];
			data->profile[mode].down_hyst = input[2];
		}
		/* the framework only ever asks for a profile out of
		 * workload_setting[], which never holds CUSTOM, so this is
		 * always a request from userspace
		 */
		data->custom_profile = true;
	} else if (data->custom_profile && size == 0) {
		/* psm_adjust_power_state_dynamic() re-asserts its workload
		 * choice on every state adjust; leave the custom profile the
		 * user asked for in place
		 */
		return 0;
	}

	if (mode == hwmgr->power_profile_mode)
		return 0;

	if (mode != PP_SMC_POWER_PROFILE_CUSTOM) {
		data->custom_profile = false;
		/* agree with the framework's own accounting, or it reverts
		 * this on the next state adjust
		 */
		hwmgr->workload_mask = 1 << hwmgr->workload_prority[mode];
	}

	hwmgr->power_profile_mode = mode;

	/* the thresholds live in the state table the SMC is running, so the
	 * driver state has to be rebuilt and uploaded for this to take
	 */
	if (!hwmgr->current_ps || !smum_is_dpm_running(hwmgr))
		return 0;
	ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps || ps->performance_level_count == 0)
		return 0;

	si_smc_lock(hwmgr);

	ret = si_restrict_performance_levels_before_switch(hwmgr);
	if (ret)
		goto out_unlock;
	ret = si_smc_halt(hwmgr);
	if (ret)
		goto resume_and_fail;

	si_forget_dpm_levels(hwmgr);

	ret = si_smc_upload_sw_state(hwmgr, ps);
	if (ret) {
		pr_err("si: failed to upload the state for profile %u\n", mode);
		goto resume_and_fail;
	}
	ret = si_smc_resume(hwmgr);
	if (ret)
		goto out_unlock;
	ret = si_set_sw_state(hwmgr);
	if (ret)
		goto out_unlock;

	/* The restrict above parked the SMC on level 0 and dropped the cached
	 * window with the halt; put back the mode the user is actually in.
	 *
	 * Best effort by design. The new profile is already in the SMC's state
	 * table at this point, so a failure here only means the window is not
	 * back where the user asked - reporting it would turn a successful
	 * pp_power_profile_mode write into an error and tell userspace to
	 * retry a change that already took.
	 */
	ret = si_restore_dpm_level_window(hwmgr);
	if (ret)
		pr_warn("si: profile %u applied, but restoring the %u level window failed (%d)\n",
			mode, hwmgr->dpm_level, ret);
	else
		ret = 0;
	goto out_unlock;

resume_and_fail:
	si_smc_resume_after_failure(hwmgr);
out_unlock:
	si_smc_unlock(hwmgr);
	return ret;
}
static int si_register_irq_handlers(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_irq_src *source;

	if (!data)
		return -EINVAL;

	source = &data->thermal_irq;
	source->funcs = &si_irq_funcs;
	/* legacy si_dpm_set_irq_funcs(): the two CG_TSS thermal interrupts
	 * are the two types of this source, so that amdgpu_irq can mask
	 * them (si_irq_set) while the source is disabled.
	 */
	source->num_types = AMDGPU_THERMAL_IRQ_LAST;

	amdgpu_irq_add_id((struct amdgpu_device *)hwmgr->adev,
			  AMDGPU_IRQ_CLIENTID_LEGACY,
			  VISLANDS30_IV_SRCID_CG_TSS_THERMAL_LOW_TO_HIGH,
			  source);
	amdgpu_irq_add_id((struct amdgpu_device *)hwmgr->adev,
			  AMDGPU_IRQ_CLIENTID_LEGACY,
			  VISLANDS30_IV_SRCID_CG_TSS_THERMAL_HIGH_TO_LOW,
			  source);
	amdgpu_irq_add_id((struct amdgpu_device *)hwmgr->adev,
			  AMDGPU_IRQ_CLIENTID_LEGACY,
			  VISLANDS30_IV_SRCID_CG_TSS_THERMAL_CTF,
			  source);
	amdgpu_irq_add_id((struct amdgpu_device *)hwmgr->adev,
			  AMDGPU_IRQ_CLIENTID_LEGACY,
			  VISLANDS30_IV_SRCID_GPIO_19,
			  source);

	return 0;
}

static int si_get_performance_level(struct pp_hwmgr *hwmgr,
				    const struct pp_hw_power_state *state,
				    PHM_PerformanceLevelDesignation designation,
				    uint32_t index, PHM_PerformanceLevel *level)
{
	const struct si_power_state *ps;
	uint32_t i;

	if (level == NULL || hwmgr == NULL || state == NULL)
		return -EINVAL;

	ps = cast_const_phw_si_power_state(state);
	if (!ps || ps->performance_level_count == 0)
		return -EINVAL;

	i = index > ps->performance_level_count - 1 ?
			ps->performance_level_count - 1 : index;

	level->coreClock = ps->performance_levels[i].sclk;
	level->memory_clock = ps->performance_levels[i].mclk;

	return 0;
}

static void si_init_gpu_metrics_v1_0(struct gpu_metrics_v1_0 *gpu_metrics)
{
	memset(gpu_metrics, 0xff, sizeof(*gpu_metrics));

	gpu_metrics->common_header.structure_size = sizeof(*gpu_metrics);
	gpu_metrics->common_header.format_revision = 1;
	gpu_metrics->common_header.content_revision = 0;

	gpu_metrics->system_clock_counter = ktime_get_boottime_ns();
}

static ssize_t si_get_gpu_metrics(struct pp_hwmgr *hwmgr, void **table)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	struct gpu_metrics_v1_0 *gpu_metrics;
	const struct si_power_state *ps = NULL;
	uint32_t pl_index = 0, sclk = 0, mclk = 0;
	uint32_t busy, inst_power, avg_power, rpm = 0, pwm = 0;
	uint16_t pcie_speed = 25;
	bool mem_ok = false;

	if (!data || !table)
		return -EINVAL;

	gpu_metrics = &data->gpu_metrics_table;
	si_init_gpu_metrics_v1_0(gpu_metrics);

	gpu_metrics->temperature_edge = (uint16_t)(si_dpm_get_temp(hwmgr) / 1000);
	gpu_metrics->temperature_hotspot = gpu_metrics->temperature_edge;
	gpu_metrics->temperature_mem = gpu_metrics->temperature_edge;

	busy = si_get_gpu_busy(hwmgr);
	gpu_metrics->average_gfx_activity = (uint16_t)busy;
	gpu_metrics->average_umc_activity =
		(uint16_t)si_ewma_mem_busy(hwmgr, &mem_ok);

	inst_power = si_firmware_gpu_power(hwmgr);
	if (!inst_power)
		inst_power = si_estimate_gpu_power(hwmgr, busy);
	if (inst_power) {
		avg_power = si_average_gpu_power(hwmgr, inst_power);
		gpu_metrics->average_socket_power = (uint16_t)DIV_ROUND_CLOSEST(avg_power, 1000);
	}

	if (hwmgr->current_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);

	if (ps && ps->performance_level_count) {
		pl_index = si_get_current_profile_index(hwmgr);
		if (pl_index >= ps->performance_level_count)
			pl_index = ps->performance_level_count - 1;

		sclk = si_get_current_sclk(hwmgr);
		if (!sclk)
			sclk = ps->performance_levels[pl_index].sclk;
		mclk = ps->performance_levels[pl_index].mclk;

		gpu_metrics->current_gfxclk = (uint16_t)(sclk / 100);
		gpu_metrics->average_gfxclk_frequency = gpu_metrics->current_gfxclk;
		gpu_metrics->current_uclk = (uint16_t)(mclk / 100);
		gpu_metrics->average_uclk_frequency = gpu_metrics->current_uclk;
		gpu_metrics->current_vclk0 = (uint16_t)(ps->vclk / 100);
		gpu_metrics->current_dclk0 = (uint16_t)(ps->dclk / 100);

		switch (ps->performance_levels[pl_index].pcie_gen) {
		case SI_PCIE_GEN3:
			pcie_speed = 80;
			break;
		case SI_PCIE_GEN2:
			pcie_speed = 50;
			break;
		case SI_PCIE_GEN1:
		default:
			pcie_speed = 25;
			break;
		}
	}

	if (si_fan_ctrl_get_fan_speed_rpm(hwmgr, &rpm) == 0)
		gpu_metrics->current_fan_speed = (uint16_t)rpm;
	else if (si_fan_ctrl_get_fan_speed_pwm(hwmgr, &pwm) == 0)
		gpu_metrics->current_fan_speed = (uint16_t)pwm;

	gpu_metrics->pcie_link_speed = pcie_speed;
	gpu_metrics->pcie_link_width =
		(uint16_t)amdgpu_get_pcie_lanes(adev);

	*table = (void *)gpu_metrics;
	return sizeof(*gpu_metrics);
}

#define SI_PP_FEATURE_SCLK_DPM_BIT		0
#define SI_PP_FEATURE_MCLK_DPM_BIT		1
#define SI_PP_FEATURE_PCIE_DPM_BIT		2
#define SI_PP_FEATURE_ULV_BIT			3
#define SI_PP_FEATURE_SCLK_DEEP_SLEEP_BIT	4
#define SI_PP_FEATURE_POWER_CONTAINMENT_BIT	5
#define SI_PP_FEATURE_CAC_BIT			6
#define SI_PP_FEATURE_DTE_BIT			7
#define SI_PP_FEATURE_SQ_RAMPING_BIT		8
#define SI_PP_FEATURE_PHASE_SHEDDING_BIT	9
#define SI_PP_FEATURE_THERMAL_PROTECTION_BIT	10
#define SI_PP_FEATURE_FAN_CONTROL_BIT		11
#define SI_PP_FEATURE_COUNT			12

static const char * const si_pp_feature_names[SI_PP_FEATURE_COUNT] = {
	[SI_PP_FEATURE_SCLK_DPM_BIT]		= "SCLK_DPM",
	[SI_PP_FEATURE_MCLK_DPM_BIT]		= "MCLK_DPM",
	[SI_PP_FEATURE_PCIE_DPM_BIT]		= "PCIE_DPM",
	[SI_PP_FEATURE_ULV_BIT]			= "ULV",
	[SI_PP_FEATURE_SCLK_DEEP_SLEEP_BIT]	= "SCLK_DEEP_SLEEP",
	[SI_PP_FEATURE_POWER_CONTAINMENT_BIT]	= "POWER_CONTAINMENT",
	[SI_PP_FEATURE_CAC_BIT]			= "CAC",
	[SI_PP_FEATURE_DTE_BIT]			= "DTE",
	[SI_PP_FEATURE_SQ_RAMPING_BIT]		= "SQ_RAMPING",
	[SI_PP_FEATURE_PHASE_SHEDDING_BIT]	= "PHASE_SHEDDING",
	[SI_PP_FEATURE_THERMAL_PROTECTION_BIT]	= "THERMAL_PROTECTION",
	[SI_PP_FEATURE_FAN_CONTROL_BIT]		= "FAN_CONTROL",
};

static uint64_t si_get_enabled_smc_features_mask(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	uint64_t mask = 0;

	if (!data)
		return 0;

	if (!data->sclk_dpm_key_disabled)
		mask |= BIT_ULL(SI_PP_FEATURE_SCLK_DPM_BIT);
	if (!data->mclk_dpm_key_disabled)
		mask |= BIT_ULL(SI_PP_FEATURE_MCLK_DPM_BIT);
	if (!data->pcie_dpm_key_disabled)
		mask |= BIT_ULL(SI_PP_FEATURE_PCIE_DPM_BIT);
	if (data->ulv.supported)
		mask |= BIT_ULL(SI_PP_FEATURE_ULV_BIT);
	if (data->sclk_deep_sleep)
		mask |= BIT_ULL(SI_PP_FEATURE_SCLK_DEEP_SLEEP_BIT);
	if (data->enable_power_containment)
		mask |= BIT_ULL(SI_PP_FEATURE_POWER_CONTAINMENT_BIT);
	if (data->enable_cac)
		mask |= BIT_ULL(SI_PP_FEATURE_CAC_BIT);
	if (data->enable_dte)
		mask |= BIT_ULL(SI_PP_FEATURE_DTE_BIT);
	if (data->enable_sq_ramping)
		mask |= BIT_ULL(SI_PP_FEATURE_SQ_RAMPING_BIT);
	if (data->vddc_phase_shed_control)
		mask |= BIT_ULL(SI_PP_FEATURE_PHASE_SHEDDING_BIT);
	if (data->thermal_protection)
		mask |= BIT_ULL(SI_PP_FEATURE_THERMAL_PROTECTION_BIT);
	if (data->fan_is_controlled_by_smc)
		mask |= BIT_ULL(SI_PP_FEATURE_FAN_CONTROL_BIT);

	return mask;
}

static int si_get_ppfeature_status(struct pp_hwmgr *hwmgr, char *buf)
{
	uint64_t features_enabled;
	int i, size = 0;

	if (!buf)
		return -EINVAL;

	phm_get_sysfs_buf(&buf, &size);
	features_enabled = si_get_enabled_smc_features_mask(hwmgr);

	size += sysfs_emit_at(buf, size, "features high: 0x%08x low: 0x%08x\n",
			      upper_32_bits(features_enabled),
			      lower_32_bits(features_enabled));
	size += sysfs_emit_at(buf, size, "%-20s %-22s %s\n",
			      "No. Feature", "BitMask", "State");

	for (i = 0; i < SI_PP_FEATURE_COUNT; i++) {
		size += sysfs_emit_at(buf, size, "%2d. %-16s 0x%016llx %-6s\n",
				      i, si_pp_feature_names[i],
				      1ULL << i,
				      (features_enabled & BIT_ULL(i)) ?
				      "enabled" : "disabled");
	}

	return size;
}

static int si_set_ppfeature_status(struct pp_hwmgr *hwmgr, uint64_t new_mask)
{
	struct si_hwmgr *data = hwmgr->backend;
	const struct si_power_state *ps = NULL;
	uint64_t cur_mask, diff;
	int ret = 0;

	if (!data)
		return -EINVAL;
	if (new_mask & ~GENMASK_ULL(SI_PP_FEATURE_COUNT - 1, 0))
		return -EINVAL;

	cur_mask = si_get_enabled_smc_features_mask(hwmgr);
	diff = cur_mask ^ new_mask;
	if (!diff)
		return 0;

	if (hwmgr->current_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);

	si_smc_lock(hwmgr);

	if (diff & BIT_ULL(SI_PP_FEATURE_SCLK_DPM_BIT)) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_SCLK_DPM_BIT));

		data->sclk_dpm_key_disabled = !en;
		if (smum_is_dpm_running(hwmgr))
			si_enable_sclk_control(hwmgr, en);
	}
	if (diff & BIT_ULL(SI_PP_FEATURE_MCLK_DPM_BIT)) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_MCLK_DPM_BIT));

		data->mclk_dpm_key_disabled = !en;
		if (smum_is_dpm_running(hwmgr))
			ret = si_enable_mclk_control(hwmgr, en);
	}
	if (diff & BIT_ULL(SI_PP_FEATURE_PCIE_DPM_BIT))
		data->pcie_dpm_key_disabled =
			!(new_mask & BIT_ULL(SI_PP_FEATURE_PCIE_DPM_BIT));

	if (diff & BIT_ULL(SI_PP_FEATURE_ULV_BIT)) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_ULV_BIT));

		data->ulv.supported = en && (data->ulv.pl.vddc != 0);
		if (!data->ulv.supported && smum_is_dpm_running(hwmgr))
			si_disable_ulv(hwmgr);
	}
	if (diff & BIT_ULL(SI_PP_FEATURE_SCLK_DEEP_SLEEP_BIT)) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_SCLK_DEEP_SLEEP_BIT));

		data->sclk_deep_sleep = en;
		/* SCLK deep sleep registers (MISC_CLK_CNTL and CG_SPLL_AUTOSCALE_CNTL)
		 * are static PLL/clock configurations initialized at DPM startup.
		 * Rewriting them dynamically at runtime while the SPLL and SMC are active
		 * glitches the clock gating block.
		 */
	}
	if ((diff & BIT_ULL(SI_PP_FEATURE_POWER_CONTAINMENT_BIT)) && ps) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_POWER_CONTAINMENT_BIT));
		bool prev = data->enable_power_containment;
		int r = 0;

		/* si_enable_power_containment() only talks to the SMC while
		 * data->enable_power_containment is set, so arm it for the
		 * call and restore/commit the new value from the result.
		 */
		data->enable_power_containment = true;
		if (smum_is_dpm_running(hwmgr))
			r = si_enable_power_containment(hwmgr, ps, en);
		if (!r)
			data->enable_power_containment = en;
		else {
			data->enable_power_containment = prev;
			if (!ret)
				ret = r;
		}
	}
	if ((diff & BIT_ULL(SI_PP_FEATURE_CAC_BIT)) && ps) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_CAC_BIT));
		bool prev = data->enable_cac;
		int r = 0;

		/* Same arming trick as power containment above. */
		data->enable_cac = true;
		if (smum_is_dpm_running(hwmgr))
			r = si_enable_smc_cac(hwmgr, ps, en);
		if (!r)
			data->enable_cac = en;
		else {
			data->enable_cac = prev;
			if (!ret)
				ret = r;
		}
	}
	if (diff & BIT_ULL(SI_PP_FEATURE_DTE_BIT)) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_DTE_BIT));
		int r = 0;

		if (smum_is_dpm_running(hwmgr))
			r = si_send_msg(hwmgr, en ? PPSMC_MSG_EnableDTE :
						    PPSMC_MSG_DisableDTE);
		if (!r)
			data->enable_dte = en;
		else if (!ret)
			ret = r;
	}
	if (diff & BIT_ULL(SI_PP_FEATURE_SQ_RAMPING_BIT)) {
		bool en = !!(new_mask & BIT_ULL(SI_PP_FEATURE_SQ_RAMPING_BIT));

		data->enable_sq_ramping = en;
		if (en)
			phm_cap_set(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_SQRamping);
		else
			phm_cap_unset(hwmgr->platform_descriptor.platformCaps, PHM_PlatformCaps_SQRamping);
	}

	si_smc_unlock(hwmgr);
	return ret;
}

static int si_get_clock_by_type(struct pp_hwmgr *hwmgr,
				enum amd_pp_clock_type type,
				struct amd_pp_clocks *clocks)
{
	const struct si_power_state *ps = NULL;
	uint32_t i;

	if (!hwmgr || !clocks)
		return -EINVAL;

	if (hwmgr->current_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps && hwmgr->request_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->request_ps->hardware);
	if (!ps || ps->performance_level_count == 0)
		return -EINVAL;

	switch (type) {
	case amd_pp_sys_clock:
		clocks->count = min_t(uint32_t, ps->performance_level_count,
				      MAX_NUM_CLOCKS);
		for (i = 0; i < clocks->count; i++)
			clocks->clock[i] = ps->performance_levels[i].sclk * 10;
		break;
	case amd_pp_mem_clock:
		clocks->count = min_t(uint32_t, ps->performance_level_count,
				      MAX_NUM_CLOCKS);
		for (i = 0; i < clocks->count; i++)
			clocks->clock[i] = ps->performance_levels[i].mclk * 10;
		break;
	case amd_pp_disp_clock:
		clocks->count = 1;
		clocks->clock[0] = hwmgr->display_config->display_clk ?
			hwmgr->display_config->display_clk * 10 : 600000;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int si_get_clock_by_type_with_voltage(struct pp_hwmgr *hwmgr,
					     enum amd_pp_clock_type type,
					     struct pp_clock_levels_with_voltage *clocks)
{
	const struct si_power_state *ps = NULL;
	uint32_t i;

	if (!hwmgr || !clocks)
		return -EINVAL;

	if (hwmgr->current_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps && hwmgr->request_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->request_ps->hardware);
	if (!ps || ps->performance_level_count == 0)
		return -EINVAL;

	clocks->num_levels = min_t(uint32_t, ps->performance_level_count,
				   PP_MAX_CLOCK_LEVELS);
	for (i = 0; i < clocks->num_levels; i++) {
		if (type == amd_pp_sys_clock) {
			clocks->data[i].clocks_in_khz =
				ps->performance_levels[i].sclk * 10;
			clocks->data[i].voltage_in_mv =
				ps->performance_levels[i].vddc;
		} else if (type == amd_pp_mem_clock) {
			clocks->data[i].clocks_in_khz =
				ps->performance_levels[i].mclk * 10;
			clocks->data[i].voltage_in_mv =
				ps->performance_levels[i].vddci;
		} else {
			return -EINVAL;
		}
	}

	return 0;
}

static int si_get_max_high_clocks(struct pp_hwmgr *hwmgr,
				  struct amd_pp_simple_clock_info *clocks)
{
	if (!hwmgr || !clocks)
		return -EINVAL;

	clocks->engine_max_clock =
		hwmgr->dyn_state.max_clock_voltage_on_ac.sclk;
	clocks->memory_max_clock =
		hwmgr->dyn_state.max_clock_voltage_on_ac.mclk;
	return 0;
}

static int si_get_current_shallow_sleep_clocks(struct pp_hwmgr *hwmgr,
					       const struct pp_hw_power_state *state,
					       struct pp_clock_info *clock_info)
{
	const struct si_power_state *ps;

	if (!hwmgr || !state || !clock_info)
		return -EINVAL;

	ps = cast_const_phw_si_power_state(state);
	if (!ps || ps->performance_level_count == 0)
		return -EINVAL;

	/* SI shallow sleep runs the SPLL at /8 .. /2 of the level clock
	 * (mmMISC_CLK_CNTL DEEP_SLEEP_CLK_SEL, see si_program_ds_registers).
	 */
	clock_info->min_eng_clk = ps->performance_levels[0].sclk / 8;
	clock_info->max_eng_clk = ps->performance_levels[0].sclk / 2;
	return 0;
}

static int si_power_off_asic(struct pp_hwmgr *hwmgr)
{
	return si_disable_dpm_tasks(hwmgr);
}

static int si_update_clock_gatings(struct pp_hwmgr *hwmgr,
				   const uint32_t *msg_id)
{
	struct amdgpu_device *adev = hwmgr->adev;
	enum amd_clockgating_state cg_state;
	enum amd_ip_block_type block_type;
	uint32_t group, block;

	if (!msg_id)
		return -EINVAL;

	cg_state = ((*msg_id & PP_STATE_MASK) &
		    (PP_STATE_CG | PP_STATE_LS)) ?
		AMD_CG_STATE_GATE : AMD_CG_STATE_UNGATE;
	group = (*msg_id & PP_GROUP_MASK) >> PP_GROUP_SHIFT;
	block = (*msg_id & PP_BLOCK_MASK) >> PP_BLOCK_SHIFT;

	switch (group) {
	case PP_GROUP_GFX:
		block_type = AMD_IP_BLOCK_TYPE_GFX;
		break;
	case PP_GROUP_SYS:
		switch (block) {
		case PP_BLOCK_SYS_SDMA:
			block_type = AMD_IP_BLOCK_TYPE_SDMA;
			break;
		case PP_BLOCK_SYS_MC:
			block_type = AMD_IP_BLOCK_TYPE_GMC;
			break;
		case PP_BLOCK_SYS_BIF:
		case PP_BLOCK_SYS_HDP:
		case PP_BLOCK_SYS_ROM:
		case PP_BLOCK_SYS_DRM:
			block_type = AMD_IP_BLOCK_TYPE_COMMON;
			break;
		default:
			return 0;
		}
		break;
	default:
		return 0;
	}

	return amdgpu_device_ip_set_clockgating_state(adev, block_type,
						      cg_state);
}

static int si_disable_clock_power_gating(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;

	amdgpu_device_ip_set_clockgating_state(adev, AMD_IP_BLOCK_TYPE_GFX,
					       AMD_CG_STATE_UNGATE);
	amdgpu_device_ip_set_clockgating_state(adev, AMD_IP_BLOCK_TYPE_SDMA,
					       AMD_CG_STATE_UNGATE);
	amdgpu_device_ip_set_clockgating_state(adev, AMD_IP_BLOCK_TYPE_GMC,
					       AMD_CG_STATE_UNGATE);
	return 0;
}

/* ---- GPU hang snapshot ---- */

/* What the SMC and the memory controller were doing when a ring timed
 * out: which DPM level the SMC was in (and heading for), whether it is
 * still executing (PC samples) or stuck on a message, which MC arbiter
 * set and MPLL settings are live, and the display gap / stutter state it
 * synchronises MCLK switches against. Read before the reset clobbers it.
 */
#define SI_DPG_PIPE_STUTTER_CONTROL	0x1B35	/* dce_6_0_d.h, crtc 0 */

/* engine and memory controller status, to see which block a stalled ring is
 * stuck in (offsets from gfx_6_0_d.h / oss_1_0_d.h, kept local so this file
 * does not pull in a second big register header)
 */
#define SI_GRBM_STATUS			0x2004
#define SI_GRBM_STATUS2			0x2002
#define SI_SRBM_STATUS			0x0394
#define SI_CP_STAT			0x21A0
#define SI_CP_BUSY_STAT			0x219F
#define SI_CP_STALLED_STAT1		0x219D
#define SI_CP_STALLED_STAT2		0x219E
#define SI_CP_STALLED_STAT3		0x219C

static const struct {
	const char *name;
	uint32_t reg;
} si_hang_regs[] = {
	{ "TARGET_AND_CURRENT_PROFILE_INDEX", mmTARGET_AND_CURRENT_PROFILE_INDEX },
	{ "GENERAL_PWRMGT",		mmGENERAL_PWRMGT },
	{ "SCLK_PWRMGT_CNTL",		mmSCLK_PWRMGT_CNTL },
	{ "CG_SPLL_FUNC_CNTL",		mmCG_SPLL_FUNC_CNTL },
	{ "CG_SPLL_FUNC_CNTL_3",	mmCG_SPLL_FUNC_CNTL_3 },
	{ "MCLK_PWRMGT_CNTL",		mmMCLK_PWRMGT_CNTL },
	{ "MPLL_FUNC_CNTL",		mmMPLL_FUNC_CNTL },
	{ "MPLL_FUNC_CNTL_1",		mmMPLL_FUNC_CNTL_1 },
	{ "MC_ARB_CG",			mmMC_ARB_CG },
	{ "MC_ARB_DRAM_TIMING",		mmMC_ARB_DRAM_TIMING },
	{ "MC_ARB_DRAM_TIMING_1",	mmMC_ARB_DRAM_TIMING_1 },
	{ "MC_ARB_DRAM_TIMING_2",	SI_MC_ARB_DRAM_TIMING_2 },
	{ "MC_ARB_DRAM_TIMING_3",	SI_MC_ARB_DRAM_TIMING_3 },
	{ "MC_ARB_BURST_TIME",		mmMC_ARB_BURST_TIME },
	{ "MC_SEQ_STATUS_M",		mmMC_SEQ_STATUS_M },
	{ "MC_SEQ_CG",			mmMC_SEQ_CG },
	{ "MC_SEQ_MISC0",		mmMC_SEQ_MISC0 },
	{ "CG_DISPLAY_GAP_CNTL",	mmCG_DISPLAY_GAP_CNTL },
	{ "DPG_PIPE_STUTTER_CONTROL",	SI_DPG_PIPE_STUTTER_CONTROL },
	{ "SMC_MESSAGE_0",		mmSMC_MESSAGE_0 },
	{ "SMC_RESP_0",			mmSMC_RESP_0 },
	{ "GRBM_STATUS",		SI_GRBM_STATUS },
	{ "GRBM_STATUS2",		SI_GRBM_STATUS2 },
	{ "SRBM_STATUS",		SI_SRBM_STATUS },
	{ "CP_STAT",			SI_CP_STAT },
	{ "CP_BUSY_STAT",		SI_CP_BUSY_STAT },
	{ "CP_STALLED_STAT1",		SI_CP_STALLED_STAT1 },
	{ "CP_STALLED_STAT2",		SI_CP_STALLED_STAT2 },
	{ "CP_STALLED_STAT3",		SI_CP_STALLED_STAT3 },
	{ "VM_L2_STATUS",		mmVM_L2_STATUS },
};

static uint32_t si_snap_reg(const struct si_state_snapshot *s, uint32_t reg)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(si_hang_regs); i++)
		if (si_hang_regs[i].reg == reg)
			return s->regs[i];
	return 0;
}

static void si_capture_state(struct pp_hwmgr *hwmgr, struct si_state_snapshot *s)
{
	int i;

	BUILD_BUG_ON(ARRAY_SIZE(si_hang_regs) > SI_HANG_SNAPSHOT_MAX_REGS);
	memset(s, 0, sizeof(*s));
	for (i = 0; i < ARRAY_SIZE(si_hang_regs); i++)
		s->regs[i] = si_rreg(hwmgr, si_hang_regs[i].reg);
	for (i = 0; i < SI_HANG_SNAPSHOT_PC_SAMPLES; i++) {
		s->smc_pc[i] = si_rreg_smc(hwmgr, ixSMC_PC_C);
		udelay(20);
	}
}

static void si_print_levels(struct pp_hwmgr *hwmgr, struct drm_printer *p,
			    const char *tag)
{
	const struct si_power_state *ps = NULL;
	int i;

	if (hwmgr->current_ps)
		ps = cast_const_phw_si_power_state(&hwmgr->current_ps->hardware);
	if (!ps)
		return;

	for (i = 0; i < ps->performance_level_count; i++)
		drm_printf(p, "si %s: uploaded level %d: sclk %u mclk %u vddc %u vddci %u\n",
			   tag, i, ps->performance_levels[i].sclk / 100,
			   ps->performance_levels[i].mclk / 100,
			   ps->performance_levels[i].vddc,
			   ps->performance_levels[i].vddci);
}

static void si_print_snapshot(struct pp_hwmgr *hwmgr, struct drm_printer *p,
			      const struct si_state_snapshot *s, const char *tag)
{
	char pc[SI_HANG_SNAPSHOT_PC_SAMPLES * 9 + 1];
	uint32_t idx = si_snap_reg(s, mmTARGET_AND_CURRENT_PROFILE_INDEX);
	uint32_t arb = si_snap_reg(s, mmMC_ARB_CG);
	int i, len = 0;

	drm_printf(p, "si %s: SMC level current %u, target field 0x%x (raw 0x%08x)\n", tag,
		   (uint32_t)((idx & TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX_MASK) >>
			      TARGET_AND_CURRENT_PROFILE_INDEX__CURRENT_STATE_INDEX__SHIFT),
		   idx & 0xf, idx);
	for (i = 0; i < ARRAY_SIZE(si_hang_regs); i++)
		drm_printf(p, "si %s: %-32s 0x%08x\n", tag,
			   si_hang_regs[i].name, s->regs[i]);
	drm_printf(p, "si %s: MC arbiter set req 0x%02x resp 0x%02x (0x0a = F0 ... 0x0d = F3)\n", tag,
		   (uint32_t)((arb & MC_ARB_CG__CG_ARB_REQ_MASK) >> MC_ARB_CG__CG_ARB_REQ__SHIFT),
		   (uint32_t)((arb & MC_ARB_CG__CG_ARB_RESP_MASK) >> MC_ARB_CG__CG_ARB_RESP__SHIFT));
	for (i = 0; i < SI_HANG_SNAPSHOT_PC_SAMPLES; i++)
		len += scnprintf(pc + len, sizeof(pc) - len, " %08x", s->smc_pc[i]);
	drm_printf(p, "si %s: SMC PC samples (20 us apart):%s\n", tag, pc);
	si_print_levels(hwmgr, p, tag);
}

static void si_dump_state(struct pp_hwmgr *hwmgr)
{
	struct si_hwmgr *data = hwmgr->backend;
	struct amdgpu_device *adev = hwmgr->adev;
	struct drm_printer p = drm_info_printer(adev->dev);

	if (!data)
		return;

	si_capture_state(hwmgr, &data->hang.snap);
	data->hang.valid = true;

	/* also to dmesg: the capture scripts keep that even when the
	 * devcoredump is not collected
	 */
	si_print_snapshot(hwmgr, &p, &data->hang.snap, "hang");
}

static void si_print_state(struct pp_hwmgr *hwmgr, struct drm_printer *p)
{
	struct si_hwmgr *data = hwmgr->backend;

	if (!data || !data->hang.valid)
		return;
	drm_printf(p, "\nSI power management at hang\n");
	si_print_snapshot(hwmgr, p, &data->hang.snap, "hang");
}

/* ---- BACO (Bus Advanced Clock Off) ----
 *
 * Oland's ULP path: with the link in L1 and nothing depending on the GPU,
 * firmware helps hold the PLLs/postmasters so the whole GPU can power off
 * until something addresses it again (runtime pm) or a full reset is
 * requested (reset_method=baco).
 *
 * The SI generation is driven by its own Windows engine: the Oland
 * path in amdkmdag.sys is PhwSIslands (..\..\..\hwmgr\sislands\
 * baco_sislands.c), not the PhwCIslands (Bonaire) engine the ci_baco.c
 * tables were taken from.  The two differ in register space (smu_6
 * GPIOPAD instead of smu_7_0_1; direct-MMIO SPLL/UPLL instead of the
 * GCK_SMC_IND window), in the BACO_CNTL.BACO_HANG_PROTECTION_EN
 * handshake that replaces CI's GCK index 0xC0300024 step, in the UPLL
 * /VCEPLL shutdown phases CI lacks, and in a 1ms pause inside the exit
 * table.  si_baco.c carries the Oland engine's tables instead.
 *
 * The command execution machinery (baco_program_registers) does plain
 * MMIO R/W, which is what the Windows Oland path does too (no SMC
 * message involved, unlike Tonga+).
 */
static int si_get_asic_baco_state(struct pp_hwmgr *hwmgr,
				  enum BACO_STATE *state)
{
	return smu7_baco_get_state(hwmgr, state);
}

static int si_set_asic_baco_state(struct pp_hwmgr *hwmgr,
				  enum BACO_STATE state)
{
	struct amdgpu_device *adev = hwmgr->adev;
	enum BACO_STATE cur_state;
	int r;

	r = smu7_baco_get_state(hwmgr, &cur_state);
	if (r) {
		dev_err(adev->dev, "si: BACO state read failed: %d\n", r);
		return r;
	}

	dev_info(adev->dev, "si: BACO request %d, current %d\n",
		 state, cur_state);

	if (cur_state == state) {
		dev_info(adev->dev, "si: BACO already %s, skipping\n",
			 state == BACO_STATE_IN ? "entered" : "exited");
		return 0;
	}

	if (adev->family != AMDGPU_FAMILY_SI)
		/* the tables below hit the Southern Islands register
		 * map (smu_6_0, gmc_6_0, dce_6_0, mmBACO_CNTL);
		 * doing this by hand on other dies risks a dead GPU
		 * instead of a mild power bug, so refuse. */
		return -EINVAL;

	if (state == BACO_STATE_IN && si_smc_is_running(hwmgr)) {
		si_smc_lock(hwmgr);
		r = si_restrict_performance_levels_before_switch(hwmgr);
		if (r) {
			dev_err(adev->dev, "si: failed to restrict performance levels before BACO: %d\n", r);
			si_smc_unlock(hwmgr);
			return r;
		}

		r = si_smc_halt(hwmgr);
		if (r) {
			dev_err(adev->dev, "si: failed to halt SMC before BACO: %d\n", r);
			si_smc_unlock(hwmgr);
			return r;
		}

		r = si_smc_upload_baco_state(hwmgr);
		if (r) {
			dev_err(adev->dev, "si: failed to upload BACO state: %d\n", r);
			si_smc_resume_after_failure(hwmgr);
			si_smc_unlock(hwmgr);
			return r;
		}

		r = si_smc_resume(hwmgr);
		if (r) {
			dev_err(adev->dev, "si: failed to resume SMC after BACO upload: %d\n", r);
			si_smc_unlock(hwmgr);
			return r;
		}

		r = si_switch_to_initial_state(hwmgr);
		if (r) {
			dev_err(adev->dev, "si: failed to switch to initial state for BACO: %d\n", r);
			si_smc_unlock(hwmgr);
			return r;
		}
		si_smc_unlock(hwmgr);
	}

	r = si_baco_set_state(hwmgr, state);

	if (!r) {
		dev_info(adev->dev, "si: BACO %s\n",
			 state == BACO_STATE_IN ? "entered" : "exited");
		if (state == BACO_STATE_OUT && si_smc_is_running(hwmgr))
			si_restore_dpm_level_window(hwmgr);
	} else {
		dev_err(adev->dev, "si: BACO %s failed: %d\n",
			state == BACO_STATE_IN ? "entry" : "exit", r);
		if (state == BACO_STATE_IN && si_smc_is_running(hwmgr))
			si_restore_dpm_level_window(hwmgr);
	}

	return r;
}

static int si_get_bamaco_support(struct pp_hwmgr *hwmgr)
{
	struct amdgpu_device *adev = hwmgr->adev;
	uint32_t reg;

	if (adev->asic_type != CHIP_OLAND)
		return 0;

	/* Windows OEM quirk for Oland 0x6611 rev 0x87: always reports BACO capability */
	if (adev->pdev->device == 0x6611 && adev->pdev->revision == 0x87)
		return BACO_SUPPORT;

	/* Windows PhwSIslands_IsHwBACOPresent(): bit 0x20 of BIF dword
	 * index 0x14d7 is the firmware-reported "BACO capable" flag
	 * (asserts "Chip is not BACO Capable part." otherwise). That
	 * register is not listed in the bif headers, so keep the
	 * numeric dword index (MMIO 0x535c).
	 */
	reg = RREG32(0x14d7);

	return (reg & 0x20) ? BACO_SUPPORT : 0;
}

static const struct pp_hwmgr_func si_hwmgr_funcs = {
	.dump_state = si_dump_state,
	.print_state = si_print_state,
	.backend_init = si_hwmgr_backend_init,
	.backend_fini = si_hwmgr_backend_fini,
	.asic_setup = si_setup_asic_task,
	.dynamic_state_management_enable = si_enable_dpm_tasks,
	.dynamic_state_management_disable = si_disable_dpm_tasks,
	.power_off_asic = si_power_off_asic,
	.update_clock_gatings = si_update_clock_gatings,
	.disable_clock_power_gating = si_disable_clock_power_gating,
	.get_power_state_size = si_get_power_state_size,
	.get_num_of_pp_table_entries = si_get_num_of_pp_table_entries,
	.get_pp_table_entry = si_get_pp_table_entry,
	.patch_boot_state = si_patch_boot_state,
	.apply_state_adjust_rules = si_apply_state_adjust_rules,
	.power_state_set = si_set_power_state_tasks,
	.check_states_equal = si_check_states_equal,
	.check_smc_update_required_for_display_configuration =
		si_check_smc_update_required_for_display_configuration,
	.display_config_changed = si_program_display_gap,
	.force_dpm_level = si_force_dpm_level,
	.force_clock_level = si_force_clock_level,
	.get_sclk = si_dpm_get_sclk,
	.get_mclk = si_dpm_get_mclk,
	.get_performance_level = si_get_performance_level,
	.get_clock_by_type = si_get_clock_by_type,
	.get_clock_by_type_with_voltage = si_get_clock_by_type_with_voltage,
	.get_max_high_clocks = si_get_max_high_clocks,
	.get_current_shallow_sleep_clocks = si_get_current_shallow_sleep_clocks,
	.powergate_uvd = si_powergate_uvd,
	.powergate_vce = si_powergate_vce,
	.get_sclk_od = si_get_sclk_od,
	.set_sclk_od = si_set_sclk_od,
	.get_mclk_od = si_get_mclk_od,
	.set_mclk_od = si_set_mclk_od,
	.read_sensor = si_read_sensor,
	.print_clock_levels = si_print_clock_levels,
	.emit_clock_levels = si_emit_clock_levels,
	.odn_edit_dpm_table = si_odn_edit_dpm_table,
	.set_power_limit = si_set_power_limit,
	.start_thermal_controller = si_start_thermal_controller,
	.stop_thermal_controller = si_thermal_stop_thermal_controller,
	.uninitialize_thermal_controller = si_uninitialize_thermal_controller,
	.disable_smc_firmware_ctf = si_thermal_disable_alert,
	.set_max_fan_pwm_output = si_set_max_fan_pwm_output,
	.set_max_fan_rpm_output = si_set_max_fan_rpm_output,
	.get_power_profile_mode = si_get_power_profile_mode,
	.set_power_profile_mode = si_set_power_profile_mode,
	.get_bamaco_support = si_get_bamaco_support,
	.set_asic_baco_state = si_set_asic_baco_state,
	.get_asic_baco_state = si_get_asic_baco_state,
	.get_thermal_temperature_range = si_get_thermal_temperature_range,
	.get_fan_speed_info = si_fan_ctrl_get_fan_speed_info,
	.get_fan_speed_pwm = si_fan_ctrl_get_fan_speed_pwm,
	.set_fan_speed_pwm = si_fan_ctrl_set_fan_speed_pwm,
	.get_fan_speed_rpm = si_fan_ctrl_get_fan_speed_rpm,
	.set_fan_speed_rpm = si_fan_ctrl_set_fan_speed_rpm,
	.reset_fan_speed_to_default = si_fan_ctrl_reset_fan_speed_to_default,
	.set_fan_control_mode = si_set_fan_control_mode,
	.get_fan_control_mode = si_get_fan_control_mode,
	.register_irq_handlers = si_register_irq_handlers,
	.get_ppfeature_status = si_get_ppfeature_status,
	.set_ppfeature_status = si_set_ppfeature_status,
	.get_gpu_metrics = si_get_gpu_metrics,
	.notify_ac_dc = si_notify_ac_dc,
	.print_power_state = si_print_power_state,
	.debugfs_print_current_performance_level =
		si_debugfs_print_current_performance_level,
};

int si_init_function_pointers(struct pp_hwmgr *hwmgr)
{
	hwmgr->hwmgr_func = &si_hwmgr_funcs;
	/* SI VBIOS uses the legacy PPLIB layout like CI Bonaire (V0). */
	hwmgr->pptable_func = &pptable_funcs;
	return 0;
}

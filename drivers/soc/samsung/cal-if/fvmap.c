#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/debugfs.h>
#include <linux/uaccess.h>
#include <linux/kobject.h>
#include <linux/math64.h>
#include <soc/samsung/cal-if.h>

#include "fvmap.h"
#include "cmucal.h"
#include "vclk.h"
#include "ra.h"

#define FVMAP_SIZE		(SZ_8K)
#define STEP_UV			(6250)
#define EXYNOS3830_FIN_KHZ	(26000ULL)
#define XLWNX_OC_MAX_DOMAINS	(16)

bool xlwnx_oc_enabled = true;
static int __init xlwnx_oc_setup(char *str)
{
	int val;

	if (get_option(&str, &val))
		xlwnx_oc_enabled = !!val;
	return 0;
}
early_param("xlwnx_oc", xlwnx_oc_setup);

static char xlwnx_oc_status_buf[4096];
static size_t xlwnx_oc_status_len;

static ssize_t xlwnx_oc_status_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	if (!xlwnx_oc_status_len)
		return snprintf(buf, PAGE_SIZE, "uninitialized\n");
	return scnprintf(buf, PAGE_SIZE, "%s", xlwnx_oc_status_buf);
}

static struct kobj_attribute xlwnx_oc_status_attr =
	__ATTR(status, 0444, xlwnx_oc_status_show, NULL);

static struct attribute *xlwnx_oc_attrs[] = {
	&xlwnx_oc_status_attr.attr,
	NULL,
};

static const struct attribute_group xlwnx_oc_group = {
	.attrs = xlwnx_oc_attrs,
};

static void xlwnx_oc_log(const char *fmt, ...)
{
	va_list args;
	size_t rem;

	if (xlwnx_oc_status_len >= sizeof(xlwnx_oc_status_buf) - 1)
		return;
	rem = sizeof(xlwnx_oc_status_buf) - xlwnx_oc_status_len;
	va_start(args, fmt);
	xlwnx_oc_status_len += vscnprintf(xlwnx_oc_status_buf + xlwnx_oc_status_len,
					  rem, fmt, args);
	va_end(args);
}

static void xlwnx_try_oc_domain(void __iomem *sram_base,
				struct fvmap_header *hdr,
				struct vclk *vclk,
				struct rate_volt_header *old)
{
	unsigned int target_khz = 0, volt_bump_uv = 0, volt_cap_uv = 0;
	unsigned int top, stock_rate, stock_volt, num_lv;
	unsigned int pms, stock_p, stock_m, stock_s;
	unsigned int m_mask, p_mask, s_mask, max_m;
	unsigned int best_div = 0, best_err = UINT_MAX, new_m, new_pms;
	unsigned long long calc_khz, new_khz;
	unsigned int new_volt;
	struct clocks *clks;
	struct pll_header *plls;
	struct cmucal_clk *clk;
	struct cmucal_pll *pll;
	unsigned int div;

	if (!hdr || !vclk || !old || hdr->num_of_lv == 0)
		return;

	num_lv = hdr->num_of_lv;
	top = (old->table[0].rate >= old->table[num_lv - 1].rate) ? 0 : (num_lv - 1);
	stock_rate = old->table[top].rate;
	stock_volt = old->table[top].volt;

	if (vclk->margin_id == MARGIN_LIT || vclk->margin_id == MARGIN_BIG) {
		target_khz = 2210000;
		volt_bump_uv = 62500;
		volt_cap_uv = 1150000;
	} else if (vclk->margin_id == MARGIN_G3D) {
		target_khz = 1105000;
		volt_bump_uv = 56250;
		volt_cap_uv = 1100000;
	}

	if (!target_khz) {
		xlwnx_oc_log("%s: stock top=%u kHz (%u uV) [unchanged]\n",
			     vclk->name ? vclk->name : "?", stock_rate, stock_volt);
		return;
	}

	if (!xlwnx_oc_enabled) {
		xlwnx_oc_log("%s: stock top=%u kHz (%u uV) [xlwnx_oc=0]\n",
			     vclk->name ? vclk->name : "?", stock_rate, stock_volt);
		return;
	}

	if (stock_rate >= target_khz) {
		/* Samsung's sram_fvmap already carries higher factory OPP(s); unlock vclk ceiling. */
		unsigned int cap_khz = (vclk->margin_id == MARGIN_G3D) ? 1196000 : 2210000;
		unsigned int unlock_khz = (stock_rate <= cap_khz) ? stock_rate : cap_khz;

		if (vclk->max_freq < unlock_khz) {
			pr_info("xlwnx_oc: unlock %s vclk->max_freq %u -> %u kHz (fvmap top=%u kHz, %u uV)\n",
				vclk->name ? vclk->name : "?", vclk->max_freq,
				unlock_khz, stock_rate, stock_volt);
			xlwnx_oc_log("%s: UNLOCKED %u -> %u kHz (fvmap top=%u kHz, %u uV)\n",
				     vclk->name ? vclk->name : "?", vclk->max_freq,
				     unlock_khz, stock_rate, stock_volt);
			vclk->max_freq = unlock_khz;
		} else {
			xlwnx_oc_log("%s: top=%u kHz (%u uV) [vclk max=%u kHz]\n",
				     vclk->name ? vclk->name : "?", stock_rate,
				     stock_volt, vclk->max_freq);
		}
		return;
	}

	if (hdr->num_of_pll < 1 || !vclk->list || !IS_PLL(vclk->list[0])) {
		xlwnx_oc_log("%s: stock top=%u kHz [skip: no PLL node]\n",
			     vclk->name ? vclk->name : "?", stock_rate);
		return;
	}

	clk = cmucal_get_node(vclk->list[0]);
	if (!clk) {
		xlwnx_oc_log("%s: stock top=%u kHz [skip: null cmucal node]\n",
			     vclk->name ? vclk->name : "?", stock_rate);
		return;
	}

	pll = to_pll_clk(clk);
	if (!pll->m_width || !pll->p_width) {
		xlwnx_oc_log("%s: stock top=%u kHz [skip: zero PMS width]\n",
			     vclk->name ? vclk->name : "?", stock_rate);
		return;
	}

	clks = sram_base + hdr->o_members;
	plls = sram_base + clks->addr[0];
	pms = plls->pms[top];

	m_mask = ((1U << pll->m_width) - 1U) << pll->m_shift;
	p_mask = ((1U << pll->p_width) - 1U) << pll->p_shift;
	s_mask = pll->s_width ? (((1U << pll->s_width) - 1U) << pll->s_shift) : 0;

	stock_m = (pms & m_mask) >> pll->m_shift;
	stock_p = (pms & p_mask) >> pll->p_shift;
	stock_s = s_mask ? ((pms & s_mask) >> pll->s_shift) : 0;

	if (!stock_p || !stock_m || stock_s > 6) {
		xlwnx_oc_log("%s: stock top=%u kHz pms=0x%x (p=%u m=%u s=%u) [skip: bad PMS]\n",
			     vclk->name ? vclk->name : "?", stock_rate, pms,
			     stock_p, stock_m, stock_s);
		return;
	}

	calc_khz = div64_u64(EXYNOS3830_FIN_KHZ * (unsigned long long)stock_m,
			     (unsigned long long)stock_p << stock_s);

	for (div = 1; div <= 8; div++) {
		unsigned long long dkhz = div64_u64(calc_khz, div);
		unsigned int err = (dkhz > stock_rate) ? (dkhz - stock_rate) : (stock_rate - dkhz);

		if (err < best_err) {
			best_err = err;
			best_div = div;
		}
	}

	/* Require PLL math to match stock frequency within 2% before touching SRAM. */
	if (!best_div || best_err > (stock_rate / 50U)) {
		xlwnx_oc_log("%s: stock=%u kHz calc=%llu kHz pms=0x%x (p=%u m=%u s=%u) [skip: mismatch]\n",
			     vclk->name ? vclk->name : "?", stock_rate, calc_khz, pms,
			     stock_p, stock_m, stock_s);
		return;
	}

	max_m = (1U << pll->m_width) - 1U;
	new_m = (unsigned int)div64_u64((unsigned long long)target_khz * stock_p * best_div * (1ULL << stock_s),
					EXYNOS3830_FIN_KHZ);
	if (new_m <= stock_m || new_m > max_m) {
		xlwnx_oc_log("%s: stock=%u kHz new_m=%u out of range (%u..%u) [skip]\n",
			     vclk->name ? vclk->name : "?", stock_rate, new_m, stock_m + 1, max_m);
		return;
	}

	new_khz = div64_u64(EXYNOS3830_FIN_KHZ * (unsigned long long)new_m,
			    ((unsigned long long)stock_p << stock_s) * best_div);
	if (new_khz <= stock_rate || new_khz > (unsigned long long)(target_khz + 26000U)) {
		xlwnx_oc_log("%s: stock=%u kHz new_khz=%llu out of bounds [skip]\n",
			     vclk->name ? vclk->name : "?", stock_rate, new_khz);
		return;
	}

	new_volt = rounddown(stock_volt + volt_bump_uv, STEP_UV);
	if (new_volt > volt_cap_uv)
		new_volt = rounddown(volt_cap_uv, STEP_UV);

	new_pms = (pms & ~m_mask) | ((new_m << pll->m_shift) & m_mask);
	plls->pms[top] = new_pms;
	old->table[top].rate = (unsigned int)new_khz;
	old->table[top].volt = new_volt;

	pr_info("xlwnx_oc: %s OC %u -> %llu kHz, %u -> %u uV (p=%u m=%u->%u s=%u div=%u pms=0x%x->0x%x)\n",
		vclk->name ? vclk->name : "?", stock_rate, new_khz,
		stock_volt, new_volt, stock_p, stock_m, new_m,
		stock_s, best_div, pms, new_pms);
	xlwnx_oc_log("%s: OC %u -> %llu kHz, %u -> %u uV (p=%u m=%u->%u s=%u div=%u)\n",
		     vclk->name ? vclk->name : "?", stock_rate, new_khz,
		     stock_volt, new_volt, stock_p, stock_m, new_m, stock_s, best_div);
}

void __iomem *fvmap_base;
void __iomem *sram_fvmap_base;

static int init_margin_table[MAX_MARGIN_ID];
static int volt_offset_percent = 0;
static int percent_margin_table[MAX_MARGIN_ID];

static int __init get_mif_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MIF] = volt;

	return 0;
}
early_param("mif", get_mif_volt);

static int __init get_int_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_INT] = volt;

	return 0;
}
early_param("int", get_int_volt);

static int __init get_big_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_BIG] = volt;

	return 0;
}
early_param("big", get_big_volt);

static int __init get_mid_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MID] = volt;

	return 0;
}
early_param("mid", get_mid_volt);

static int __init get_lit_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_LIT] = volt;

	return 0;
}
early_param("lit", get_lit_volt);

static int __init get_g3d_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_G3D] = volt;

	return 0;
}
early_param("g3d", get_g3d_volt);

static int __init get_intcam_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_INTCAM] = volt;

	return 0;
}
early_param("intcam", get_intcam_volt);

static int __init get_cam_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_CAM] = volt;

	return 0;
}
early_param("cam", get_cam_volt);

static int __init get_disp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_DISP] = volt;

	return 0;
}
early_param("disp", get_disp_volt);

static int __init get_g3dm_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_G3DM] = volt;

	return 0;
}
early_param("g3dm", get_g3dm_volt);

static int __init get_cp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_CP] = volt;

	return 0;
}
early_param("cp", get_cp_volt);

static int __init get_fsys0_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_FSYS0] = volt;

	return 0;
}
early_param("fsys0", get_fsys0_volt);

static int __init get_aud_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_AUD] = volt;

	return 0;
}
early_param("aud", get_aud_volt);

static int __init get_iva_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_IVA] = volt;

	return 0;
}
early_param("iva", get_iva_volt);

static int __init get_score_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_SCORE] = volt;

	return 0;
}
early_param("score", get_score_volt);

static int __init get_npu_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_NPU] = volt;

	return 0;
}
early_param("npu", get_npu_volt);

static int __init get_mfc_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_MFC] = volt;

	return 0;
}
early_param("mfc", get_mfc_volt);

static int __init get_dsp_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_DSP] = volt;

	return 0;
}
early_param("dsp", get_dsp_volt);

static int __init get_dnc_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_DNC] = volt;

	return 0;
}
early_param("dnc", get_dnc_volt);

static int __init get_tnr_volt(char *str)
{
	int volt;

	get_option(&str, &volt);
	init_margin_table[MARGIN_TNR] = volt;

	return 0;
}
early_param("tnr", get_tnr_volt);

static int __init get_percent_margin_volt(char *str)
{
	int percent;

	get_option(&str, &percent);
	volt_offset_percent = percent;

	return 0;
}
early_param("volt_offset_percent", get_percent_margin_volt);

int fvmap_set_raw_voltage_table(unsigned int id, int uV)
{
	struct fvmap_header *fvmap_header;
	struct rate_volt_header *fv_table;
	int num_of_lv;
	int idx, i;

	idx = GET_IDX(id);

	fvmap_header = sram_fvmap_base;
	fv_table = sram_fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		fv_table->table[i].volt += uV;

	return 0;
}

int fvmap_get_voltage_table(unsigned int id, unsigned int *table)
{
	struct fvmap_header *fvmap_header = fvmap_base;
	struct rate_volt_header *fv_table;
	int idx, i;
	int num_of_lv;

	if (!IS_ACPM_VCLK(id))
		return 0;

	idx = GET_IDX(id);

	fvmap_header = fvmap_base;
	fv_table = fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		table[i] = fv_table->table[i].volt;

	return num_of_lv;

}

int fvmap_get_raw_voltage_table(unsigned int id)
{
	struct fvmap_header *fvmap_header;
	struct rate_volt_header *fv_table;
	int idx, i;
	int num_of_lv;
	unsigned int table[20];

	idx = GET_IDX(id);

	fvmap_header = sram_fvmap_base;
	fv_table = sram_fvmap_base + fvmap_header[idx].o_ratevolt;
	num_of_lv = fvmap_header[idx].num_of_lv;

	for (i = 0; i < num_of_lv; i++)
		table[i] = fv_table->table[i].volt;

	for (i = 0; i < num_of_lv; i++)
		printk("dvfs id : %d  %d Khz : %d uv\n", ACPM_VCLK_TYPE | id, fv_table->table[i].rate, table[i]);

	return 0;
}

static void check_percent_margin(struct rate_volt_header *head, unsigned int num_of_lv)
{
	int org_volt;
	int percent_volt;
	int i;

	if (!volt_offset_percent)
		return;

	for (i = 0; i < num_of_lv; i++) {
		org_volt = head->table[i].volt;
		percent_volt = org_volt * volt_offset_percent / 100;
		head->table[i].volt = org_volt + rounddown(percent_volt, STEP_UV);
	}
}

static int get_vclk_id_from_margin_id(int margin_id)
{
	int size = cmucal_get_list_size(ACPM_VCLK_TYPE);
	int i;
	struct vclk *vclk;

	for (i = 0; i < size; i++) {
		vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);

		if (vclk->margin_id == margin_id)
			return i;
	}

	return -EINVAL;
}

#define attr_percent(margin_id, type)								\
static ssize_t show_##type##_percent								\
(struct kobject *kobj, struct kobj_attribute *attr, char *buf)					\
{												\
	return snprintf(buf, PAGE_SIZE, "%d\n", percent_margin_table[margin_id]);		\
}												\
												\
static ssize_t store_##type##_percent								\
(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t count)		\
{												\
	int input, vclk_id;									\
												\
	if (!sscanf(buf, "%d", &input))								\
		return -EINVAL;									\
												\
	if (input < -100 || input > 100)							\
		return -EINVAL;									\
												\
	vclk_id = get_vclk_id_from_margin_id(margin_id);					\
	if (vclk_id == -EINVAL)									\
		return vclk_id;									\
	percent_margin_table[margin_id] = input;						\
	cal_dfs_set_volt_margin(vclk_id | ACPM_VCLK_TYPE, input);				\
												\
	return count;										\
}												\
												\
static struct kobj_attribute type##_percent =							\
__ATTR(type##_percent, 0600,									\
	show_##type##_percent, store_##type##_percent)

attr_percent(MARGIN_MIF, mif_margin);
attr_percent(MARGIN_INT, int_margin);
attr_percent(MARGIN_BIG, big_margin);
attr_percent(MARGIN_MID, mid_margin);
attr_percent(MARGIN_LIT, lit_margin);
attr_percent(MARGIN_G3D, g3d_margin);
attr_percent(MARGIN_INTCAM, intcam_margin);
attr_percent(MARGIN_CAM, cam_margin);
attr_percent(MARGIN_DISP, disp_margin);
attr_percent(MARGIN_CP, cp_margin);
attr_percent(MARGIN_FSYS0, fsys0_margin);
attr_percent(MARGIN_AUD, aud_margin);
attr_percent(MARGIN_IVA, iva_margin);
attr_percent(MARGIN_SCORE, score_margin);
attr_percent(MARGIN_NPU, npu_margin);
attr_percent(MARGIN_MFC, mfc_margin);

static struct attribute *percent_margin_attrs[] = {
	&mif_margin_percent.attr,
	&int_margin_percent.attr,
	&big_margin_percent.attr,
	&mid_margin_percent.attr,
	&lit_margin_percent.attr,
	&g3d_margin_percent.attr,
	&intcam_margin_percent.attr,
	&cam_margin_percent.attr,
	&disp_margin_percent.attr,
	&cp_margin_percent.attr,
	&fsys0_margin_percent.attr,
	&aud_margin_percent.attr,
	&iva_margin_percent.attr,
	&score_margin_percent.attr,
	&npu_margin_percent.attr,
	&mfc_margin_percent.attr,
	NULL,
};

static const struct attribute_group percent_margin_group = {
	.attrs = percent_margin_attrs,
};

static void fvmap_copy_from_sram(void __iomem *map_base, void __iomem *sram_base)
{
	struct fvmap_header *fvmap_header, *header;
	struct rate_volt_header *old, *new;
	struct clocks *clks;
	struct pll_header *plls;
	struct vclk *vclk;
	unsigned int member_addr;
	unsigned int blk_idx;
	int size, margin;
	int i, j;

	fvmap_header = map_base;
	header = sram_base;

	size = cmucal_get_list_size(ACPM_VCLK_TYPE);

	for (i = 0; i < size; i++) {
		/* load fvmap info */
		fvmap_header[i].dvfs_type = header[i].dvfs_type;
		fvmap_header[i].num_of_lv = header[i].num_of_lv;
		fvmap_header[i].num_of_members = header[i].num_of_members;
		fvmap_header[i].num_of_pll = header[i].num_of_pll;
		fvmap_header[i].num_of_mux = header[i].num_of_mux;
		fvmap_header[i].num_of_div = header[i].num_of_div;
		fvmap_header[i].gearratio = header[i].gearratio;
		fvmap_header[i].init_lv = header[i].init_lv;
		fvmap_header[i].num_of_gate = header[i].num_of_gate;
		fvmap_header[i].reserved[0] = header[i].reserved[0];
		fvmap_header[i].reserved[1] = header[i].reserved[1];
		fvmap_header[i].block_addr[0] = header[i].block_addr[0];
		fvmap_header[i].block_addr[1] = header[i].block_addr[1];
		fvmap_header[i].block_addr[2] = header[i].block_addr[2];
		fvmap_header[i].o_members = header[i].o_members;
		fvmap_header[i].o_ratevolt = header[i].o_ratevolt;
		fvmap_header[i].o_tables = header[i].o_tables;

		vclk = cmucal_get_node(ACPM_VCLK_TYPE | i);
		if (vclk == NULL)
			continue;
		pr_info("dvfs_type : %s - id : %x\n",
			vclk->name, fvmap_header[i].dvfs_type);
		pr_info("  num_of_lv      : %d\n", fvmap_header[i].num_of_lv);
		pr_info("  num_of_members : %d\n", fvmap_header[i].num_of_members);

		old = sram_base + fvmap_header[i].o_ratevolt;
		new = map_base + fvmap_header[i].o_ratevolt;

		check_percent_margin(old, fvmap_header[i].num_of_lv);

		margin = init_margin_table[vclk->margin_id];
		if (margin)
			cal_dfs_set_volt_margin(i | ACPM_VCLK_TYPE, margin);

		for (j = 0; j < fvmap_header[i].num_of_members; j++) {
			clks = sram_base + fvmap_header[i].o_members;

			if (j < fvmap_header[i].num_of_pll) {
				plls = sram_base + clks->addr[j];
				member_addr = plls->addr - 0x90000000;
			} else {

				member_addr = (clks->addr[j] & ~0x3) & 0xffff;
				blk_idx = clks->addr[j] & 0x3;

				member_addr |= ((fvmap_header[i].block_addr[blk_idx]) << 16) - 0x90000000;
			}


			vclk->list[j] = cmucal_get_id_by_addr(member_addr);

			if (vclk->list[j] == INVALID_CLK_ID)
				pr_info("  Invalid addr :0x%x\n", member_addr);
			else
				pr_info("  DVFS CMU addr:0x%x\n", member_addr);
		}

		xlwnx_try_oc_domain(sram_base, &fvmap_header[i], vclk, old);

		if (vclk->margin_id == MARGIN_LIT || vclk->margin_id == MARGIN_BIG ||
		    vclk->margin_id == MARGIN_G3D) {
			unsigned int lv, show = min((unsigned int)fvmap_header[i].num_of_lv, 4U);

			for (lv = 0; lv < show; lv++)
				xlwnx_oc_log("  lv[%u]: %u kHz, %u uV\n",
					     lv, old->table[lv].rate, old->table[lv].volt);
		}

		for (j = 0; j < fvmap_header[i].num_of_lv; j++) {
			new->table[j].rate = old->table[j].rate;
			new->table[j].volt = old->table[j].volt;
			pr_info("  lv : [%7d], volt = %d uV (%d %%) \n",
				new->table[j].rate, new->table[j].volt,
				volt_offset_percent);
		}
	}
}

int fvmap_init(void __iomem *sram_base)
{
	void __iomem *map_base;
	struct kobject *kobj;

	map_base = kzalloc(FVMAP_SIZE, GFP_KERNEL);

	fvmap_base = map_base;
	sram_fvmap_base = sram_base;
	pr_info("%s:fvmap initialize %p\n", __func__, sram_base);
	fvmap_copy_from_sram(map_base, sram_base);

	/* percent margin for each doamin at runtime */
	kobj = kobject_create_and_add("percent_margin", power_kobj);
	if (!kobj)
		pr_err("Fail to create percent_margin kboject\n");

	if (sysfs_create_group(kobj, &percent_margin_group))
		pr_err("Fail to create percent_margin group\n");

	kobj = kobject_create_and_add("xlwnx_oc", kernel_kobj);
	if (kobj && sysfs_create_group(kobj, &xlwnx_oc_group))
		pr_err("xlwnx_oc: fail to create sysfs group\n");

	return 0;
}

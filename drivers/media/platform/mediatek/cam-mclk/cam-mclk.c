// SPDX-License-Identifier: GPL-2.0
/*
 * X676B (MT6789) camera master clock and CMMCLK pad mux.
 *
 * The vendor userspace HAL programs the camera timing generators; this
 * driver enables CAMTG1..6, parks them on univpll_192m_d8 (24 MHz) and
 * switches the CMMCLK pad mux (GPIO127/126/129) on request.  Sensor
 * drivers call x676b_cam_mclk_select() before powering their chip up.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pinctrl/machine.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/x676b-cam-mclk.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>

struct x676b_cam_mclk {
	struct device *dev;
	struct clk *camtg_sel;
	struct clk *camtg2_sel;
	struct clk *mclk_freq;
	struct clk *camtg;
	struct clk *seninf;
	struct pinctrl *pctl;
	unsigned int mux;
	struct gpio_desc *g_hwen, *g_vcamio, *g_vs2pmu;
	struct regulator *v_camio, *v_camd, *v_cama1, *v_cama2;
	unsigned int reg_en_mask;
	bool powered;
};

static struct x676b_cam_mclk *g_mclk;

/*
 * The generic MTK pin controller names groups GPIO<N> and functions
 * func<N>.  CMMCLK0/1/2 are func1 on GPIO126/127/129.
 */
static const struct pinctrl_map x676b_cam_mclk_map[] = {
	PIN_MAP_MUX_GROUP("1a004000.cam-mclk", "cam0",
			  "10005000.pinctrl", "GPIO127", "func1"),
	PIN_MAP_MUX_GROUP("1a004000.cam-mclk", "cam1",
			  "10005000.pinctrl", "GPIO126", "func1"),
	PIN_MAP_MUX_GROUP("1a004000.cam-mclk", "cam2",
			  "10005000.pinctrl", "GPIO129", "func1"),
};

#define X676B_CAM_LDO_BUS	9
#define X676B_CAM_LDO_ADDR	0x28

static unsigned int dvdd_mv = 1050;
module_param(dvdd_mv, uint, 0644);
MODULE_PARM_DESC(dvdd_mv, "external LDO ch6/ch9 DVDD voltage in mV (default 1050)");

static int cam_ldo_wr(struct i2c_adapter *a, u8 reg, u8 val)
{
	u8 b[2] = { reg, val };
	struct i2c_msg m = { .addr = X676B_CAM_LDO_ADDR, .flags = 0,
			     .len = 2, .buf = b };

	return i2c_transfer(a, &m, 1) == 1 ? 0 : -EIO;
}

static int cam_ldo_rd(struct i2c_adapter *a, u8 reg, u8 *val)
{
	struct i2c_msg m[2] = {
		{ .addr = X676B_CAM_LDO_ADDR, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = X676B_CAM_LDO_ADDR, .flags = I2C_M_RD, .len = 1,
		  .buf = val },
	};

	return i2c_transfer(a, m, 2) == 2 ? 0 : -EIO;
}

static int cam_ldo_set(bool on)
{
	struct i2c_adapter *a = i2c_get_adapter(X676B_CAM_LDO_BUS);
	u8 en = 0;
	int ret = 0;

	if (!a)
		return -ENODEV;
	if (on) {
		cam_ldo_rd(a, 0x0E, &en);
		cam_ldo_wr(a, 0x05, 0x80);	/* ch3 2.8 V */
		cam_ldo_wr(a, 0x06, 0x80);	/* ch8 2.8 V */
		cam_ldo_wr(a, 0x02, (en | 0x8c) & 0xff);
		en |= 0x0c;
		cam_ldo_wr(a, 0x0E, en);
		u8 dvdd_reg = dvdd_mv > 600 ? (u8)((dvdd_mv - 600) / 6) : 0x4b;

		cam_ldo_wr(a, 0x03, dvdd_reg);	/* ch6 DVDD */
		cam_ldo_wr(a, 0x04, dvdd_reg);	/* ch9 DVDD */
		cam_ldo_wr(a, 0x02, (en | 0x83) & 0xff);
		en |= 0x03;
		ret = cam_ldo_wr(a, 0x0E, en);
	} else {
		cam_ldo_rd(a, 0x0E, &en);
		ret = cam_ldo_wr(a, 0x0E, en & ~0x0f);
	}
	i2c_put_adapter(a);
	return ret;
}

static void cam_reg_set(struct x676b_cam_mclk *priv, unsigned int bit,
			struct regulator *r, int uV)
{
	if (IS_ERR_OR_NULL(r) || (priv->reg_en_mask & BIT(bit)))
		return;
	if (regulator_set_voltage(r, uV, uV))
		return;
	if (regulator_enable(r))
		pr_warn("x676b-cam-mclk: cannot enable camera regulator\n");
	else
		priv->reg_en_mask |= BIT(bit);
}

static void cam_reg_off(struct x676b_cam_mclk *priv, unsigned int bit,
			struct regulator *r)
{
	if (IS_ERR_OR_NULL(r) || !(priv->reg_en_mask & BIT(bit)))
		return;
	regulator_disable(r);
	priv->reg_en_mask &= ~BIT(bit);
}

int x676b_cam_power_on(void)
{
	struct x676b_cam_mclk *priv = g_mclk;

	if (!priv || !priv->g_hwen)
		return -ENODEV;
	if (priv->powered)
		return 0;
	/*
	 * The vendor driver selects the "extldo_en_low" pinctrl state before
	 * touching the LDO: HWEN is active-low, so drive it low to enable the
	 * camera rails.
	 */
	gpiod_set_value_cansleep(priv->g_hwen, 0);
	cam_ldo_set(true);
	/*
	 * The MT6366 on this board does provide the camera LDOs, but the
	 * mainline regulator table does not describe them, so nothing
	 * turns them on.  Do it here: I/O 1.8 V, digital 1.2 V, analog
	 * 2.8 V for both camera groups.
	 */
	cam_reg_set(priv, 0, priv->v_camio, 1800000);
	cam_reg_set(priv, 1, priv->v_camd, 1200000);
	cam_reg_set(priv, 2, priv->v_cama1, 2800000);
	cam_reg_set(priv, 3, priv->v_cama2, 2800000);
	gpiod_set_value_cansleep(priv->g_vcamio, 1);
	gpiod_set_value_cansleep(priv->g_vs2pmu, 1);
	usleep_range(5000, 6000);
	usleep_range(10000, 11000);
	priv->powered = true;
	return 0;
}
EXPORT_SYMBOL_GPL(x676b_cam_power_on);

void x676b_cam_power_off(void)
{
	struct x676b_cam_mclk *priv = g_mclk;

	if (!priv || !priv->g_hwen || !priv->powered)
		return;
	gpiod_set_value_cansleep(priv->g_hwen, 0);
	gpiod_set_value_cansleep(priv->g_vcamio, 0);
	gpiod_set_value_cansleep(priv->g_vs2pmu, 0);
	cam_reg_off(priv, 3, priv->v_cama2);
	cam_reg_off(priv, 2, priv->v_cama1);
	cam_reg_off(priv, 1, priv->v_camd);
	cam_reg_off(priv, 0, priv->v_camio);
	cam_ldo_set(false);
	priv->powered = false;
}
EXPORT_SYMBOL_GPL(x676b_cam_power_off);

int x676b_cam_mclk_select(unsigned int mux)
{
	struct pinctrl_state *state;
	const char *name;
	int ret;

	if (!g_mclk || !g_mclk->pctl)
		return -ENODEV;
	if (mux > 2)
		return -EINVAL;
	name = mux == 0 ? "cam0" : (mux == 1 ? "cam1" : "cam2");
	state = pinctrl_lookup_state(g_mclk->pctl, name);
	if (IS_ERR(state))
		return PTR_ERR(state);
	ret = pinctrl_select_state(g_mclk->pctl, state);
	if (!ret)
		g_mclk->mux = mux;
	return ret;
}
EXPORT_SYMBOL_GPL(x676b_cam_mclk_select);

static void x676b_cam_mclk_extra(struct x676b_cam_mclk *priv)
{
	struct device_node *np;
	struct of_phandle_args spec;
	struct clk *clk;
	unsigned int i;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6789-topckgen");
	if (!np)
		return;
	memset(&spec, 0, sizeof(spec));
	spec.np = np;
	spec.args_count = 1;
	for (i = 108; i <= 111; i++) {	/* CLK_TOP_CAMTG3_SEL..CAMTG6_SEL */
		spec.args[0] = i;
		clk = of_clk_get_from_provider(&spec);
		if (IS_ERR(clk))
			continue;
		if (!clk_prepare_enable(clk))
			clk_set_parent(clk, priv->mclk_freq);
		clk_put(clk);
	}

	/*
	 * CLK_TOP_CAMTM_SEL (id 140) is the SENINF/MIPI reference mux.
	 * The vendor seninf node lists CAMSYS_CAMTM_SEL and its parent is
	 * the 26 MHz crystal; without it the MIPI RX PLL has no reference
	 * and never locks.
	 */
	spec.args[0] = 140;	/* CLK_TOP_CAMTM_SEL */
	clk = of_clk_get_from_provider(&spec);
	if (!IS_ERR(clk)) {
		clk_prepare_enable(clk);
		clk_set_rate(clk, 208000000);
		dev_info(priv->dev, "camtm_sel = %lu Hz\n", clk_get_rate(clk));
		clk_put(clk);
	}

	spec.args[0] = 88;	/* CLK_TOP_CAMTM */
	clk = of_clk_get_from_provider(&spec);
	if (!IS_ERR(clk)) {
		clk_prepare_enable(clk);
		clk_put(clk);
	}

	for (i = 126; i <= 129; i++) {	/* CLK_TOP_SENINF_SEL..SENINF3_SEL */
		spec.args[0] = i;
		clk = of_clk_get_from_provider(&spec);
		if (!IS_ERR(clk)) {
			clk_prepare_enable(clk);
			clk_put(clk);
		}
	}
	of_node_put(np);
}

static ssize_t mux_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	unsigned int v;
	int ret;

	if (kstrtouint(buf, 10, &v))
		return -EINVAL;
	ret = x676b_cam_mclk_select(v);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(mux);

static int x676b_cam_mclk_probe(struct platform_device *pdev)
{
	struct x676b_cam_mclk *priv;
	int ret;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = &pdev->dev;

	priv->camtg_sel = devm_clk_get(&pdev->dev, "camtg-sel");
	priv->camtg2_sel = devm_clk_get(&pdev->dev, "camtg2-sel");
	priv->mclk_freq = devm_clk_get(&pdev->dev, "mclk-freq");
	priv->camtg = devm_clk_get(&pdev->dev, "camtg");
	priv->seninf = devm_clk_get(&pdev->dev, "seninf");
	if (IS_ERR(priv->camtg_sel) || IS_ERR(priv->camtg2_sel) ||
	    IS_ERR(priv->mclk_freq) || IS_ERR(priv->camtg) ||
	    IS_ERR(priv->seninf))
		return dev_err_probe(&pdev->dev, -ENODEV, "clocks missing\n");

	pm_runtime_enable(&pdev->dev);
	ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret) {
		pm_runtime_disable(&pdev->dev);
		return ret;
	}

	clk_prepare_enable(priv->seninf);
	clk_prepare_enable(priv->camtg);
	clk_prepare_enable(priv->camtg_sel);
	clk_prepare_enable(priv->camtg2_sel);
	clk_prepare_enable(priv->mclk_freq);
	clk_set_parent(priv->camtg_sel, priv->mclk_freq);
	clk_set_parent(priv->camtg2_sel, priv->mclk_freq);
	x676b_cam_mclk_extra(priv);

	priv->pctl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(priv->pctl))
		priv->pctl = NULL;

	priv->g_hwen = devm_gpiod_get_optional(&pdev->dev, "hwen",
					       GPIOD_OUT_LOW);
	priv->g_vcamio = devm_gpiod_get_optional(&pdev->dev, "vcamio",
						 GPIOD_OUT_LOW);
	priv->g_vs2pmu = devm_gpiod_get_optional(&pdev->dev, "vs2pmu",
						 GPIOD_OUT_LOW);

	priv->v_camio = regulator_get(NULL, "VCAMIO");
	priv->v_camd = regulator_get(NULL, "VCAMD");
	priv->v_cama1 = regulator_get(NULL, "VCAMA1");
	priv->v_cama2 = regulator_get(NULL, "VCAMA2");

	platform_set_drvdata(pdev, priv);
	g_mclk = priv;
	device_create_file(&pdev->dev, &dev_attr_mux);
	dev_info(&pdev->dev, "camera MCLK %lu Hz, mux 0\n",
		 clk_get_rate(priv->mclk_freq));
	return 0;
}

static void cam_reg_put(struct regulator *r)
{
	if (!IS_ERR_OR_NULL(r))
		regulator_put(r);
}

static void x676b_cam_mclk_remove(struct platform_device *pdev)
{
	struct x676b_cam_mclk *priv = platform_get_drvdata(pdev);

	device_remove_file(&pdev->dev, &dev_attr_mux);
	if (!priv)
		return;
	if (priv->powered)
		x676b_cam_power_off();
	cam_reg_put(priv->v_cama2);
	cam_reg_put(priv->v_cama1);
	cam_reg_put(priv->v_camd);
	cam_reg_put(priv->v_camio);
	clk_disable_unprepare(priv->mclk_freq);
	clk_disable_unprepare(priv->camtg2_sel);
	clk_disable_unprepare(priv->camtg_sel);
	clk_disable_unprepare(priv->camtg);
	clk_disable_unprepare(priv->seninf);
	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	if (g_mclk == priv)
		g_mclk = NULL;
}

static const struct of_device_id x676b_cam_mclk_of_match[] = {
	{ .compatible = "infinix,x676b-cam-mclk" },
	{ }
};
MODULE_DEVICE_TABLE(of, x676b_cam_mclk_of_match);

static struct platform_driver x676b_cam_mclk_driver = {
	.probe = x676b_cam_mclk_probe,
	.remove = x676b_cam_mclk_remove,
	.driver = {
		.name = "x676b-cam-mclk",
		.of_match_table = x676b_cam_mclk_of_match,
	},
};

static int __init x676b_cam_mclk_init(void)
{
	int ret = pinctrl_register_mappings(x676b_cam_mclk_map,
					    ARRAY_SIZE(x676b_cam_mclk_map));

	if (ret)
		return ret;
	ret = platform_driver_register(&x676b_cam_mclk_driver);
	if (ret)
		pinctrl_unregister_mappings(x676b_cam_mclk_map);
	return ret;
}

static void __exit x676b_cam_mclk_exit(void)
{
	platform_driver_unregister(&x676b_cam_mclk_driver);
	pinctrl_unregister_mappings(x676b_cam_mclk_map);
}
module_init(x676b_cam_mclk_init);
module_exit(x676b_cam_mclk_exit);

MODULE_DESCRIPTION("X676B MT6789 camera master clock");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * MT6358/MT6366 PMIC eFuse (OTP) nvmem provider.
 *
 * The PMIC exposes a 256-byte OTP array as 16-bit words behind a small
 * handshake in the pwrap register space.  Register layout and sequence are
 * taken from the vendor module `nvmem-mt635x-efuse.ko` (MT6358 uses
 * `reg_v1`, word stride 2):
 *
 *   enable : ck_pdn_hw CLR (0x012e) = 0x04, ck_pdn CLR (0x0110) = 0x10,
 *            rd_en (0x03a0) = 0x01
 *   word   : rd_addr (0x038a) = byte offset, toggle rd_trig (0x039a),
 *            poll rd_busy (0x03a4) bit0 == 0 (30 ms), read rd_data (0x03a2)
 *   disable: rd_en = 0, ck_pdn_hw SET (0x012c) = 0x04, ck_pdn SET (0x010e) = 0x10
 *
 * The read hook is byte-granular so odd offsets (the audio driver reads the
 * HP offset trim at 0xeb) work: each byte is sliced out of its 16-bit word.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define MT6358_EFUSE_SIZE	0x100

/*
 * reg_v1: MT6358/MT6359P.  Vendor clk_ctrl uses width 2:
 * clear = base + 2*width (+4), set = base + width (+2).
 */
#define MT6358_EFUSE_CK_PDN	0x010c
#define MT6358_EFUSE_CK_PDN_HW	0x012a
#define MT6358_EFUSE_CK_PDN_CLR	(MT6358_EFUSE_CK_PDN + 4)
#define MT6358_EFUSE_CK_PDN_SET	(MT6358_EFUSE_CK_PDN + 2)
#define MT6358_EFUSE_CK_PDN_HW_CLR (MT6358_EFUSE_CK_PDN_HW + 4)
#define MT6358_EFUSE_CK_PDN_HW_SET (MT6358_EFUSE_CK_PDN_HW + 2)
#define MT6358_EFUSE_RD_ADDR	0x038a
#define MT6358_EFUSE_RD_TRIG	0x039a
#define MT6358_EFUSE_RD_EN	0x03a0
#define MT6358_EFUSE_RD_DATA	0x03a2
#define MT6358_EFUSE_RD_BUSY	0x03a4

struct mt6358_efuse {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;	/* serializes the OTP handshake */
	u32 trig;
};

static int mt6358_efuse_hw_read_word(struct mt6358_efuse *ef, unsigned int word,
				     u16 *out)
{
	unsigned int val;
	int ret;
	int i;

	ret = regmap_write(ef->regmap, MT6358_EFUSE_RD_ADDR, word * 2);
	if (ret)
		return ret;

	ef->trig = !ef->trig;
	ret = regmap_write(ef->regmap, MT6358_EFUSE_RD_TRIG, ef->trig);
	if (ret)
		return ret;

	/*
	 * Vendor sequence waits ~50 us after the trigger before polling
	 * RD_BUSY, then ~30 us after busy clears before latching RD_DATA.
	 * Without them busy may still read 0 (stale data from the previous
	 * word) and the OTP words come back non-deterministic.
	 */
	udelay(50);

	/* busy is cleared when the word is ready; vendor timeout is 30 ms */
	for (i = 0; i < 1000; i++) {
		ret = regmap_read(ef->regmap, MT6358_EFUSE_RD_BUSY, &val);
		if (ret)
			return ret;
		if (!(val & 0x1))
			break;
		usleep_range(13, 50);
	}
	if (i == 1000)
		return -ETIMEDOUT;

	udelay(30);

	ret = regmap_read(ef->regmap, MT6358_EFUSE_RD_DATA, &val);
	if (ret)
		return ret;

	*out = val & 0xffff;
	return 0;
}

static int mt6358_efuse_read(void *context, unsigned int offset, void *val,
			     size_t bytes)
{
	struct mt6358_efuse *ef = context;
	u8 *buf = val;
	size_t i;
	int ret = 0;

	if (offset + bytes > MT6358_EFUSE_SIZE)
		return -EINVAL;

	mutex_lock(&ef->lock);

	ret = regmap_write(ef->regmap, MT6358_EFUSE_CK_PDN_HW_CLR, 0x04);
	if (ret)
		goto out;
	ret = regmap_write(ef->regmap, MT6358_EFUSE_CK_PDN_CLR, 0x10);
	if (ret)
		goto out;
	ret = regmap_write(ef->regmap, MT6358_EFUSE_RD_EN, 0x01);
	if (ret)
		goto out;

	for (i = 0; i < bytes; ) {
		unsigned int pos = offset + i;
		u16 word;

		/*
		 * OTP is read as 16-bit words.  Fetch each word only once:
		 * toggling RD_TRIG twice for the two bytes of the same word
		 * does not reliably return the same word again.
		 */
		ret = mt6358_efuse_hw_read_word(ef, pos / 2, &word);
		if (ret)
			break;

		if (pos & 1) {
			buf[i++] = (word >> 8) & 0xff;
		} else {
			buf[i++] = word & 0xff;
			if (i < bytes)
				buf[i++] = (word >> 8) & 0xff;
		}
	}

	regmap_write(ef->regmap, MT6358_EFUSE_RD_EN, 0x00);
	regmap_write(ef->regmap, MT6358_EFUSE_CK_PDN_HW_SET, 0x04);
	regmap_write(ef->regmap, MT6358_EFUSE_CK_PDN_SET, 0x10);

out:
	mutex_unlock(&ef->lock);
	return ret;
}

static int mt6358_efuse_probe(struct platform_device *pdev)
{
	struct mt6358_efuse *ef;
	struct nvmem_config config = {
		.name = "pmic-hp-efuse",
		.id = NVMEM_DEVID_NONE,
		.read_only = true,
		/* parse the legacy fixed cells described in DT (0xeb/2) */
		.add_legacy_fixed_of_cells = true,
		.word_size = 1,
		.stride = 1,
		.size = MT6358_EFUSE_SIZE,
		.reg_read = mt6358_efuse_read,
	};
	struct mt6397_chip *chip;
	struct regmap *regmap;

	/*
	 * The PMIC regmap lives in the MFD device's driver data (this is how
	 * mt6358-sound gets it too); dev_get_regmap() is not populated for
	 * these pwrap-backed devices.
	 */
	chip = dev_get_drvdata(pdev->dev.parent);
	if (!chip || !chip->regmap)
		return -EPROBE_DEFER;
	regmap = chip->regmap;

	ef = devm_kzalloc(&pdev->dev, sizeof(*ef), GFP_KERNEL);
	if (!ef)
		return -ENOMEM;

	ef->dev = &pdev->dev;
	ef->regmap = regmap;
	mutex_init(&ef->lock);

	/* cache the current trigger level so the first toggle is a change */
	regmap_read(regmap, MT6358_EFUSE_RD_TRIG, &ef->trig);

	config.dev = &pdev->dev;
	config.priv = ef;

	return PTR_ERR_OR_ZERO(devm_nvmem_register(&pdev->dev, &config));
}

static const struct of_device_id mt6358_efuse_of_match[] = {
	{ .compatible = "mediatek,mt6358-efuse" },
	{ .compatible = "mediatek,mt6366-efuse" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6358_efuse_of_match);

static struct platform_driver mt6358_efuse_driver = {
	.probe = mt6358_efuse_probe,
	.driver = {
		.name = "mt6358-efuse",
		.of_match_table = mt6358_efuse_of_match,
	},
};
module_platform_driver(mt6358_efuse_driver);

MODULE_DESCRIPTION("MediaTek MT6358/MT6366 PMIC eFuse driver");
MODULE_LICENSE("GPL");

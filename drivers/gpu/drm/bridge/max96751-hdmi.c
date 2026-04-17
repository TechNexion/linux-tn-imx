// SPDX-License-Identifier: GPL-2.0-only
/*
 * Core MFD support for Analog Devices MAX96751 HDMI serializer
 *
 * Copyright 2026 TechNexion Ltd.
 */

#include <linux/device.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/mfd/core.h>
#include <linux/mfd/maxim_serdes.h>
#include <linux/mfd/max96751.h>
#include <linux/module.h>
#include <linux/regmap.h>

#include <video/videomode.h>

#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_bridge.h>
#include <drm/drm_of.h>
#include <drm/drm_module.h>

static const u8 edid_1920x1080[] = {
	/* Block 0 */
	0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, /* 0x2E00-0x2E07 */
	0x4D, 0xD9, 0x01, 0xF3, 0x01, 0x01, 0x01, 0x01, /* 0x2E08-0x2E0F */
	0x01, 0x14, 0x01, 0x03, 0x80, 0xA0, 0x5A, 0x78, /* 0x2E10-0x2E17 */
	0x0A, 0x0D, 0xC9, 0xA0, 0x57, 0x47, 0x98, 0x27, /* 0x2E18-0x2E1F */
	0x12, 0x48, 0x4C, 0x21, 0x08, 0x00, 0x81, 0x80, /* 0x2E20-0x2E27 */
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, /* 0x2E28-0x2E2F */
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x3A, /* 0x2E30-0x2E37 */
	0x80, 0x18, 0x71, 0x38, 0x2D, 0x40, 0x58, 0x2C, /* 0x2E38-0x2E3F */
	0x45, 0x00, 0x40, 0x84, 0x63, 0x00, 0x00, 0x1E, /* 0x2E40-0x2E47 */
	0x01, 0x1D, 0x00, 0x72, 0x51, 0xD0, 0x1E, 0x20, /* 0x2E48-0x2E4F */
	0x6E, 0x28, 0x55, 0x00, 0x40, 0x84, 0x63, 0x00, /* 0x2E50-0x2E57 */
	0x00, 0x1E, 0x00, 0x00, 0x00, 0xFD, 0x00, 0x3A, /* 0x2E58-0x2E5F */
	0x3E, 0x0F, 0x46, 0x0F, 0x00, 0x0A, 0x20, 0x20, /* 0x2E60-0x2E67 */
	0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xFC, /* 0x2E68-0x2E6F */
	0x00, 0x53, 0x4F, 0x4E, 0x59, 0x20, 0x54, 0x56, /* 0x2E70-0x2E77 */
	0x0A, 0x20, 0x20, 0x20, 0x20, 0x20, 0x01, 0xAE, /* 0x2E78-0x2E7F */

	/* Block 1 (extension) */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2E80-0x2E87 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2E88-0x2E8F */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2E90-0x2E97 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2E98-0x2E9F */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EA0-0x2EA7 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EA8-0x2EAF */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EB0-0x2EB7 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EB8-0x2EBF */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EC0-0x2EC7 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EC8-0x2ECF */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2ED0-0x2ED7 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2ED8-0x2EDF */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EE0-0x2EE7 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EE8-0x2EEF */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EF0-0x2EF7 */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* 0x2EF8-0x2EFF */
};

struct max96751_hdmi {
	struct drm_bridge bridge;
	struct drm_bridge *remote_bridge;
	struct drm_connector connector;

	struct device *dev;
	struct max96751 *max96751_mfd;

	struct device_node *host_node;

	unsigned int id;
};

static void max96751_hdmi_bridge_atomic_pre_enable(struct drm_bridge *bridge,
						  struct drm_atomic_state *state)
{
	struct max96751_hdmi *max96751_hdmi = container_of(bridge, struct max96751_hdmi, bridge);
	struct max96751 *mfd = max96751_hdmi->max96751_mfd;

	/* HDMI AUTOS */
	regmap_update_bits(mfd->regmap, MAX96751_DEV_CH_CTRL, HDMI_AUTOS, HDMI_AUTOS);
}

static int max96751_hdmi_bridge_attach(struct drm_bridge *bridge,
				      struct drm_encoder *encoder,
				      enum drm_bridge_attach_flags flags)
{
	struct max96751_hdmi *max96751_hdmi = container_of(bridge, struct max96751_hdmi, bridge);
	struct max96751 *mfd = max96751_hdmi->max96751_mfd;
	struct device *dev = max96751_hdmi->dev;
	int ret, i;

	max96751_hdmi->remote_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 1);
	if (IS_ERR(max96751_hdmi->remote_bridge)) {
		dev_err(dev, "Couldn't find remote bridge: %ld\n",
			PTR_ERR(max96751_hdmi->remote_bridge));

		return PTR_ERR(max96751_hdmi->remote_bridge);
	}

	/* Turn off HPD */
	regmap_update_bits(mfd->regmap, MAX96751_AONREG_RX_HPD_C_CTRL, REG_HPD_C_CTRL, 0x00);

	/* Load EDID Table for 1920x1080 Display */
	for (i = 0; i < sizeof(edid_1920x1080); i++)
		regmap_write(mfd->regmap, MAX96751_EDID_BLOCK(i), edid_1920x1080[i]);

	/* Turn HPD back on */
	regmap_update_bits(mfd->regmap, MAX96751_AONREG_RX_HPD_C_CTRL, REG_HPD_C_CTRL, REG_HPD_C_CTRL);

	ret = drm_bridge_attach(encoder, max96751_hdmi->remote_bridge, bridge, flags);
	if (ret) {
		dev_err(dev, "Cannot attach remote bridge: %d\n", ret);
		return ret;
	}
	return 0;
}

static const struct drm_bridge_funcs max96751_hdmi_bridge_funcs = {
	.atomic_pre_enable = max96751_hdmi_bridge_atomic_pre_enable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_reset = drm_atomic_helper_bridge_reset,
	.attach = max96751_hdmi_bridge_attach,
};

static int max96751_hdmi_dt_parse(struct max96751_hdmi *max96751_hdmi)
{
	struct device *dev = max96751_hdmi->dev;
	int ret;

	ret = of_property_read_u32(dev->of_node, "reg", &max96751_hdmi->id);
	if (ret < 0) {
		dev_err(dev, "could not get HDMI port no\n");
		return ret;
	}

	if (max96751_hdmi->id > 1) {
		dev_err(dev, "wrong HDMI port no\n");
		return -EINVAL;
	}

	max96751_hdmi->host_node = of_graph_get_remote_node(dev->of_node, 0, 0);
	if (!max96751_hdmi->host_node)
		return -ENODEV;

	of_node_put(max96751_hdmi->host_node);

	max96751_hdmi->bridge.driver_private = max96751_hdmi;
	max96751_hdmi->bridge.of_node = dev->of_node;

	drm_bridge_add(&max96751_hdmi->bridge);

	return 0;
}

static int max96751_hdmi_reset(struct max96751_hdmi *max96751_hdmi)
{
	struct max96751 *mfd = max96751_hdmi->max96751_mfd;
	struct regmap *rmap = mfd->regmap;
	int ret = 0;

	/* reset HDMI receiver */
	ret |= regmap_update_bits(rmap, MAX96751_AONREG_RX_AON_SRST, REG_SW_RST, REG_SW_RST);
	usleep_range(50, 100);
	ret |= regmap_update_bits(rmap, MAX96751_AONREG_RX_AON_SRST, REG_SW_RST, 0);

	if (ret)
		return -EIO;

	return 0;
}

static const struct of_device_id max96751_of_match[] = {
	{ .compatible = "maxim,max96751", .data = (void *)ID_MAX96751 },
	{}
};
MODULE_DEVICE_TABLE(of, max96751_of_match);

static int max96751_hdmi_drm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct max96751_hdmi *max96751_hdmi;
	struct max96751 *mfd = dev_get_drvdata(dev->parent);
	const struct of_device_id *match;
	int ret;

	match = of_match_node(max96751_of_match, dev->parent->of_node);
	if (!match) {
		dev_err(dev, "invalid compatible string\n");
		return -ENODEV;
	}

	if (!mfd->link_setup_finished)
		return -EPROBE_DEFER;

	max96751_hdmi = devm_drm_bridge_alloc(dev, struct max96751_hdmi, bridge,
					     &max96751_hdmi_bridge_funcs);
	if (IS_ERR(max96751_hdmi))
		return PTR_ERR(max96751_hdmi);

	max96751_hdmi->dev = dev;
	max96751_hdmi->max96751_mfd = mfd;

	dev_set_drvdata(dev, max96751_hdmi);

	ret = max96751_hdmi_reset(max96751_hdmi);
	if (ret < 0) {
		dev_err(dev, "dsi registers reset failed\n");
		return ret;
	}

	return max96751_hdmi_dt_parse(max96751_hdmi);
}

static const struct of_device_id max96751_hdmi_of_match[] = {
	{ .compatible = "maxim,max96751-hdmi", .data = (void *)ID_MAX96751 },
	{}
};
MODULE_DEVICE_TABLE(of, max96751_hdmi_of_match);

static struct platform_driver max96751_hdmi_platform_driver = {
	.probe	= max96751_hdmi_drm_probe,
	.driver	= {
		.name	= "max96751-hdmi",
		.of_match_table = of_match_ptr(max96751_hdmi_of_match),
	},
};

drm_module_platform_driver(max96751_hdmi_platform_driver);

MODULE_AUTHOR("Ray Chang <ray.chang@technexion.com>");
MODULE_DESCRIPTION("max96751 serializer HDMI bridge driver");
MODULE_LICENSE("GPL v2");

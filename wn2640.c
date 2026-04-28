// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Custom arducam sku: B0547
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/clkdev.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>
#include <media/v4l2-mediabus.h>

#define VDCMD_BUFF_ADDR 0x1D00
#define CMD_STS_ADDR 0x0200
#define WN2640_DEFAULT_LINK_FREQ 456000000

static u8 get_device_id[] = {
    0x01,
    0x01,
    0x81,
    0x00,
    0x01,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x20,
    0x00,
    0x00,
    0x00,
    0xFC,
    0x1E,
};

static u8 set_mipi_progressive_30fps_cmd[] = {
    /* Command class, Module command index, SubCmd: 3 bytes */
    0x10,
    0x10,
    0x46,
    /* Reserve: 1 byte */
    0x00,
    /* Parameters 1: 4 bytes */
    0x01,
    0x03,
    0x1E,
    0x00,
    /* Parameters 2: 4 bytes */
    0x00,
    0x00,
    0x00,
    0x00,
    /* Return length: 2 bytes */
    0x00,
    0x00,
    /* Reverse, fixed value: 2 bytes */
    0x00,
    0x00,
    /* CRC: 2 bytes */
    0xB5,
    0x9B,
};

static u8 set_mipi_progressive_60fps_cmd[] = {
    /*Command class, Module command index, SubCmd: 3 bytes */
    0x10,
    0x10,
    0x46,
    /*Reserve: 1 byte */
    0x00,
    /*Parameters 1: 4 bytes */
    0x01,
    0x03,
    0x3C,
    0x00,
    /* Parameters 2: 4 bytes */
    0x00,
    0x00,
    0x00,
    0x00,
    /*Return length: 2 bytes */
    0x00,
    0x00,
    /*Reverse, fixed value: 2 bytes */
    0x00,
    0x00,
    /*CRC: 2 bytes*/
    0x32,
    0x7C,
};

static u8 disable_digital_output_cmd[] = {
    /* Command class, Module command index, SubCmd: 3 bytes */
    0x10, 0x10, 0x46,
    /* Reserve: 1 byte */
    0x00,
    /* Parameters 1: 4 bytes */
    0x00, 0x00, 0x00, 0x00,
    /* Parameters 2: 4 bytes */
    0x00, 0x00, 0x00, 0x00,
    /* Return length: 2 bytes */
    0x00, 0x00,
    /* Reverse, fixed value: 2 bytes */
    0x00, 0x00,
    /* CRC: 2 bytes */
    0x58, 0x4d

};

static u8 set_uyvy_format[] = {
    0x10, 0x03, 0x4D, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x86

};

static u8 set_3v3_i2c_voltage_lv[] = {
    0x10, 0x10, 0x47, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4C, 0x35
};

static const int wn2640_supported_fps[] = {
    30,
    60,
};

enum
{
    WN2640_MODE_640x512,
};

static const s64 wn2640_link_freq_menu[] = {
	WN2640_DEFAULT_LINK_FREQ,
};



struct wn2640_dev {
	struct i2c_client *i2c_client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_fwnode_endpoint ep; /* the parsed DT endpoint info */
	struct clk *xclk; /* system clock to OV5640 */
	u32 xclk_freq;

	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	bool   upside_down;

	/* lock to protect all members below */
	struct mutex lock;

	struct v4l2_mbus_framefmt fmt;
	bool pending_fmt_change;


	const struct wn2640_mode_info *last_mode;


    struct v4l2_ctrl_handler ctrls;
	struct v4l2_fract frame_interval;
	s64 current_link_freq;

	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;


	u32 prev_sysclk, prev_hts;
	u32 ae_low, ae_high, ae_target;

	bool pending_mode_change;
	bool streaming;
};

struct wn2640_pixfmt {
    u32 code;
    u32 colorspace;
    u8  data_type;
};

static int wn2640_write_reg(struct wn2640_dev*sensor, u16 reg, u8 *val, int length);
static int wn2640_read_reg(struct wn2640_dev*sensor , u16 reg, u8*val, int length);
static int wn2640_s_stream(struct v4l2_subdev *sd, int enable);


static inline struct wn2640_dev *to_wn2640_dev(struct v4l2_subdev *sd)
{
	return container_of(sd, struct wn2640_dev, sd);
}



static inline bool wn2640_is_csi2(const struct wn2640_dev *sensor)
{
	return sensor->ep.bus_type == V4L2_MBUS_CSI2_DPHY;
}

static const struct v4l2_mbus_framefmt wn2640_default_fmt = {
    .code       = MEDIA_BUS_FMT_UYVY8_1X16,
    .width      = 640,
    .height     = 512,
    .colorspace = V4L2_COLORSPACE_SRGB,
    .field      = V4L2_FIELD_NONE,
};


static int wn2640_init_controls(struct wn2640_dev *sensor)
{
    struct i2c_client *client = sensor->i2c_client;
    struct v4l2_ctrl_handler *ctrl_hdlr;
    struct v4l2_fwnode_device_properties props;
    int ret;

    ctrl_hdlr = &sensor->ctrls;

    ret = v4l2_ctrl_handler_init(ctrl_hdlr, 4);
    if (ret)
        return ret;

    /* LINK FREQUENCY */
    sensor->link_freq =
        v4l2_ctrl_new_int_menu(ctrl_hdlr,
                               NULL,
                               V4L2_CID_LINK_FREQ,
                               ARRAY_SIZE(wn2640_link_freq_menu) - 1,
                               0,
                               wn2640_link_freq_menu);

    if (sensor->link_freq)
        sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

    /* PIXEL RATE */
    sensor->pixel_rate =
        v4l2_ctrl_new_std(ctrl_hdlr,
                          NULL,
                          V4L2_CID_PIXEL_RATE,
                          1,
                          INT_MAX,
                          1,
                          WN2640_DEFAULT_LINK_FREQ);

    if (sensor->pixel_rate)
        sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

    /* BRIGHTNESS (demo control) */
    v4l2_ctrl_new_std(ctrl_hdlr,
                      NULL,
                      V4L2_CID_BRIGHTNESS,
                      0,
                      255,
                      1,
                      128);

    if (ctrl_hdlr->error) {
        ret = ctrl_hdlr->error;
        dev_err_probe(&client->dev, ret, "Control init failed\n");
        goto error;
    }

    /* parse device tree properties */
    ret = v4l2_fwnode_device_parse(&client->dev, &props);
    if (ret)
        goto error;

    ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr,
                                          NULL,
                                          &props);
    if (ret)
        goto error;

    sensor->sd.ctrl_handler = ctrl_hdlr;

    return 0;

error:
    v4l2_ctrl_handler_free(ctrl_hdlr);
    return ret;
}


static int wn2640_enum_frame_interval(
        struct v4l2_subdev *sd,
        struct v4l2_subdev_state *sd_state,
        struct v4l2_subdev_frame_interval_enum *fie)
{
    if (fie->pad != 0)
        return -EINVAL;

    if (fie->index > 0)
        return -EINVAL;

    /* Sensor chỉ có 1 mode duy nhất */
    if (fie->width  != 640 ||
        fie->height != 512 ||
        fie->code   != MEDIA_BUS_FMT_UYVY8_1X16)
        return -EINVAL;

    /* FPS thật của sensor */
    fie->interval.numerator   = 1;
    fie->interval.denominator = 30;   // đổi theo sensor bạn

    return 0;
}



static int wn2640_get_frame_desc(struct v4l2_subdev *sd,
                                 unsigned int pad,
                                 struct v4l2_mbus_frame_desc *fd)
{
    struct wn2640_dev *sensor = to_wn2640_dev(sd);
    const struct v4l2_mbus_framefmt *fmt = &sensor->fmt;

    if (pad || !fd)
        return -EINVAL;

    memset(fd, 0, sizeof(*fd));

    fd->entry[0].flags = 0;
    fd->entry[0].pixelcode = fmt->code;

    fd->entry[0].bus.csi2.vc = 0;

    /* QUAN TRỌNG NHẤT */
    switch (fmt->code) {
    case MEDIA_BUS_FMT_UYVY8_1X16:
        fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_YUV422_8B;
        break;
    default:
        return -EINVAL;
    }

    fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
    fd->num_entries = 1;

    return 0;
}


static int wn2640_enum_mbus_code(struct v4l2_subdev *sd,
                                 struct v4l2_subdev_state *state,
                                 struct v4l2_subdev_mbus_code_enum *code)
{
    if (code->pad != 0)
        return -EINVAL;

    if (code->index > 0)
        return -EINVAL;

    code->code = MEDIA_BUS_FMT_UYVY8_1X16;
    return 0;
}
static int wn2640_set_fmt(struct v4l2_subdev *sd,
                          struct v4l2_subdev_state *sd_state,
                          struct v4l2_subdev_format *format)
{
    struct wn2640_dev *sensor = to_wn2640_dev(sd);
    struct v4l2_mbus_framefmt *mbus_fmt = &format->format;
    int ret = 0;

    if (format->pad != 0)
        return -EINVAL;

    mutex_lock(&sensor->lock);

    /* Không cho đổi format khi đang stream */
    if (sensor->streaming) {
        ret = -EBUSY;
        goto out;
    }

    /* Ép format đúng với sensor support */
    mbus_fmt->width  = 640;
    mbus_fmt->height = 512;
    mbus_fmt->code   = MEDIA_BUS_FMT_UYVY8_1X16;
    mbus_fmt->field  = V4L2_FIELD_NONE;
    mbus_fmt->colorspace = V4L2_COLORSPACE_SRGB;

    if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
        *v4l2_subdev_state_get_format(sd_state, 0) = *mbus_fmt;
        goto out;
    }

    /* Nếu pixel code thay đổi -> báo cho CSI biết */
    if (mbus_fmt->code != sensor->fmt.code)
        sensor->pending_fmt_change = true;

    /* Nếu resolution thay đổi -> cũng phải báo */
    if (mbus_fmt->width  != sensor->fmt.width ||
        mbus_fmt->height != sensor->fmt.height)
        sensor->pending_fmt_change = true;

    /* Cập nhật format hiện tại */
    sensor->fmt = *mbus_fmt;

out:
    mutex_unlock(&sensor->lock);
    return ret;
}



static int wn2640_get_fmt(struct v4l2_subdev *sd,
                          struct v4l2_subdev_state *sd_state,
                          struct v4l2_subdev_format *format)
{
    struct wn2640_dev *sensor = to_wn2640_dev(sd);
    struct v4l2_mbus_framefmt *fmt;

    if (format->pad != 0)
        return -EINVAL;

    mutex_lock(&sensor->lock);

    if (format->which == V4L2_SUBDEV_FORMAT_TRY)
        fmt = v4l2_subdev_state_get_format(sd_state, format->pad);
    else
        fmt = &sensor->fmt;

    format->format = *fmt;

    mutex_unlock(&sensor->lock);
    return 0;
}


static int wn2640_set_routing(struct v4l2_subdev *sd,
                              struct v4l2_subdev_state *state,
                              enum v4l2_subdev_format_whence which,
                              struct v4l2_subdev_krouting *routing)
{
    routing->num_routes = 1;

    routing->routes[0].sink_pad = 0;
    routing->routes[0].sink_stream = 0;
    routing->routes[0].source_pad = 0;
    routing->routes[0].source_stream = 0;
    routing->routes[0].flags = V4L2_SUBDEV_ROUTE_FL_ACTIVE;

    return 0;
}

static int wn2640_enum_frame_size(struct v4l2_subdev *sd,
                                  struct v4l2_subdev_state *sd_state,
                                  struct v4l2_subdev_frame_size_enum *fse)
{
    if (fse->pad != 0)
        return -EINVAL;

    /* Sensor chỉ support đúng 1 pixel format */
    if (fse->code != MEDIA_BUS_FMT_UYVY8_1X16)
        return -EINVAL;

    /* Chỉ có đúng 1 resolution */
    if (fse->index > 0)
        return -EINVAL;

    fse->min_width  = 640;
    fse->max_width  = 640;
    fse->min_height = 512;
    fse->max_height = 512;

    return 0;
}


static const struct v4l2_subdev_video_ops wn2640_video_ops = {
	.s_stream = wn2640_s_stream,
};

static int wn2640_set_mode(struct wn2640_dev *sensor) { return 0; }

static int wn2640_s_power(struct v4l2_subdev *sd, int on)
{
	return 0;
}

static const struct wn2640_pixfmt wn2640_yuyv_fmt = {
    .code       = MEDIA_BUS_FMT_UYVY8_1X16,
    .colorspace = V4L2_COLORSPACE_SRGB,
    .data_type  = MIPI_CSI2_DT_YUV422_8B,
};


static const struct v4l2_subdev_core_ops wn2640_core_ops = {
	.s_power = wn2640_s_power,
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static int wn2640_init_state(struct v4l2_subdev *sd,
                             struct v4l2_subdev_state *state)
{
    struct wn2640_dev *sensor = to_wn2640_dev(sd);
    struct v4l2_mbus_framefmt *fmt;

    fmt = v4l2_subdev_state_get_format(state, 0);
    *fmt = wn2640_default_fmt;

    return 0;
}



static const struct v4l2_subdev_pad_ops wn2640_pad_ops = {
    .enum_mbus_code = wn2640_enum_mbus_code,
    .get_fmt = wn2640_get_fmt,
    .set_fmt = wn2640_set_fmt,
    .enum_frame_size = wn2640_enum_frame_size,
    .enum_frame_interval = wn2640_enum_frame_interval,
    .get_frame_desc = wn2640_get_frame_desc,
    .set_routing = wn2640_set_routing,
};



static const struct v4l2_subdev_ops wn2640_subdev_ops = {
	.core = &wn2640_core_ops,
	.video = &wn2640_video_ops,
    .pad = &wn2640_pad_ops,
};

static const struct v4l2_subdev_internal_ops wn2640_internal_ops = {
	.init_state = wn2640_init_state,
};

static int wn2640_link_setup(struct media_entity *entity,
			   const struct media_pad *local,
			   const struct media_pad *remote, u32 flags)
{
	return 0;
}

static const struct media_entity_operations wn2640_sd_media_ops = {
	.link_setup = wn2640_link_setup,
};

static inline const struct wn2640_pixfmt *
wn2640_code_to_pixfmt(struct wn2640_dev *sensor, u32 code)
{
    return &wn2640_yuyv_fmt;
}


static int wn2640_set_framefmt(struct wn2640_dev *sensor,
                              struct v4l2_mbus_framefmt *format)
{
    int ret;

    format->code   = MEDIA_BUS_FMT_UYVY8_1X16;
    format->width  = 640;
    format->height = 512;
    format->field = V4L2_FIELD_NONE;


    ret = wn2640_write_reg(sensor,
                            VDCMD_BUFF_ADDR,
                            set_uyvy_format,
                            sizeof(set_uyvy_format));
    if (ret)
        return ret;

    sensor->fmt = *format;
    return 0;
}




static int wn2640_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct wn2640_dev *sensor = to_wn2640_dev(sd);
	struct device *dev = &sensor->i2c_client->dev;
	int ret = 0;

	if (enable) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			return ret;
	}

	mutex_lock(&sensor->lock);

	/* chỉ xử lý khi trạng thái thay đổi */
	if (sensor->streaming != enable) {

		if (enable) {
			if (sensor->pending_mode_change) {
				ret = wn2640_set_mode(sensor);
				if (ret)
					goto out;
				sensor->pending_mode_change = false;
			}

			if (sensor->pending_fmt_change) {
				ret = wn2640_set_framefmt(sensor, &sensor->fmt);
				if (ret)
					goto out;
				sensor->pending_fmt_change = false;
			}

			/* === CẤU HÌNH CHÍNH: bật MIPI output === */
			if (wn2640_is_csi2(sensor)) {
				ret = wn2640_write_reg(sensor,
						   VDCMD_BUFF_ADDR,
						   set_mipi_progressive_30fps_cmd,
						   sizeof(set_mipi_progressive_30fps_cmd));
				if (ret) {
					dev_err(dev,
						"failed to set MIPI progressive 30fps\n");
					goto out;
				}
			}
		}

		sensor->streaming = enable;
	}

out:
	mutex_unlock(&sensor->lock);

	if (!enable || ret) {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
	}

	return ret;
}





static int wn2640_write_reg(struct wn2640_dev*sensor, u16 reg, u8 *val, int length)
{
    struct i2c_client *client = sensor->i2c_client;
    struct i2c_msg msg;
    int ret;
    u8 *buf = (u8 *)devm_kzalloc(&client->dev, sizeof(u8)*(length +2), GFP_KERNEL);
    if(!buf) {
        dev_err(&client->dev, "kzalloc failed\n");
        return -ENOMEM;
    }

    buf[0] = reg >> 8 ;
    buf[1] = reg & 0xff;

    memcpy(buf +2, val, length);

    msg.addr = client->addr;
    msg.flags = client->flags;
    msg.buf = buf;
    msg.len = length +2;

    ret = i2c_transfer(client->adapter, &msg, 1);
    if (ret != 1) {
        dev_err(&client->dev, "i2c write failed reg=0x%04x\n", reg);
        return -EIO;
    }
    return 0;
}


static int __maybe_unused
wn2640_read_reg(struct wn2640_dev *sensor, u16 reg, u8 *val, int length)
{
    struct i2c_client *client = sensor->i2c_client;
    struct i2c_msg msg[2];
    u8 addr_buf[2];
    u8 *data_buf;
    int ret;

    if (!val || length <= 0)
        return -EINVAL;

    data_buf = kmalloc(length, GFP_KERNEL);
    if (!data_buf)
        return -ENOMEM;

    addr_buf[0] = reg >> 8;
    addr_buf[1] = reg & 0xff;

    msg[0].addr  = client->addr;
    msg[0].flags = 0;
    msg[0].buf   = addr_buf;
    msg[0].len   = 2;

    msg[1].addr  = client->addr;
    msg[1].flags = I2C_M_RD;
    msg[1].buf   = data_buf;
    msg[1].len   = length;

    ret = i2c_transfer(client->adapter, msg, 2);
    if (ret != 2) {
        dev_err(&client->dev,
                "i2c read failed reg=0x%04x\n", reg);
        kfree(data_buf);
        return -EIO;
    }

    *val = data_buf[0];

    kfree(data_buf);
    return 0;
}



static int wn2640_probe(struct i2c_client *client)
{
    struct device *dev = &client->dev;
    struct wn2640_dev *sensor;
    struct fwnode_handle *endpoint;
    int ret;

    sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
    if(!sensor)
        return -ENOMEM;

    sensor->i2c_client = client;

    endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(&client->dev), NULL);

    if (!endpoint) {
        dev_err(dev, "endpoint node not found\n");
        return -EINVAL;
    }

    ret = v4l2_fwnode_endpoint_parse(endpoint, &sensor->ep);
    fwnode_handle_put(endpoint);
    if(ret){
        dev_err(dev, "Could not parse endpoint\n");
        return ret;
    }
    
    if(sensor->ep.bus_type != V4L2_MBUS_CSI2_DPHY) {
        dev_err(dev, "only CSI2 supported\n");
        return -EINVAL;
    }

    sensor->fmt.code = MEDIA_BUS_FMT_UYVY8_1X16;
    sensor->fmt.width = 640 ;
    sensor->fmt.height = 512 ;
    sensor->fmt.field = V4L2_FIELD_NONE;
    sensor->fmt.colorspace = V4L2_COLORSPACE_SRGB;


    sensor->xclk = devm_clk_get(dev, "xclk");
    if (IS_ERR(sensor->xclk)){
        dev_err(dev, "failed to get xclk\n");
        return PTR_ERR(sensor->xclk);
    }

    ret = clk_prepare_enable(sensor->xclk);
    if(ret)
    return ret;

    v4l2_i2c_subdev_init(&sensor->sd, client, &wn2640_subdev_ops);

    sensor->sd.internal_ops = &wn2640_internal_ops;

    sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
                    V4L2_SUBDEV_FL_HAS_EVENTS;

    sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

    sensor->sd.entity.ops = &wn2640_sd_media_ops;
    sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

    ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
    if(ret)
        goto err_clk;


    mutex_init(&sensor->lock);

    ret = wn2640_init_controls(sensor);
    if (ret)
        goto err_media;

    pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
    
    ret = v4l2_async_register_subdev_sensor(&sensor->sd);
    if(ret)
        goto err_media;


    dev_info(dev, "WN2640 probe OK\n");
    return 0;

    err_media:
	media_entity_cleanup(&sensor->sd.entity);
    err_clk:
	clk_disable_unprepare(sensor->xclk);
	mutex_destroy(&sensor->lock);
	return ret;
};


static void wn2640_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct wn2640_dev *sensor = to_wn2640_dev(sd);
	struct device *dev = &client->dev;

	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
	pm_runtime_set_suspended(dev);

	v4l2_async_unregister_subdev(&sensor->sd);
	media_entity_cleanup(&sensor->sd.entity);
	mutex_destroy(&sensor->lock);
}


static const struct i2c_device_id wn2640_id[] = {
	{ "wn2640" },
	{}
};

MODULE_DEVICE_TABLE(i2c, wn2640_id);

static const struct of_device_id wn2640_dt_ids[] = {
	{ .compatible = "thermal,wn2640" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, wn2640_dt_ids);

static struct i2c_driver wn2640_i2c_driver = {
	.driver = {
		.name  = "wn2640",
        .owner = THIS_MODULE,
        .of_match_table = of_match_ptr(wn2640_dt_ids),
	},
	.id_table = wn2640_id,
	.probe    = wn2640_probe,
	.remove   = wn2640_remove,
};

module_i2c_driver(wn2640_i2c_driver);

MODULE_DESCRIPTION("THERMAL MIPI Camera Subdev Driver");
MODULE_AUTHOR("MINHVDP");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for OnePlus Dash charging. Included by oneplus_dash.c.
 *
 * Simulated are the MCU, bit by bit on its GPIOs, the registers of the fuel
 * gauge on an I2C bus, a USB Type-C port with a USB PD source, and the charger.
 * The drivers of gauge and port are the real ones.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/completion.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/machine.h>
#include <linux/irq_sim.h>
#include <linux/irqdomain.h>
#include <linux/usb/pd.h>
#include <linux/usb/role.h>

enum {
	SIM_RESET,
	SIM_SW1,
	SIM_SW2,
	SIM_CLK,
	SIM_DATA,
	SIM_NGPIO,
};

struct dash_sim {
	struct kunit *test;
	struct i2c_client *client;
	struct dash *dash;

	/* MCU */
	struct gpio_chip gc;
	struct irq_domain *domain;
	spinlock_t lock;		/* lines and MCU state */
	bool level[SIM_NGPIO];
	bool output[SIM_NGPIO];
	bool listening;
	unsigned int tx, tx_bits;
	unsigned int rx, rx_bits;
	struct completion answered;

	/* I2C bus with the gauge */
	struct i2c_adapter adapter;
	struct i2c_client *gauge;
	u16 gauge_regs[0x80];
	bool gauge_fail;
	unsigned int transfers;

	/* Charger */
	struct device *charger_dev;
	struct power_supply *charger;
	int usb_type;
	int input_ua;
	int check_ret;
	int start_ret;
	struct completion *check_blocks;
	bool direct;
	unsigned int starts;
	unsigned int stops;

	/* USB Type-C port and source */
	struct device *port_dev;
	struct tcpc_dev tcpc;
	struct tcpm_port *port;
	struct usb_role_switch *role_sw;
	enum usb_role usb_role;
	bool src_attached;
	bool src_vbus;
	bool src_pd;
	bool pd_rx;
	bool vbus_ignored;
	unsigned int src_msg_id;
	unsigned int hard_resets;
	unsigned int requests;
	unsigned int hard_reset_detach;	/* unplug at this one */
	struct delayed_work src_vbus_on;
	struct delayed_work src_caps;
	struct work_struct src_accept;
	struct work_struct src_vbus_off;
};

static const struct software_node sim_gauge_node = { .name = "dash-sim-gauge" };
static const struct software_node sim_charger_node = { .name = "dash-sim-charger" };

#define SIM_PDO_FLAGS	(PDO_FIXED_DUAL_ROLE | PDO_FIXED_USB_COMM | PDO_FIXED_DATA_SWAP)
static const u32 sim_source_pdos[] = { PDO_FIXED(5000, 1000, SIM_PDO_FLAGS) };
static const u32 sim_sink_pdos[] = { PDO_FIXED(5000, 3000, SIM_PDO_FLAGS) };

static const struct property_entry sim_usb_props[] = {
	PROPERTY_ENTRY_BOOL("usb-role-switch"),
	{ }
};

static const struct software_node sim_usb_node = {
	.name = "dash-sim-usb",
	.properties = sim_usb_props,
};

static const struct property_entry sim_port_props[] = {
	PROPERTY_ENTRY_REF("usb-role-switch", &sim_usb_node),
	PROPERTY_ENTRY_STRING("power-role", "dual"),
	PROPERTY_ENTRY_STRING("try-power-role", "sink"),
	PROPERTY_ENTRY_STRING("data-role", "dual"),
	PROPERTY_ENTRY_BOOL("self-powered"),
	PROPERTY_ENTRY_U32_ARRAY("source-pdos", sim_source_pdos),
	PROPERTY_ENTRY_U32_ARRAY("sink-pdos", sim_sink_pdos),
	PROPERTY_ENTRY_U32("op-sink-microwatt", 5000000),
	{ }
};

static const struct software_node sim_port_node = {
	.name = "dash-sim-port",
	.properties = sim_port_props,
};

static const struct property_entry sim_dash_props[] = {
	PROPERTY_ENTRY_REF("oneplus,fuel-gauge", &sim_gauge_node),
	PROPERTY_ENTRY_REF("oneplus,charger", &sim_charger_node),
	PROPERTY_ENTRY_REF("oneplus,usb-c-port", &sim_port_node),
	{ }
};

static const struct software_node sim_dash_node = {
	.name = "dash-sim",
	.properties = sim_dash_props,
};

static const struct software_node *sim_nodes[] = {
	&sim_gauge_node, &sim_charger_node, &sim_usb_node, &sim_port_node,
	&sim_dash_node, NULL
};

static struct gpiod_lookup_table sim_gpios = {
	.dev_id = "i2c-dash-sim",
	.table = {
		GPIO_LOOKUP("dash-sim", SIM_RESET, "reset", GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("dash-sim", SIM_SW1, "switch", 0, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP_IDX("dash-sim", SIM_SW2, "switch", 1, GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP("dash-sim", SIM_CLK, "clk", GPIO_ACTIVE_HIGH),
		GPIO_LOOKUP("dash-sim", SIM_DATA, "data", GPIO_ACTIVE_HIGH),
		{ }
	},
};

/* ---- MCU ---- */

static bool sim_mcu_connected(struct dash_sim *sim)
{
	return READ_ONCE(sim->level[SIM_SW1]) && READ_ONCE(sim->level[SIM_SW2]);
}

static int sim_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct dash_sim *sim = gpiochip_get_data(gc);

	return sim->output[offset] ? GPIO_LINE_DIRECTION_OUT :
				     GPIO_LINE_DIRECTION_IN;
}

static int sim_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct dash_sim *sim = gpiochip_get_data(gc);

	return READ_ONCE(sim->level[offset]);
}

static int sim_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct dash_sim *sim = gpiochip_get_data(gc);
	bool was;

	guard(spinlock_irqsave)(&sim->lock);
	was = sim->level[offset];
	sim->level[offset] = value;
	if (offset != SIM_CLK || was == !!value)
		return 0;

	if (!value && !sim->output[SIM_DATA] && sim->tx_bits) {
		sim->tx_bits--;
		sim->level[SIM_DATA] = sim->tx >> sim->tx_bits & 1;
	} else if (value && sim->output[SIM_DATA]) {
		sim->rx = sim->rx << 1 | sim->level[SIM_DATA];
		if (++sim->rx_bits == DASH_ANSWER_BITS)
			complete(&sim->answered);
	}

	return 0;
}

static int sim_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct dash_sim *sim = gpiochip_get_data(gc);

	guard(spinlock_irqsave)(&sim->lock);
	sim->output[offset] = false;

	return 0;
}

static int sim_gpio_direction_output(struct gpio_chip *gc, unsigned int offset,
				     int value)
{
	struct dash_sim *sim = gpiochip_get_data(gc);

	scoped_guard(spinlock_irqsave, &sim->lock) {
		sim->output[offset] = true;
		if (offset == SIM_DATA) {
			sim->rx = 0;
			sim->rx_bits = 0;
		}
	}

	return sim_gpio_set(gc, offset, value);
}

static int sim_gpio_to_irq(struct gpio_chip *gc, unsigned int offset)
{
	struct dash_sim *sim = gpiochip_get_data(gc);

	return irq_create_mapping(sim->domain, offset);
}

static int sim_irq_requested(struct irq_domain *domain, irq_hw_number_t hwirq,
			     void *data)
{
	struct dash_sim *sim = data;

	WRITE_ONCE(sim->listening, true);
	return 0;
}

static void sim_irq_released(struct irq_domain *domain, irq_hw_number_t hwirq,
			     void *data)
{
	struct dash_sim *sim = data;

	WRITE_ONCE(sim->listening, false);
}

static const struct irq_sim_ops sim_irq_ops = {
	.irq_sim_irq_requested = sim_irq_requested,
	.irq_sim_irq_released = sim_irq_released,
};

#define sim_wait(cond, ms)						\
({									\
	unsigned long __end = jiffies + msecs_to_jiffies(ms);		\
	bool __ok;							\
									\
	while (!(__ok = (cond)) && time_before(jiffies, __end))		\
		usleep_range(1000, 2000);				\
	__ok;								\
})

/*
 * Sends a message as soon as the driver listens, the MCU is out of reset and the
 * clock allows the next one
 */
static void sim_send(struct dash_sim *sim, unsigned int msg)
{
	int irq = irq_find_mapping(sim->domain, SIM_DATA);

	KUNIT_ASSERT_TRUE_MSG(sim->test,
			      sim_wait(READ_ONCE(sim->listening) &&
				       READ_ONCE(sim->level[SIM_CLK]) &&
				       !READ_ONCE(sim->level[SIM_RESET]) &&
				       sim_mcu_connected(sim), 5000),
			      "driver does not listen for %#x", msg);
	/*
	 * The start of the MCU. The driver drops everything in the first 5 ms
	 * after the reset, which takes longer on a busy host.
	 */
	msleep(50);

	scoped_guard(spinlock_irqsave, &sim->lock) {
		sim->tx = msg;
		sim->tx_bits = DASH_MSG_BITS;
	}
	reinit_completion(&sim->answered);
	/* The next message has to wait until the driver listens again */
	WRITE_ONCE(sim->listening, false);
	irq_set_irqchip_state(irq, IRQCHIP_STATE_PENDING, true);
}

/* Sends a message and returns the answer, or -ETIMEDOUT if there is none */
static int sim_ask(struct dash_sim *sim, unsigned int msg)
{
	sim_send(sim, msg);
	if (!wait_for_completion_timeout(&sim->answered, msecs_to_jiffies(500)))
		return -ETIMEDOUT;

	return sim->rx;
}

/* ---- Gauge, a bq27411 ---- */

#define SIM_REG_TEMP	0x02
#define SIM_REG_VOLT	0x04
#define SIM_REG_AI	0x10
#define SIM_REG_SOC	0x1c

static void sim_battery(struct dash_sim *sim, int decicelsius, int mv, int ma,
			int percent)
{
	sim->gauge_regs[SIM_REG_TEMP] = decicelsius + 2731;
	sim->gauge_regs[SIM_REG_VOLT] = mv;
	sim->gauge_regs[SIM_REG_AI] = ma;
	sim->gauge_regs[SIM_REG_SOC] = percent;
}

static int sim_i2c_xfer(struct i2c_adapter *adapter, struct i2c_msg *msgs, int num)
{
	struct dash_sim *sim = i2c_get_adapdata(adapter);
	u16 val;
	int i;

	sim->transfers++;
	if (sim->gauge_fail || msgs[0].addr != 0x55)
		return -ENXIO;
	if (num == 2 && (msgs[1].flags & I2C_M_RD)) {
		val = sim->gauge_regs[msgs[0].buf[0] & 0x7f];
		for (i = 0; i < msgs[1].len; i++)
			msgs[1].buf[i] = i < 2 ? val >> (8 * i) : 0;
	}

	return num;
}

static u32 sim_i2c_functionality(struct i2c_adapter *adapter)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm sim_i2c_algo = {
	.master_xfer = sim_i2c_xfer,
	.functionality = sim_i2c_functionality,
};

/* ---- Charger ---- */

static const enum power_supply_property sim_charger_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int sim_charger_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct dash_sim *sim = power_supply_get_drvdata(psy);

	if (psp == POWER_SUPPLY_PROP_PRESENT)
		val->intval = sim->src_attached && sim->src_vbus;
	else if (psp == POWER_SUPPLY_PROP_CURRENT_MAX)
		val->intval = sim->input_ua;
	else
		val->intval = sim->usb_type;
	return 0;
}

static const struct power_supply_desc sim_charger_desc = {
	.name = "dash-sim-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP),
	.properties = sim_charger_properties,
	.num_properties = ARRAY_SIZE(sim_charger_properties),
	.get_property = sim_charger_get_property,
};

static int sim_charger_check(struct power_supply *psy)
{
	struct dash_sim *sim = power_supply_get_drvdata(psy);

	if (sim->direct && sim->check_blocks)
		wait_for_completion(sim->check_blocks);
	return sim->check_ret;
}

static int sim_charger_start(struct power_supply *psy)
{
	struct dash_sim *sim = power_supply_get_drvdata(psy);

	if (sim->start_ret)
		return sim->start_ret;
	sim->starts++;
	sim->direct = true;
	return 0;
}

static void sim_charger_stop(struct power_supply *psy)
{
	struct dash_sim *sim = power_supply_get_drvdata(psy);

	/* The charger must not work against an adapter on the battery */
	KUNIT_EXPECT_FALSE(sim->test, sim_mcu_connected(sim));
	if (sim->direct)
		sim->stops++;
	sim->direct = false;
}

static const struct dash_charger_ops sim_charger_ops = {
	.check = sim_charger_check,
	.start = sim_charger_start,
	.stop = sim_charger_stop,
};

/* ---- USB Type-C port, connected to a source ---- */

#define tcpc_to_sim(t)	container_of(t, struct dash_sim, tcpc)

static void sim_plug(struct dash_sim *sim, bool pd)
{
	sim->src_pd = pd;
	sim->src_vbus = true;
	sim->src_attached = true;
	tcpm_cc_change(sim->port);
	tcpm_vbus_change(sim->port);
	schedule_delayed_work(&sim->src_caps, msecs_to_jiffies(100));
	power_supply_changed(sim->charger);
}

static void sim_unplug(struct dash_sim *sim)
{
	sim->src_attached = false;
	cancel_delayed_work(&sim->src_vbus_on);
	cancel_delayed_work(&sim->src_caps);
	tcpm_cc_change(sim->port);
	tcpm_vbus_change(sim->port);
	power_supply_changed(sim->charger);
}

/* With VBUS at the battery voltage the port does not see it any more */
static void sim_vbus(struct dash_sim *sim, bool on)
{
	sim->src_vbus = on;
	tcpm_vbus_change(sim->port);
	power_supply_changed(sim->charger);
}

static void sim_src_send(struct dash_sim *sim, int type, u32 pdo, int count)
{
	struct pd_message msg = {
		.header = PD_HEADER_LE(type, TYPEC_SOURCE, TYPEC_HOST, PD_REV20,
				       sim->src_msg_id, count),
	};

	sim->src_msg_id = (sim->src_msg_id + 1) & PD_HEADER_ID_MASK;
	msg.payload[0] = cpu_to_le32(pdo);
	tcpm_pd_receive(sim->port, &msg, TCPC_TX_SOP);
}

static void sim_src_caps_work(struct work_struct *work)
{
	struct dash_sim *sim = container_of(work, struct dash_sim, src_caps.work);

	if (!sim->src_pd || !sim->src_attached)
		return;
	/* Without an acknowledge a source tries again */
	if (READ_ONCE(sim->pd_rx))
		sim_src_send(sim, PD_DATA_SOURCE_CAP,
			     PDO_FIXED(5000, 3000, PDO_FIXED_USB_COMM), 1);
	else
		schedule_delayed_work(&sim->src_caps, msecs_to_jiffies(50));
}

static void sim_src_accept_work(struct work_struct *work)
{
	struct dash_sim *sim = container_of(work, struct dash_sim, src_accept);

	sim->requests++;
	msleep(20);
	sim_src_send(sim, PD_CTRL_ACCEPT, 0, 0);
	msleep(50);
	sim_src_send(sim, PD_CTRL_PS_RDY, 0, 0);
}

static void sim_src_vbus_off_work(struct work_struct *work)
{
	struct dash_sim *sim = container_of(work, struct dash_sim, src_vbus_off);

	msleep(20);
	sim_vbus(sim, false);
	if (sim->hard_resets == sim->hard_reset_detach) {
		sim_unplug(sim);
		return;
	}
	schedule_delayed_work(&sim->src_vbus_on, msecs_to_jiffies(400));
}

static void sim_src_vbus_on_work(struct work_struct *work)
{
	struct dash_sim *sim = container_of(work, struct dash_sim, src_vbus_on.work);

	sim->src_msg_id = 0;
	sim_vbus(sim, true);
	schedule_delayed_work(&sim->src_caps, msecs_to_jiffies(100));
}

static int sim_tcpc_init(struct tcpc_dev *tcpc)
{
	return 0;
}

static int sim_tcpc_get_vbus(struct tcpc_dev *tcpc)
{
	struct dash_sim *sim = tcpc_to_sim(tcpc);

	return sim->src_attached && sim->src_vbus;
}

static int sim_tcpc_set_cc(struct tcpc_dev *tcpc, enum typec_cc_status cc)
{
	return 0;
}

static int sim_tcpc_get_cc(struct tcpc_dev *tcpc, enum typec_cc_status *cc1,
			   enum typec_cc_status *cc2)
{
	struct dash_sim *sim = tcpc_to_sim(tcpc);

	*cc1 = sim->src_attached ? TYPEC_CC_RP_3_0 : TYPEC_CC_OPEN;
	*cc2 = TYPEC_CC_OPEN;
	return 0;
}

static int sim_tcpc_set_polarity(struct tcpc_dev *tcpc,
				 enum typec_cc_polarity polarity)
{
	return 0;
}

static int sim_tcpc_set_on(struct tcpc_dev *tcpc, bool on)
{
	return 0;
}

static int sim_tcpc_set_pd_rx(struct tcpc_dev *tcpc, bool on)
{
	struct dash_sim *sim = tcpc_to_sim(tcpc);

	WRITE_ONCE(sim->pd_rx, on);
	return 0;
}

static int sim_tcpc_set_vbus(struct tcpc_dev *tcpc, bool on, bool charge)
{
	struct dash_sim *sim = tcpc_to_sim(tcpc);

	/* Never a source, whatever happens */
	KUNIT_EXPECT_FALSE(sim->test, on);
	return 0;
}

static int sim_tcpc_set_roles(struct tcpc_dev *tcpc, bool attached,
			      enum typec_role role, enum typec_data_role data)
{
	return 0;
}

static int sim_tcpc_start_toggling(struct tcpc_dev *tcpc,
				   enum typec_port_type port_type,
				   enum typec_cc_status cc)
{
	struct dash_sim *sim = tcpc_to_sim(tcpc);

	/* The hardware finds a source that is still there again */
	if (sim->src_attached && sim->port) {
		tcpm_cc_change(sim->port);
		tcpm_vbus_change(sim->port);
	}
	return 0;
}

static int sim_tcpc_pd_transmit(struct tcpc_dev *tcpc,
				enum tcpm_transmit_type type,
				const struct pd_message *msg,
				unsigned int negotiated_rev)
{
	struct dash_sim *sim = tcpc_to_sim(tcpc);
	bool answers = sim->src_attached && sim->src_pd;

	if (type == TCPC_TX_HARD_RESET) {
		sim->hard_resets++;
		if (answers)
			schedule_work(&sim->src_vbus_off);
		tcpm_pd_transmit_complete(sim->port, TCPC_TX_SUCCESS);
		return 0;
	}

	if (type == TCPC_TX_SOP && answers) {
		if (pd_header_cnt_le(msg->header) &&
		    pd_header_type_le(msg->header) == PD_DATA_REQUEST)
			schedule_work(&sim->src_accept);
		tcpm_pd_transmit_complete(sim->port, TCPC_TX_SUCCESS);
	} else {
		tcpm_pd_transmit_complete(sim->port, TCPC_TX_FAILED);
	}

	return 0;
}

static int sim_tcpc_ignore_vbus_loss(struct tcpc_dev *tcpc, bool ignore)
{
	struct dash_sim *sim = tcpc_to_sim(tcpc);

	WRITE_ONCE(sim->vbus_ignored, ignore);
	return 0;
}

static int sim_set_usb_role(struct usb_role_switch *sw, enum usb_role role)
{
	struct dash_sim *sim = usb_role_switch_get_drvdata(sw);

	WRITE_ONCE(sim->usb_role, role);
	return 0;
}

static int sim_port_get(struct dash_sim *sim, enum power_supply_property psp)
{
	int val = -1;

	dash_get(sim->dash->port, psp, &val);
	return val;
}

static bool sim_port_online(struct dash_sim *sim)
{
	return sim_port_get(sim, POWER_SUPPLY_PROP_ONLINE) == 1;
}

static bool sim_port_has_contract(struct dash_sim *sim)
{
	return sim_port_online(sim) &&
	       sim_port_get(sim, POWER_SUPPLY_PROP_USB_TYPE) == POWER_SUPPLY_USB_TYPE_PD;
}

/* ---- Setup ---- */

static void sim_remove_gpiochip(void *data)
{
	gpiochip_remove(data);
}

static void sim_remove_gpios(void *data)
{
	gpiod_remove_lookup_table(data);
}

static void sim_remove_adapter(void *data)
{
	i2c_del_adapter(data);
}

static void sim_unregister_port(void *data)
{
	struct dash_sim *sim = data;

	sim->src_attached = false;
	cancel_delayed_work_sync(&sim->src_caps);
	cancel_work_sync(&sim->src_vbus_off);
	cancel_delayed_work_sync(&sim->src_vbus_on);
	cancel_delayed_work_sync(&sim->src_caps);
	cancel_work_sync(&sim->src_accept);
	tcpm_unregister_port(sim->port);
}

static void sim_unregister_role_switch(void *data)
{
	usb_role_switch_unregister(data);
}

static void sim_unregister_nodes(void *data)
{
	software_node_unregister_node_group(sim_nodes);
}

static void sim_remove_node(void *data)
{
	struct device *dev = data;

	dev_fwnode(dev)->dev = NULL;
	device_remove_software_node(dev);
}

static struct device *sim_device(struct kunit *test, const char *name,
				 const struct software_node *node)
{
	struct device *dev = kunit_device_register(test, name);

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_EQ(test, device_add_software_node(dev, node), 0);
	KUNIT_ASSERT_EQ(test, devm_add_action_or_reset(dev, sim_remove_node, dev), 0);
	/* Too late for device_add() to do this. Lets consumers find the device. */
	software_node_fwnode(node)->dev = dev;
	return dev;
}

static void sim_set_enable(bool on)
{
	const struct kernel_param kp = { .arg = &enable };

	dash_set_enable(on ? "1" : "0", &kp);
}

static int sim_init(struct kunit *test)
{
	struct i2c_board_info gauge_info = {
		I2C_BOARD_INFO("bq27411", 0x55),
		.swnode = &sim_gauge_node,
	};
	struct i2c_board_info dash_info = {
		I2C_BOARD_INFO("enchilada-dash", 0x26),
		.dev_name = "dash-sim",
		.swnode = &sim_dash_node,
	};
	struct usb_role_switch_desc role_desc = {
		.set = sim_set_usb_role,
	};
	struct power_supply_config cfg = {};
	struct dash_sim *sim;
	struct device *dev;

	sim = kunit_kzalloc(test, sizeof(*sim), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sim);
	sim->test = test;
	test->priv = sim;
	spin_lock_init(&sim->lock);
	init_completion(&sim->answered);
	INIT_WORK(&sim->src_accept, sim_src_accept_work);
	INIT_WORK(&sim->src_vbus_off, sim_src_vbus_off_work);
	INIT_DELAYED_WORK(&sim->src_vbus_on, sim_src_vbus_on_work);
	INIT_DELAYED_WORK(&sim->src_caps, sim_src_caps_work);
	enable = false;
	detect_only = false;
	reduced_current = false;
	time_limit = 3600;

	KUNIT_ASSERT_EQ(test, software_node_register_node_group(sim_nodes), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sim_unregister_nodes,
							NULL), 0);
	dev = kunit_device_register(test, "dash-sim-mcu");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	sim->domain = devm_irq_domain_create_sim_full(dev, NULL, SIM_NGPIO,
						      &sim_irq_ops, sim);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim->domain);
	/* As if a crashed kernel had left them */
	sim->level[SIM_SW1] = true;
	sim->level[SIM_SW2] = true;
	sim->gc = (struct gpio_chip) {
		.label = "dash-sim",
		.parent = dev,
		.owner = THIS_MODULE,
		.base = -1,
		.ngpio = SIM_NGPIO,
		.get_direction = sim_gpio_get_direction,
		.direction_input = sim_gpio_direction_input,
		.direction_output = sim_gpio_direction_output,
		.get = sim_gpio_get,
		.set = sim_gpio_set,
		.to_irq = sim_gpio_to_irq,
	};
	KUNIT_ASSERT_EQ(test, gpiochip_add_data(&sim->gc, sim), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sim_remove_gpiochip,
							&sim->gc), 0);
	gpiod_add_lookup_table(&sim_gpios);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sim_remove_gpios,
							&sim_gpios), 0);

	sim->charger_dev = sim_device(test, "dash-sim-charger", &sim_charger_node);
	sim->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
	sim->input_ua = 1500000;
	cfg.drv_data = sim;
	sim->charger = devm_power_supply_register(sim->charger_dev,
						  &sim_charger_desc, &cfg);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim->charger);

	role_desc.fwnode = software_node_fwnode(&sim_usb_node);
	role_desc.driver_data = sim;
	sim->role_sw = usb_role_switch_register(sim->charger_dev, &role_desc);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim->role_sw);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sim_unregister_role_switch,
							sim->role_sw), 0);

	sim->port_dev = sim_device(test, "dash-sim-port", &sim_port_node);
	sim->tcpc = (struct tcpc_dev) {
		.fwnode = dev_fwnode(sim->port_dev),
		.init = sim_tcpc_init,
		.get_vbus = sim_tcpc_get_vbus,
		.set_cc = sim_tcpc_set_cc,
		.get_cc = sim_tcpc_get_cc,
		.set_polarity = sim_tcpc_set_polarity,
		.set_vconn = sim_tcpc_set_on,
		.set_vbus = sim_tcpc_set_vbus,
		.set_pd_rx = sim_tcpc_set_pd_rx,
		.set_roles = sim_tcpc_set_roles,
		.start_toggling = sim_tcpc_start_toggling,
		.pd_transmit = sim_tcpc_pd_transmit,
		.ignore_vbus_loss = sim_tcpc_ignore_vbus_loss,
	};
	sim->port = tcpm_register_port(sim->port_dev, &sim->tcpc);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim->port);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sim_unregister_port,
							sim), 0);

	sim_battery(sim, 250, 3900, -300, 50);
	sim->adapter.owner = THIS_MODULE;
	sim->adapter.algo = &sim_i2c_algo;
	strscpy(sim->adapter.name, "dash-sim");
	i2c_set_adapdata(&sim->adapter, sim);
	KUNIT_ASSERT_EQ(test, i2c_add_adapter(&sim->adapter), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sim_remove_adapter,
							&sim->adapter), 0);
	sim->gauge = i2c_new_client_device(&sim->adapter, &gauge_info);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim->gauge);
	sim->client = i2c_new_client_device(&sim->adapter, &dash_info);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim->client);
	sim->dash = i2c_get_clientdata(sim->client);
	KUNIT_ASSERT_NOT_NULL(test, sim->dash);

	/* Probe has taken the data lines away from the MCU */
	KUNIT_ASSERT_FALSE(test, sim->level[SIM_SW1] || sim->level[SIM_SW2]);
	KUNIT_ASSERT_FALSE(test, sim->level[SIM_RESET]);

	sim->dash->charger_ops = &sim_charger_ops;
	sim->dash->timing = (struct dash_timing) {
		.detect = 1200,
		.watchdog = 1500,
		.settle = 300,
		.retry = 700,
		.cooldown = 900,
		.unplug = 800,
		.pd_off = 1500,
	};

	return 0;
}

static void sim_exit(struct kunit *test)
{
	enable = false;
	detect_only = false;
	reduced_current = false;
	time_limit = 5400;
}

/* ---- Helpers of the tests ---- */

static bool sim_online(struct dash_sim *sim)
{
	int val = -1;

	dash_get(sim->dash->psy, POWER_SUPPLY_PROP_ONLINE, &val);
	return val == 1;
}

/* A source without USB PD, up to the point where the MCU gets the data lines */
static void sim_connect(struct dash_sim *sim)
{
	sim_plug(sim, false);
	sim_set_enable(true);
	KUNIT_ASSERT_TRUE(sim->test, sim_wait(sim_mcu_connected(sim), 15000));
}

static void sim_start(struct dash_sim *sim)
{
	struct kunit *test = sim->test;

	sim_connect(sim);
	KUNIT_EXPECT_EQ(test, sim->usb_role, USB_ROLE_DEVICE);
	KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_TRUE(test, sim->direct);
	KUNIT_EXPECT_TRUE(test, sim->vbus_ignored);
	KUNIT_EXPECT_EQ(test, sim->usb_role, USB_ROLE_NONE);
	/* From the permission on, not only with the first current */
	KUNIT_EXPECT_TRUE(test, sim_online(sim));
	KUNIT_EXPECT_EQ(test, power_supply_am_i_supplied(sim->dash->gauge), 1);

	sim_battery(sim, 270, 3950, 3500, 51);
	KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_TRUE(test, sim_online(sim));
}

/* The data lines are gone at once and everything else has been taken back */
static void sim_expect_stopped(struct dash_sim *sim)
{
	struct kunit *test = sim->test;

	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 100));
	KUNIT_EXPECT_TRUE(test, sim_wait(READ_ONCE(sim->dash->state) == DASH_IDLE,
					 2000));
	KUNIT_EXPECT_FALSE(test, sim_online(sim));
	KUNIT_EXPECT_EQ(test, power_supply_am_i_supplied(sim->dash->gauge), 0);
	KUNIT_EXPECT_FALSE(test, sim->direct);
	KUNIT_EXPECT_FALSE(test, sim->vbus_ignored);
	KUNIT_EXPECT_EQ(test, sim->stops, sim->starts);
	KUNIT_EXPECT_FALSE(test, sim->level[SIM_RESET]);
}

/* No further try, although nothing else speaks against it */
static void sim_expect_no_retry(struct dash_sim *sim)
{
	sim_battery(sim, 250, 3900, -300, 50);
	KUNIT_EXPECT_FALSE(sim->test, sim_wait(sim_mcu_connected(sim), 1500));
}

static void sim_expect_retry(struct dash_sim *sim)
{
	sim_battery(sim, 250, 3900, -300, 50);
	KUNIT_EXPECT_TRUE(sim->test, sim_wait(sim_mcu_connected(sim), 3000));
}

/* ---- Tests ---- */

static void dash_test_normal(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	unsigned int transfers;
	int i, val;

	sim_start(sim);

	/* Nobody but the driver reads the gauge */
	msleep(50);
	transfers = sim->transfers;
	sim_battery(sim, 280, 4000, 3600, 52);
	for (i = 0; i < 3; i++) {
		KUNIT_EXPECT_EQ(test, dash_get(sim->dash->gauge,
					POWER_SUPPLY_PROP_CURRENT_NOW, &val), 0);
		KUNIT_EXPECT_EQ(test, val, 3500000);
	}
	KUNIT_EXPECT_EQ(test, sim->transfers, transfers);

	for (i = 0; i < 5; i++)
		KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY),
				DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, dash_get(sim->dash->gauge,
				       POWER_SUPPLY_PROP_CURRENT_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 3600000);
	KUNIT_EXPECT_EQ(test, dash_prepare(&sim->client->dev), -EBUSY);

	sim_battery(sim, 300, 4300, 2000, DASH_CAPACITY_END);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
	KUNIT_EXPECT_EQ(test, dash_prepare(&sim->client->dev), 0);
	KUNIT_EXPECT_EQ(test, sim->starts, 1);

	/* The gauge is on its bus again */
	sim_battery(sim, 250, 3900, -300, 50);
	KUNIT_EXPECT_EQ(test, dash_get(sim->dash->gauge,
				       POWER_SUPPLY_PROP_CURRENT_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, -300000);
	sim_expect_no_retry(sim);
	KUNIT_EXPECT_EQ(test, sim->usb_role, USB_ROLE_NONE);

	/* The next plug-in may again */
	sim_unplug(sim);
	msleep(1200);
	sim_plug(sim, false);
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_mcu_connected(sim), 15000));
	KUNIT_EXPECT_EQ(test, sim->usb_role, USB_ROLE_DEVICE);
}

static void dash_test_adapter_id(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_connect(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER_ID), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim->starts, 0);
	/* The same value as a message would be something else */
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER_UPDATE), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim->starts, 1);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_CHARGED), -ETIMEDOUT);
	sim_expect_stopped(sim);

	sim_unplug(sim);
	msleep(1200);
	sim_connect(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER_ID), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, 0x7f), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, sim->starts, 1);
}

/* The adapter identifies itself after the start */
static void dash_test_adapter_id_late(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_connect(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim->starts, 1);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER_ID), DASH_ANSWER_ALLOW);
	/* An adapter without an ID */
	KUNIT_EXPECT_EQ(test, sim_ask(sim, 0x00), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim->starts, 1);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER_ID), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
}

/* Off by default, and no attempt with anything but a dedicated charger */
static void dash_test_not_wanted(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_plug(sim, true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
	msleep(500);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));

	sim->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
	sim_set_enable(true);
	msleep(500);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));
	sim->usb_type = POWER_SUPPLY_USB_TYPE_CDP;
	sim_set_enable(true);
	msleep(500);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));

	/* The charge limit of the charger, for instance */
	sim->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
	sim->check_ret = -EPERM;
	sim_set_enable(true);
	msleep(500);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));

	/* None of this has cost the contract */
	KUNIT_EXPECT_TRUE(test, sim_port_has_contract(sim));
	KUNIT_EXPECT_EQ(test, sim->hard_resets, 0);
}

static void dash_test_detect_only(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	detect_only = true;
	sim_connect(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
	KUNIT_EXPECT_EQ(test, sim->starts, 0);
	sim_expect_no_retry(sim);
}

/* The battery: temperature, voltage, current, capacity */
struct dash_battery_case {
	const char *name;
	int temp, mv, ma, soc;
	bool ok;
	bool reduced;
};

static const struct dash_battery_case dash_start_cases[] = {
	{ "lower temperature limit", 165, 3900, -300, 50, true },
	{ "too cold", 164, 3900, -300, 50, false },
	{ "upper temperature limit", 430, 3900, -300, 50, true },
	{ "too hot", 431, 3900, -300, 50, false },
	{ "almost charged", 250, 3900, -300, 89, true },
	{ "charged", 250, 3900, -300, 90, false },
	{ "voltage too low", 250, 3449, -300, 1, false },
	{ "voltage too high", 250, 4401, -300, 50, false },
};

static const struct dash_battery_case dash_run_cases[] = {
	{ "lower temperature limit", 125, 3900, 3500, 50, true },
	{ "too cold", 124, 3900, 3500, 50, false },
	{ "upper temperature limit", 430, 3900, 3500, 50, true },
	{ "too hot", 431, 3900, 3500, 50, false },
	{ "current limit", 250, 3900, 4500, 50, true },
	{ "current too high", 250, 3900, 4501, 50, false },
	{ "voltage below reduction", 250, 4349, 3500, 50, true },
	{ "voltage reduces", 250, 4350, 3500, 50, true, true },
	{ "voltage limit", 250, 4400, 3500, 50, true, true },
	{ "voltage too high", 250, 4401, 3500, 50, false },
	{ "capacity below reduction", 250, 4100, 3500, 79, true },
	{ "capacity reduces", 250, 4100, 3500, 80, true, true },
	{ "almost charged", 250, 4300, 2000, 94, true, true },
	{ "charged", 250, 4300, 2000, 95, false },
};

static void dash_battery_case_desc(const struct dash_battery_case *c, char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(dash_start, dash_start_cases, dash_battery_case_desc);
KUNIT_ARRAY_PARAM(dash_run, dash_run_cases, dash_battery_case_desc);

static void dash_test_battery_start(struct kunit *test)
{
	const struct dash_battery_case *c = test->param_value;
	struct dash_sim *sim = test->priv;

	sim_battery(sim, c->temp, c->mv, c->ma, c->soc);
	/* The driver of the gauge keeps the capacity for 5 s */
	msleep(5100);
	sim_plug(sim, false);
	sim_set_enable(true);
	KUNIT_EXPECT_EQ(test, sim_wait(sim_mcu_connected(sim), 7000), c->ok);
	if (c->ok)
		KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER),
				DASH_ANSWER_ALLOW);
	else
		KUNIT_EXPECT_EQ(test, sim->starts, 0);
}

/* The battery leaves the limits between the detection and the permission */
static void dash_test_battery_permission(struct kunit *test)
{
	const struct dash_battery_case *c = test->param_value;
	struct dash_sim *sim = test->priv;

	sim_connect(sim);
	/* The adapter takes its time, the capacity is read again */
	sim->dash->timing.detect = 10000;
	sim->dash->deadline = jiffies + msecs_to_jiffies(10000);
	sim_battery(sim, c->temp, c->mv, c->ma, c->soc);
	msleep(5100);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER),
			c->ok ? DASH_ANSWER_ALLOW : DASH_ANSWER_REJECT);
	KUNIT_EXPECT_EQ(test, sim->starts, c->ok ? 1 : 0);
}

static void dash_test_battery_run(struct kunit *test)
{
	const struct dash_battery_case *c = test->param_value;
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim_battery(sim, c->temp, c->mv, c->ma, c->soc);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY),
			!c->ok ? DASH_ANSWER_REJECT :
			c->reduced ? DASH_ANSWER_REDUCED : DASH_ANSWER_ALLOW);
	if (!c->ok)
		sim_expect_stopped(sim);
}

/* Less current stays until the next start, or as long as the parameter is set */
static void dash_test_reduced(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	reduced_current = true;
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REDUCED);
	reduced_current = false;
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);

	sim_battery(sim, 300, 4350, 3500, 70);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REDUCED);
	sim_battery(sim, 300, 4250, 2000, 70);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REDUCED);

	sim_unplug(sim);
	KUNIT_ASSERT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 5000));
	msleep(1200);
	sim_start(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
}

/* Where the charger gets enough current, it takes over instead */
static void dash_test_charger_faster(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim->input_ua = DASH_CHARGER_FAST_UA;
	sim_start(sim);
	sim_battery(sim, 300, 4349, 2600, 79);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	/* Asked for, so it stays */
	reduced_current = true;
	sim_battery(sim, 300, 4200, 1600, 80);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REDUCED);
	sim_unplug(sim);
	KUNIT_ASSERT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 5000));

	reduced_current = false;
	sim_battery(sim, 250, 3900, -300, 50);
	/* The driver of the gauge keeps the capacity for 5 s */
	msleep(5100);
	sim_start(sim);
	sim_battery(sim, 300, 4350, 2600, 60);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
	sim_expect_no_retry(sim);
	sim_unplug(sim);

	/* Not even started */
	sim_battery(sim, 250, 4100, -300, 80);
	msleep(5100);
	sim_plug(sim, false);
	KUNIT_EXPECT_FALSE(test, sim_wait(sim_mcu_connected(sim), 8000));
}

/* Too hot while running: again only after a pause and below 40 degC */
static void dash_test_cooldown(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim_battery(sim, 431, 3900, 3500, 50);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
	sim_battery(sim, 401, 3900, -300, 50);
	KUNIT_EXPECT_FALSE(test, sim_wait(sim_mcu_connected(sim), 1500));
	sim_battery(sim, 400, 3900, -300, 50);
	sim_set_enable(true);
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_mcu_connected(sim), 1500));

	/* The upper limit while running is still the usual one */
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
	sim_battery(sim, 425, 3900, 3500, 50);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY_HOT), -ETIMEDOUT);
	sim_expect_stopped(sim);
}

/* An adapter that starts only once is not asked again and again */
static void dash_test_no_second_start(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim_battery(sim, 431, 3900, 3500, 50);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
	sim_expect_retry(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER_ID), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, 0x00), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_GONE), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
	sim_expect_no_retry(sim);
	KUNIT_EXPECT_EQ(test, sim->starts, 2);

	sim_unplug(sim);
	msleep(1200);
	sim_battery(sim, 250, 3900, -300, 50);
	sim_start(sim);
}

static void dash_test_gauge_fails(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim->gauge_fail = true;
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
	KUNIT_EXPECT_FALSE(test, sim_wait(sim_mcu_connected(sim), 1500));
}

static void dash_test_no_current(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	int i;

	sim_start(sim);
	sim_battery(sim, 250, 3900, -300, 50);
	for (i = 1; i < DASH_MAX_IDLE_REPORTS; i++)
		KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY),
				DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_TRUE(test, sim_online(sim));
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
}

struct dash_msg_case {
	const char *name;
	unsigned int msg;
	int answer;
	bool retry;
};

static const struct dash_msg_case dash_msg_cases[] = {
	{ "adapter again", DASH_MSG_ADAPTER, DASH_ANSWER_REJECT, true },
	{ "adapter ID again", DASH_MSG_ADAPTER_ID, DASH_ANSWER_REJECT, true },
	{ "gone", DASH_MSG_GONE, DASH_ANSWER_REJECT, true },
	{ "charged", DASH_MSG_CHARGED, -ETIMEDOUT, false },
	{ "bad contact", DASH_MSG_FAULT, -ETIMEDOUT, false },
	{ "adapter update", DASH_MSG_ADAPTER_UPDATE, DASH_ANSWER_REJECT, false },
	{ "battery hot", DASH_MSG_BATTERY_HOT, -ETIMEDOUT, true },
	{ "connector hot", DASH_MSG_CONNECTOR_HOT, DASH_ANSWER_REJECT, false },
	{ "unknown 0x53", 0x53, -ETIMEDOUT, true },
	{ "unknown 0x5f", 0x5f, -ETIMEDOUT, true },
	{ "unknown 0x7f", 0x7f, -ETIMEDOUT, true },
	{ "unknown 0x10", 0x10, -ETIMEDOUT, true },
};

static void dash_msg_case_desc(const struct dash_msg_case *c, char *desc)
{
	strscpy(desc, c->name, KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(dash_msg, dash_msg_cases, dash_msg_case_desc);

static void dash_test_message(struct kunit *test)
{
	const struct dash_msg_case *c = test->param_value;
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, c->msg), c->answer);
	sim_expect_stopped(sim);
	if (c->retry)
		sim_expect_retry(sim);
	else
		sim_expect_no_retry(sim);
}

/* None of the messages may start anything before the adapter is accepted */
static void dash_test_message_early(struct kunit *test)
{
	const struct dash_msg_case *c = test->param_value;
	struct dash_sim *sim = test->priv;

	if (c->msg == DASH_MSG_ADAPTER || c->msg == DASH_MSG_ADAPTER_ID)
		kunit_skip(test, "regular start");

	sim_connect(sim);
	sim->dash->timing.retry = 3000;
	KUNIT_EXPECT_EQ(test, sim_ask(sim, c->msg), c->answer);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 100));
	KUNIT_EXPECT_EQ(test, sim->starts, 0);
}

static void dash_test_noise(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	int i;

	sim_start(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, 0x00), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	/* Must end before the watchdog does it */
	for (i = 0; i < DASH_MAX_NOISE; i++)
		sim_send(sim, 0x0f);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 300));
	sim_expect_stopped(sim);
}

/* Supplied for as long as the gauge returns values from the time with it */
static void dash_test_online(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	int val;

	sim_connect(sim);
	KUNIT_EXPECT_FALSE(test, sim_online(sim));
	KUNIT_EXPECT_EQ(test, power_supply_am_i_supplied(sim->dash->gauge), 0);
	sim->dash->timing.settle = 2000;
	KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_TRUE(test, sim_online(sim));
	sim_battery(sim, 270, 4300, 3500, 51);
	KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);

	sim_set_enable(false);
	KUNIT_ASSERT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 1000));
	sim_battery(sim, 270, 3900, -300, 51);
	msleep(1000);
	KUNIT_EXPECT_EQ(test, dash_get(sim->dash->gauge,
				       POWER_SUPPLY_PROP_VOLTAGE_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 4300000);
	KUNIT_EXPECT_TRUE(test, sim_online(sim));
	KUNIT_EXPECT_EQ(test, power_supply_am_i_supplied(sim->dash->gauge), 1);

	KUNIT_ASSERT_TRUE(test, sim_wait(!sim_online(sim), 2000));
	KUNIT_EXPECT_EQ(test, dash_get(sim->dash->gauge,
				       POWER_SUPPLY_PROP_VOLTAGE_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 3900000);
	sim_expect_stopped(sim);
}

static void dash_test_silence(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	unsigned long start;

	sim_start(sim);
	start = jiffies;
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 3000));
	KUNIT_EXPECT_LE(test, jiffies_to_msecs(jiffies - start),
			sim->dash->timing.watchdog + 100);
	sim_expect_stopped(sim);
	sim_expect_retry(sim);
}

/* Three failed starts, then no more. Two are enough if the MCU is silent. */
static void dash_test_max_failures(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	int i;

	sim_connect(sim);
	for (i = 0; i < DASH_MAX_FAILURES; i++) {
		KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
		KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_GONE), DASH_ANSWER_REJECT);
	}
	sim_expect_stopped(sim);
	sim_expect_no_retry(sim);
	KUNIT_EXPECT_EQ(test, sim->starts, DASH_MAX_FAILURES);

	sim_unplug(sim);
	msleep(1200);
	sim_connect(sim);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 2500));
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_mcu_connected(sim), 1500));
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 2500));
	KUNIT_EXPECT_FALSE(test, sim_wait(sim_mcu_connected(sim), 1500));
}

static void dash_test_charger_refuses(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim->start_ret = -EIO;
	sim_connect(sim);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_REJECT);
	sim_expect_stopped(sim);
}

/* Without a message of the MCU: charge limit, cooling, voltage at the input */
static void dash_test_charger_withdraws(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim->check_ret = -ERANGE;
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 1200));
	sim_expect_stopped(sim);
}

static void dash_test_time_limit(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	int i;

	time_limit = 3;
	sim_start(sim);
	for (i = 0; i < 3; i++)
		KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY),
				DASH_ANSWER_ALLOW);
	/* Messages do not prolong it: another 1.5 s until the watchdog */
	while (sim_mcu_connected(sim) &&
	       sim_wait(sim->listening || !sim_mcu_connected(sim), 1000) &&
	       sim_mcu_connected(sim) && i++ < 20) {
		sim_send(sim, DASH_MSG_BATTERY);
		msleep(300);
	}
	KUNIT_EXPECT_LT(test, i, 20);
	sim_expect_stopped(sim);
	sim_expect_no_retry(sim);
}

static void dash_test_disable(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim_set_enable(false);
	sim_expect_stopped(sim);
	sim_expect_no_retry(sim);
}

/* VBUS drops to the battery voltage: the port stays attached until CC opens */
static void dash_test_vbus_drop(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim_vbus(sim, false);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_TRUE(test, sim_port_online(sim));

	sim_unplug(sim);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_port_online(sim), 1000));
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 1200));
	sim_expect_stopped(sim);
}

/* The adapter does not return to 5 V: the port has to notice this in the end */
static void dash_test_vbus_stays_away(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim_vbus(sim, false);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_CHARGED), -ETIMEDOUT);
	sim_expect_stopped(sim);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_port_online(sim), 1000));
}

/* The worker hangs: timer and port work have to do without it */
static void dash_test_worker_hangs(struct kunit *test)
{
	DECLARE_COMPLETION_ONSTACK(blocks);
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim->check_blocks = &blocks;
	sim_vbus(sim, false);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 2000));
	KUNIT_EXPECT_TRUE(test, sim->level[SIM_RESET]);
	KUNIT_EXPECT_TRUE(test, sim->direct);

	KUNIT_EXPECT_TRUE(test, sim_wait(!READ_ONCE(sim->vbus_ignored), 600));
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_port_online(sim), 1000));
	KUNIT_EXPECT_TRUE(test, sim->direct);

	sim->check_blocks = NULL;
	complete_all(&blocks);
	sim_expect_stopped(sim);
}

static void dash_test_unbind(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	device_release_driver(&sim->client->dev);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));
	KUNIT_EXPECT_FALSE(test, sim->level[SIM_RESET]);
	KUNIT_EXPECT_EQ(test, sim->stops, 1);
	KUNIT_EXPECT_FALSE(test, sim->vbus_ignored);
	KUNIT_EXPECT_FALSE(test, sim->listening);
}

static void dash_test_shutdown(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	dash_shutdown(sim->client);
	sim_expect_stopped(sim);
	sim_expect_no_retry(sim);
}

/* The system goes to sleep all the same: end first, go on after it */
static void dash_test_suspend(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	struct device *dev = &sim->client->dev;

	sim_start(sim);
	KUNIT_EXPECT_EQ(test, dash_prepare(dev), -EBUSY);
	KUNIT_EXPECT_TRUE(test, sim_mcu_connected(sim));

	KUNIT_EXPECT_EQ(test, dash_suspend(dev), 0);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));
	KUNIT_EXPECT_FALSE(test, sim->direct);
	KUNIT_EXPECT_FALSE(test, sim->vbus_ignored);
	KUNIT_EXPECT_EQ(test, sim->stops, 1);
	KUNIT_EXPECT_EQ(test, dash_prepare(dev), 0);
	sim_set_enable(true);
	KUNIT_EXPECT_FALSE(test, sim_wait(sim_mcu_connected(sim), 1500));

	KUNIT_EXPECT_EQ(test, dash_resume(dev), 0);
	sim_expect_retry(sim);
}

/* The gauge cannot go away while its driver is needed */
static void dash_test_unbind_gauge(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	device_release_driver(&sim->gauge->dev);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));
	KUNIT_EXPECT_EQ(test, sim->stops, 1);
	KUNIT_EXPECT_FALSE(test, device_is_bound(&sim->client->dev));
}

static void dash_test_panic(struct kunit *test)
{
	struct dash_sim *sim = test->priv;
	unsigned long flags;

	sim_start(sim);
	local_irq_save(flags);
	dash_panic(&sim->dash->panic_nb, 0, NULL);
	local_irq_restore(flags);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));
	KUNIT_EXPECT_TRUE(test, sim->level[SIM_RESET]);
}

/* An adapter with USB PD: contract, then Dash without it, then contract again */
static void dash_test_pd(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_plug(sim, true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));

	sim_set_enable(true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim_mcu_connected(sim), 5000));
	KUNIT_EXPECT_EQ(test, sim->hard_resets, 1);
	KUNIT_EXPECT_TRUE(test, sim_port_online(sim));
	KUNIT_EXPECT_FALSE(test, sim_port_has_contract(sim));
	KUNIT_EXPECT_EQ(test, sim->requests, 1);

	KUNIT_ASSERT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
	sim_battery(sim, 270, 3950, 3500, 51);
	sim_vbus(sim, false);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_BATTERY), DASH_ANSWER_ALLOW);
	sim_send(sim, DASH_MSG_CHARGED);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 500));
	sim_vbus(sim, true);

	KUNIT_EXPECT_TRUE(test, sim_wait(sim->hard_resets == 2, 3000));
	KUNIT_EXPECT_TRUE(test, sim_wait(sim->requests == 2, 5000));
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
	KUNIT_EXPECT_EQ(test, sim->usb_role, USB_ROLE_NONE);
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));
	KUNIT_EXPECT_FALSE(test, sim->direct);
}

/* A foreign USB PD charger gets its contract back */
static void dash_test_pd_no_dash(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_plug(sim, true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
	sim_set_enable(true);
	KUNIT_EXPECT_TRUE(test, sim_wait(sim->hard_resets == 2, 10000));
	KUNIT_EXPECT_TRUE(test, sim_wait(sim->requests == 2, 5000));
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
	KUNIT_EXPECT_FALSE(test, sim_wait(sim_mcu_connected(sim), 1500));
	KUNIT_EXPECT_EQ(test, sim->hard_resets, 2);
	KUNIT_EXPECT_EQ(test, sim->starts, 0);
}

/* A hard reset takes VBUS away, which needs some charge in the battery */
static void dash_test_pd_low_battery(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_battery(sim, 250, 3600, -300, DASH_PD_RESET_CAPACITY - 1);
	sim_plug(sim, true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
	msleep(5100);
	sim_set_enable(true);
	KUNIT_EXPECT_FALSE(test, sim_wait(sim_mcu_connected(sim), 3000));
	KUNIT_EXPECT_EQ(test, sim->hard_resets, 0);
	KUNIT_EXPECT_TRUE(test, sim_port_has_contract(sim));

	/* The same on the way back: the contract has to wait for a new plug-in */
	sim_battery(sim, 250, 3700, -300, DASH_PD_RESET_CAPACITY);
	msleep(5100);
	sim_set_enable(true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim_mcu_connected(sim), 7000));
	KUNIT_EXPECT_EQ(test, sim->hard_resets, 1);
	sim_battery(sim, 250, 3700, -300, DASH_PD_RESET_CAPACITY - 1);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_CHARGED), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim->dash->pd_off, 2000));
	msleep(500);
	KUNIT_EXPECT_EQ(test, sim->hard_resets, 1);
	KUNIT_EXPECT_TRUE(test, sim_port_online(sim));
	KUNIT_EXPECT_FALSE(test, sim_port_has_contract(sim));

	sim_set_enable(false);
	sim_unplug(sim);
	msleep(1200);
	sim_plug(sim, true);
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
}

/* Unplugged right in the first and in the second hard reset */
static void dash_test_pd_unplug(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim->hard_reset_detach = (unsigned long)test->param_value;
	sim_plug(sim, true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
	sim_set_enable(true);
	KUNIT_ASSERT_TRUE(test, sim_wait(sim->hard_resets == sim->hard_reset_detach,
					 10000));
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_port_online(sim), 3000));
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim->dash->pd_off, 2000));
	KUNIT_EXPECT_FALSE(test, sim_mcu_connected(sim));
	msleep(1000);
	KUNIT_EXPECT_EQ(test, sim->hard_resets, sim->hard_reset_detach);

	/* The next source starts from scratch */
	sim_set_enable(false);
	sim_plug(sim, true);
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_port_has_contract(sim), 5000));
	sim->hard_reset_detach = 0;
	sim_set_enable(true);
	KUNIT_EXPECT_TRUE(test, sim_wait(sim_mcu_connected(sim), 5000));
	KUNIT_EXPECT_EQ(test, sim_ask(sim, DASH_MSG_ADAPTER), DASH_ANSWER_ALLOW);
}

static const void *dash_reset_gen_params(struct kunit *test, const void *prev,
					 char *desc)
{
	unsigned long n = (unsigned long)prev + 1;

	if (n > 2)
		return NULL;
	snprintf(desc, KUNIT_PARAM_DESC_SIZE, "hard reset %lu", n);
	return (void *)n;
}

/* The source resets the port while it is connected to the battery */
static void dash_test_pd_hard_reset(struct kunit *test)
{
	struct dash_sim *sim = test->priv;

	sim_start(sim);
	sim_vbus(sim, false);
	tcpm_pd_hard_reset(sim->port);
	KUNIT_EXPECT_TRUE(test, sim_wait(!sim_mcu_connected(sim), 5000));
	sim_expect_stopped(sim);
}

static struct kunit_case dash_test_cases[] = {
	KUNIT_CASE_SLOW(dash_test_normal),
	KUNIT_CASE_SLOW(dash_test_adapter_id),
	KUNIT_CASE_SLOW(dash_test_adapter_id_late),
	KUNIT_CASE_SLOW(dash_test_not_wanted),
	KUNIT_CASE_SLOW(dash_test_detect_only),
	KUNIT_CASE_PARAM_ATTR(dash_test_battery_start, dash_start_gen_params,
			      { .speed = KUNIT_SPEED_SLOW }),
	KUNIT_CASE_PARAM_ATTR(dash_test_battery_permission, dash_start_gen_params,
			      { .speed = KUNIT_SPEED_SLOW }),
	KUNIT_CASE_PARAM_ATTR(dash_test_battery_run, dash_run_gen_params,
			      { .speed = KUNIT_SPEED_SLOW }),
	KUNIT_CASE_SLOW(dash_test_reduced),
	KUNIT_CASE_SLOW(dash_test_charger_faster),
	KUNIT_CASE_SLOW(dash_test_cooldown),
	KUNIT_CASE_SLOW(dash_test_no_second_start),
	KUNIT_CASE_SLOW(dash_test_gauge_fails),
	KUNIT_CASE_SLOW(dash_test_no_current),
	KUNIT_CASE_PARAM_ATTR(dash_test_message, dash_msg_gen_params,
			      { .speed = KUNIT_SPEED_SLOW }),
	KUNIT_CASE_PARAM_ATTR(dash_test_message_early, dash_msg_gen_params,
			      { .speed = KUNIT_SPEED_SLOW }),
	KUNIT_CASE_SLOW(dash_test_online),
	KUNIT_CASE_SLOW(dash_test_noise),
	KUNIT_CASE_SLOW(dash_test_silence),
	KUNIT_CASE_SLOW(dash_test_max_failures),
	KUNIT_CASE_SLOW(dash_test_charger_refuses),
	KUNIT_CASE_SLOW(dash_test_charger_withdraws),
	KUNIT_CASE_SLOW(dash_test_time_limit),
	KUNIT_CASE_SLOW(dash_test_disable),
	KUNIT_CASE_SLOW(dash_test_vbus_drop),
	KUNIT_CASE_SLOW(dash_test_vbus_stays_away),
	KUNIT_CASE_SLOW(dash_test_worker_hangs),
	KUNIT_CASE_SLOW(dash_test_unbind),
	KUNIT_CASE_SLOW(dash_test_shutdown),
	KUNIT_CASE_SLOW(dash_test_suspend),
	KUNIT_CASE_SLOW(dash_test_unbind_gauge),
	KUNIT_CASE_SLOW(dash_test_panic),
	KUNIT_CASE_SLOW(dash_test_pd),
	KUNIT_CASE_SLOW(dash_test_pd_no_dash),
	KUNIT_CASE_SLOW(dash_test_pd_low_battery),
	KUNIT_CASE_PARAM_ATTR(dash_test_pd_unplug, dash_reset_gen_params,
			      { .speed = KUNIT_SPEED_SLOW }),
	KUNIT_CASE_SLOW(dash_test_pd_hard_reset),
	{}
};

static struct kunit_suite dash_test_suite = {
	.name = "oneplus_dash",
	.init = sim_init,
	.exit = sim_exit,
	.test_cases = dash_test_cases,
};
kunit_test_suite(dash_test_suite);

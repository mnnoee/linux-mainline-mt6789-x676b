/* SPDX-License-Identifier: GPL-2.0 */
/* Compatibility shims for the vendor 5.10 CCCI code on the 7.0 tree. */
#ifndef __ECCCI_COMPAT_H
#define __ECCCI_COMPAT_H

#include <linux/timer.h>
#include <linux/hrtimer.h>
#include <linux/sched/clock.h>
#include <linux/device.h>
#include <linux/device/class.h>
#include <linux/preempt.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/vmalloc.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/string.h>
#include <linux/if_arp.h>
#include <linux/etherdevice.h>
#include <linux/skbuff.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/gpio/consumer.h>
#include <linux/property.h>
#include <linux/of.h>

static inline int x676b_of_get_named_gpio(struct device_node *np,
					  const char *name, int index)
{
	struct gpio_desc *desc;
	int gpio;

	desc = fwnode_gpiod_get_index(of_fwnode_handle(np), name, index,
				      GPIOD_ASIS, name);
	if (IS_ERR(desc))
		return PTR_ERR(desc);
	gpio = desc_to_gpio(desc);
	gpiod_put(desc);
	return gpio;
}
#define of_get_named_gpio(np, name, idx) x676b_of_get_named_gpio(np, name, idx)

#include <linux/string.h>
static inline char *x676b_eccci_strncpy(char *dst, const char *src, size_t n)
{
	size_t i;

	for (i = 0; i < n && src[i] != '\0'; i++)
		dst[i] = src[i];
	for (; i < n; i++)
		dst[i] = '\0';
	return dst;
}
#define strncpy(dst, src, n) x676b_eccci_strncpy((dst), (src), (n))
#include <net/gro.h>
#include <net/arp.h>
#include <net/netmem.h>

static inline int gpio_set_debounce(unsigned int gpio, unsigned int debounce)
{
	struct gpio_desc *d = gpio_to_desc(gpio);

	return d ? gpiod_set_debounce(d, debounce) : -EINVAL;
}

#ifndef in_irq
#define in_irq() in_hardirq()
#endif

static inline struct class *eccci_class_create(const char *name)
{
	return class_create(name);
}
#define class_create(owner, name) eccci_class_create(name)

#ifndef from_timer
#define from_timer(var, callback_timer, timer_fieldname) \
	timer_container_of(var, callback_timer, timer_fieldname)
#endif

static inline int del_timer(struct timer_list *timer)
{
	return timer_delete(timer);
}

/* hrtimer_init() lost its callback argument in 7.0: initialise with a
 * placeholder and let the driver's hrtimer_start()/setup path replace it. */
#ifndef hrtimer_init
#define hrtimer_init(t, clk, mode) \
	hrtimer_setup(t, hrtimer_dummy_timeout, clk, mode)
#endif

#ifndef del_timer_sync
#define del_timer_sync(t) timer_delete_sync(t)
#endif

/* netif_rx_ni() was folded into netif_rx(). */
#ifndef netif_rx_ni
#define netif_rx_ni(skb) netif_rx(skb)
#endif

/* netif_napi_add() gained the weight argument (netif_napi_add_weight). */
static inline void __eccci_napi_add_3(struct net_device *dev,
				      struct napi_struct *napi,
				      int (*poll)(struct napi_struct *, int))
{
	netif_napi_add(dev, napi, poll);
}

static inline void __eccci_napi_add_4(struct net_device *dev,
				      struct napi_struct *napi,
				      int (*poll)(struct napi_struct *, int),
				      int weight)
{
	netif_napi_add_weight(dev, napi, poll, weight);
}

#define __eccci_napi_add_pick(_1, _2, _3, _4, NAME, ...) NAME
#define netif_napi_add(...)						\
	__eccci_napi_add_pick(__VA_ARGS__, __eccci_napi_add_4,		\
			      __eccci_napi_add_3)(__VA_ARGS__)

/* __skb_frag_set_page() is gone: skb_frag_t now stores a netmem_ref. */
static inline void __skb_frag_set_page(skb_frag_t *frag, struct page *page)
{
	frag->netmem = page_to_netmem(page);
}

#endif
